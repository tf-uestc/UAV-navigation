"""AirSim simulated vehicle APIs only. Never publish MAVROS setpoints or call FCU services."""
import math
import time
import numpy as np

from navigation_core.continuous import BUDGET, MOTION, NoPlan
from .geometry import NED_ENU, Registration, Reject, vector
from .stack import Stack, wait, EGO_OFFSET
from .stream import DRONE, DepthWorker, connect, estimated, pose4, read_batch, xyz


def bearing(a, b):
    return math.atan2(b[1]-a[1], b[0]-a[0])


class Motion:
    """Run only in a freshly created, owned simulator session. No general flight URL."""
    def __init__(self, stack, journal):
        import airsim
        if type(stack) is not Stack or not stack.running or "ue" not in stack.procs:
            raise RuntimeError("owned simulator required")
        self.api, self.stack, self.log = airsim, stack, journal
        self.rpc = connect()
        self.telemetry = self.planner = self.depth = self.monitor = None
        self.registration = None
        self.airborne = False
        if stack.px4:
            import rospy
            from .ros_bridge import Telemetry
            rospy.init_node("airsim_continuous", disable_signals=True)
            wait(lambda: rospy.has_param("/mavros/fcu_url"), 15, stack.check, "missing MAVROS launch parameters")
            if rospy.get_param("/mavros/fcu_url", "") != "udp://127.0.0.1:14550@127.0.0.1:18570":
                raise RuntimeError("unexpected telemetry endpoint")
            self.telemetry = Telemetry()
            def ready():
                try:
                    self.telemetry.current()
                    return True
                except Reject:
                    return False
            wait(ready, 55, stack.check, "MAVROS odometry missing or stale")
            if self.telemetry.link[1].armed:
                raise RuntimeError("unexpected active session")
            if stack.ego:
                from .ego import Planner
                self.planner = Planner(stack, self.telemetry, journal)

    def check(self):
        self.stack.check()
        if not self.stack.running:
            raise RuntimeError("closed simulator")
        if self.telemetry:
            self.telemetry.current()
            if self.airborne and not self.telemetry.link[1].armed:
                raise RuntimeError("SITL arm state lost")
        if self.depth:
            self.depth.check()
        if self.monitor:
            self.monitor.check()

    def local(self):
        return (self.telemetry.current() if self.telemetry else
                estimated(self.rpc.getMultirotorState(vehicle_name=DRONE)))

    def pose(self):
        p, r = self.local()
        return pose4(self.registration.world(p), self.registration.R @ r)

    def stationary(self):
        """No API control or simulated arming at this stage."""
        self.check()
        if self.rpc.isApiControlEnabled(vehicle_name=DRONE):
            raise RuntimeError("expected an unused vehicle")
        if self.planner:
            front = self.rpc.simGetCameraInfo("0", vehicle_name=DRONE)
            near = self.rpc.simGetCameraInfo("ego_depth", vehicle_name=DRONE)
            if (abs(near.fov-90.) > .1 or abs(math.dist(xyz(front.pose.position),
                    xyz(near.pose.position))-(1.-EGO_OFFSET)) > .05):
                raise RuntimeError("missing calibrated EGO depth camera")
        p0, _ = self.local()
        stamps = []
        for _ in range(3):
            batch = read_batch(self.rpc, ["0", "1", "2", "3"], self.telemetry)
            if not any(np.any(np.isfinite(f[-1]) & (f[-1] > .2) & (f[-1] < 100)) for f in batch):
                raise RuntimeError("stationary depth invalid")
            stamps.append(batch[0][1])
            time.sleep(.12)
        if not (stamps[0] < stamps[1] < stamps[2]) or math.dist(p0, self.local()[0]) > .15:
            raise RuntimeError("unstable stationary timebase or pose")
        if self.telemetry and self.telemetry.link[1].armed:
            raise RuntimeError("unexpected simulated arm state")
        self.log("stationary", snapshots=3, mavros=bool(self.telemetry), armed=False)

    def enable(self):
        if self.stack.args.stage not in ("smoke", "mission"):
            raise RuntimeError("stationary profile cannot move")
        self.check()
        pose = self.stack.pose
        if not -80 < pose.ned[2] < -.8:
            raise RuntimeError("unsupported simulated start height")
        rpc = self.rpc
        if self.telemetry and (self.telemetry.link[1].armed or "px4" not in self.stack.procs):
            raise RuntimeError("not a newly initialized SITL vehicle")
        rpc.enableApiControl(True, vehicle_name=DRONE)
        if not rpc.isApiControlEnabled(vehicle_name=DRONE) or not rpc.armDisarm(True, vehicle_name=DRONE):
            raise RuntimeError("simulator API not ready")
        # Short RPC calls with an external timeout. No pose teleport, pause, frame stepping or reset.
        rpc.takeoffAsync(timeout_sec=15, vehicle_name=DRONE)
        deadline = time.monotonic()+25.
        while time.monotonic() < deadline:
            self.check()
            state = rpc.getMultirotorState(vehicle_name=DRONE)
            if (state.landed_state == self.api.LandedState.Flying and
                    state.kinematics_estimated.position.z_val < -.8):
                break
            time.sleep(.15)
        else:
            raise TimeoutError("simulated takeoff")
        self.airborne = True
        rpc.moveToZAsync(float(pose.ned[2]), 1., timeout_sec=100, vehicle_name=DRONE)
        deadline = time.monotonic()+105.
        while time.monotonic() < deadline:
            self.check()
            state = rpc.getMultirotorState(vehicle_name=DRONE)
            if abs(state.kinematics_estimated.position.z_val-pose.ned[2]) < .22:
                break
            time.sleep(.15)
        else:
            raise TimeoutError("start height unavailable")
        self.hold()
        rpc.rotateToYawAsync(math.degrees(pose.yaw), timeout_sec=12., margin=2., vehicle_name=DRONE)
        self.wait_yaw(math.pi/2-pose.yaw, local=True)
        self.hold()
        local, r = self.local()
        desired = pose.enu()
        self.registration = Registration(local, pose4(local, r)[3], desired[:3], desired[3])
        self.log("registered", origin=local.tolist(), transform=self.registration.R.tolist(),
                 translation=self.registration.t.tolist())

    def mapping(self):
        if self.planner:
            self.depth = DepthWorker(self.planner)
            self.depth.thread.start()
            self.planner.ensure(self.check)
            time.sleep(1.)
            self.check()

    def remaining(self):
        return BUDGET["distance_m"]-self.monitor.travel

    def hold(self):
        self.check()
        self.rpc.hoverAsync(vehicle_name=DRONE)
        last = self.local()[0]
        stable = 0
        for _ in range(55):
            time.sleep(.1)
            self.check()
            p = self.local()[0]
            stable = stable+1 if math.dist(last, p) < .012 else 0
            last = p
            if stable >= 5:
                return
        raise NoPlan("unstable_hold")

    def wait_yaw(self, yaw, local=False):
        end = time.monotonic()+16
        while time.monotonic() < end:
            self.check()
            current = pose4(*self.local())[3] if local else self.pose()[3]
            if abs(math.remainder(current-yaw, 2*math.pi)) < math.radians(3):
                return
            time.sleep(.08)
        raise NoPlan("turn_timeout")

    def turn(self, yaw):
        self.check()
        # AirSim's absolute yaw is clockwise in NED; the task map is ENU.
        value = math.degrees(math.remainder(math.pi/2-yaw, 2*math.pi))
        self.rpc.rotateToYawAsync(value, timeout_sec=15., margin=1.5, vehicle_name=DRONE)
        self.wait_yaw(yaw)
        self.hold()

    def move(self, point, generation):
        self.check()
        start = self.pose()
        if math.dist(start[:3], point) > MOTION["segment_m"]+.25:
            raise NoPlan("goal_drift")
        if math.dist(start[:2], point[:2]) > .12:
            self.turn(bearing(start, point))
        yaw = self.pose()[3]
        self.log("tracking", generation=generation, target=point)
        try:
            if self.planner:
                target = self.registration.local(point)
                self.planner.track(target, yaw, self.check, self.velocity, self.turn)
            else:
                # Variable waypoint control uses the same estimated-position servo but no EGO.
                deadline = time.monotonic()+18.
                while time.monotonic() < deadline:
                    self.check()
                    err = vector(point)-self.pose()[:3]
                    if np.linalg.norm(err) <= MOTION["arrival_m"]:
                        break
                    self.velocity(self.registration.R.T @ err/max(1., np.linalg.norm(err)/MOTION["speed_mps"]))
                else:
                    raise NoPlan("waypoint_timeout")
        finally:
            if self.stack.running:
                self.rpc.hoverAsync(vehicle_name=DRONE)
        self.hold()
        if math.dist(point, self.pose()[:3]) > .35:
            raise NoPlan("arrival_drift")

    def velocity(self, v):
        self.check()
        ned = NED_ENU @ self.registration.R @ vector(v)
        if np.linalg.norm(ned) > MOTION["speed_mps"]+.001:
            raise NoPlan("velocity_limit")
        self.rpc.moveByVelocityAsync(*ned.tolist(), duration=.07, vehicle_name=DRONE).join()

    def close(self):
        # All processes are per task. Discard the simulation even after an interrupted command.
        try:
            if self.airborne and self.stack.procs.get("ue") and self.stack.procs["ue"].poll() is None:
                self.rpc.hoverAsync(vehicle_name=DRONE)
        finally:
            if self.depth:
                self.depth.stop()
