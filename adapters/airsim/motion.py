"""AirSim simulated vehicle APIs only. Never publish MAVROS setpoints or call FCU services."""
import math
import time
import numpy as np

from navigation_core.continuous import BUDGET, MOTION, NoPlan
from .geometry import NED_ENU, Registration, Reject, vector
from .stack import Stack, wait, EGO_OFFSET
from .instances import SLOT, endpoint
from .stream import DRONE, DepthWorker, connect, estimated, pose4, read_views, xyz


def bearing(a, b):
    return math.atan2(b[1]-a[1], b[0]-a[0])


def observe_settling(samples, stamp, pose):
    """Require a window of distinct, measured SITL estimates on both clocks."""
    if (type(stamp) is not int or stamp <= 0 or len(pose) != 4
            or not all(math.isfinite(x) for x in pose)):
        raise RuntimeError("invalid stationary estimate")
    if samples and stamp < samples[-1][0]:
        raise RuntimeError("reversed stationary odometry")
    if samples and stamp == samples[-1][0]:
        if tuple(pose) != samples[-1][1]:
            raise RuntimeError("conflicting stationary estimate")
        return None
    samples.append((stamp, tuple(pose)))
    if stamp-samples[0][0] < 9_000_000_000 or len(samples) < 25:
        return None
    first = len(samples)-25
    while first > 0 and stamp-samples[first][0] < 1_500_000_000:
        first -= 1
    window = samples[first:]
    gap = max(b[0]-a[0] for a, b in zip(window, window[1:]))
    delta = max(math.dist(p[:3], pose[:3]) for _, p in window)
    heading = max(abs(math.remainder(p[3]-pose[3], 2*math.pi)) for _, p in window)
    if gap > 250_000_000 or delta >= .12 or heading >= .04:
        return None
    return dict(begin_ns=samples[0][0], window_ns=window[0][0], last_ns=stamp,
                distinct=len(window), gap_ns=gap, max_delta_m=delta, max_yaw_rad=heading,
                window=window)


class Motion:
    """Run only in a freshly created, owned simulator session. No general flight URL."""
    def __init__(self, stack, journal):
        import airsim
        if type(stack) is not Stack or not stack.running or "ue" not in stack.procs:
            raise RuntimeError("owned simulator required")
        self.api, self.stack, self.log = airsim, stack, journal
        # Loading the scene on an adjacent slot can delay the initial RPC
        # server. Once in flight the independent sampler enforces 0.4 s gaps.
        self.rpc = connect(timeout=18) if stack.px4 else connect()
        self.telemetry = self.planner = self.depth = self.monitor = None
        self.lidar_worker = None
        self.sim_clock = None
        self.servo = None
        self.registration = None
        self.airborne = False
        if stack.px4:
            import rospy
            from .ros_bridge import Telemetry
            rospy.init_node("airsim_continuous", disable_signals=True)
            if getattr(stack.args,"outdoor_lidar",False):
                from .clock_bridge import SimClock
                self.sim_clock=SimClock(journal)
            wait(lambda: rospy.has_param("/mavros/fcu_url"), 15, stack.check, "missing MAVROS launch parameters")
            if (rospy.get_param("/mavros/fcu_url", "") != endpoint(SLOT) or
                    rospy.get_param("/mavros/target_system_id", 0) != 1+SLOT):
                raise RuntimeError("unexpected telemetry endpoint")
            self.telemetry = Telemetry(sim_clock=self.sim_clock is not None,journal=journal)
            def ready():
                try:
                    self.telemetry.current()
                    return True
                except Reject:
                    return False
            if self.sim_clock is not None:
                try:
                    wait(lambda: self.telemetry.sync.ready() and ready(),55,stack.check,
                         "missing native FCU time alignment")
                finally:
                    self.log("timesync_start",**self.telemetry.sync.record())
            else:
                wait(ready, 55, stack.check, "MAVROS odometry missing or stale")
            if self.telemetry.link[1].armed:
                raise RuntimeError("unexpected active session")
            if stack.ego:
                from .ego import Planner
                self.planner = Planner(stack, self.telemetry, journal)

    def check(self):
        self.stack.check()
        if getattr(self,"sim_clock",None) is not None:
            self.sim_clock.check()
        if not self.stack.running:
            raise RuntimeError("closed simulator")
        if self.telemetry:
            self.telemetry.current()
            if self.airborne and not self.telemetry.link[1].armed:
                raise RuntimeError("SITL arm state lost")
        if self.depth:
            self.depth.check()
        if self.lidar_worker:
            self.lidar_worker.check()
        if self.servo:
            self.servo.check()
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
        outdoor = getattr(self.stack.args, "outdoor_lidar", False)
        if self.planner and not outdoor:
            front = self.rpc.simGetCameraInfo("0", vehicle_name=DRONE)
            near = self.rpc.simGetCameraInfo("ego_depth", vehicle_name=DRONE)
            if (abs(near.fov-90.) > .1 or abs(math.dist(xyz(front.pose.position),
                    xyz(near.pose.position))-(1.-EGO_OFFSET)) > .05):
                raise RuntimeError("missing calibrated EGO depth camera")
        if self.telemetry:
            # The packaged scene streams its terrain after physics starts. Wait
            # through the initial EKF origin reset, then require a settled window.
            t0 = time.monotonic()
            recent = []
            while True:
                self.check()
                if outdoor:
                    if self.telemetry.link[1].armed or self.rpc.isApiControlEnabled(vehicle_name=DRONE):
                        raise RuntimeError("unexpected control during stationary checks")
                    stamp, pos, rotation = self.telemetry.stamped()
                    info = observe_settling(recent, stamp, pose4(pos, rotation))
                    elapsed = time.monotonic()-t0
                    if elapsed > 48.:
                        raise RuntimeError("SITL origin did not settle")
                    if elapsed >= 11. and info is not None:
                        self.log("outdoor_origin", wall_s=elapsed, armed=False, **info)
                        break
                    time.sleep(.10)
                    continue
                recent.append(pose4(*self.local()))
                recent = recent[-25:]
                if (time.monotonic()-t0 >= 11. and len(recent) == 25 and
                        max(math.dist(p[:3], recent[-1][:3]) for p in recent) < .12 and
                        max(abs(math.remainder(p[3]-recent[-1][3], 2*math.pi)) for p in recent) < .04):
                    break
                if time.monotonic()-t0 > 48.:
                    raise RuntimeError("SITL origin did not settle")
                time.sleep(.10)
        p0, _ = self.local()
        stamps = []
        views = []
        for _ in range(8):
            if outdoor:
                self.check()
                if self.telemetry and self.telemetry.link[1].armed:
                    raise RuntimeError("unexpected arm during outdoor camera preflight")
                frames = self.rpc.simGetImages(
                    [self.api.ImageRequest(str(i), self.api.ImageType.Scene, False, False)
                     for i in range(4)], vehicle_name=DRONE)
                if (len(frames) != 4 or any(f.width != 512 or f.height != 512 or
                        len(f.image_data_uint8) != 512*512*3 for f in frames)):
                    raise RuntimeError("outdoor camera stream mismatch")
                views.append([int(f.time_stamp) for f in frames])
                stamps.append(views[-1][0])
                if len(stamps)==3:
                    break
                time.sleep(.12)
                continue
            try:
                batch = read_views(self.rpc, self.telemetry, self.log)
            except Reject as exc:
                self.log("startup_discard", reason=str(exc))
                continue
            if not any(np.any(np.isfinite(f[-1]) & (f[-1] > .2) & (f[-1] < 100)) for f in batch):
                raise RuntimeError("stationary depth invalid")
            stamps.append(batch[0][1])
            if len(stamps) == 3:
                break
            time.sleep(.12)
        drift = math.dist(p0, self.local()[0])
        if outdoor:
            self.log("outdoor_cameras", stamps_ns=views, drift_m=drift,
                     armed=self.telemetry.link[1].armed if self.telemetry else None)
            if len(views)!=3 or not all(0 < a < b < c for a,b,c in zip(*views)):
                raise RuntimeError("outdoor camera timebase")
        if len(stamps) < 3 or not (stamps[0] < stamps[1] < stamps[2]) or drift > .15:
            raise RuntimeError("unstable stationary timebase or pose")
        if self.telemetry and self.telemetry.link[1].armed:
            raise RuntimeError("unexpected simulated arm state")
        if self.stack.lidar:
            from .lidar import preflight
            preflight(self.rpc, self.telemetry, self.check, self.log, outdoor=outdoor,
                      height=getattr(self.stack.args,"mount_z",None))
            if self.telemetry.link[1].armed:
                raise RuntimeError("unexpected arm during LiDAR preflight")
        self.log("stationary", snapshots=3, mavros=bool(self.telemetry), armed=False)

    def enable(self, launch_delta=None):
        if self.stack.args.stage not in ("smoke", "mission"):
            raise RuntimeError("stationary profile cannot move")
        self.check()
        pose = self.stack.pose
        if not -80 < pose.ned[2] < -.8:
            raise RuntimeError("unsupported simulated start height")
        rpc = self.rpc
        if self.telemetry and (self.telemetry.link[1].armed or "px4" not in self.stack.procs):
            raise RuntimeError("not a newly initialized SITL vehicle")
        ground = pose4(*self.local())
        local_z = -ground[2]
        target_z = float(pose.ned[2]) if launch_delta is None else local_z+float(launch_delta)
        local_heading = ground[3] if self.telemetry else math.pi/2-pose.yaw
        self.log("ground", local=ground, target_z=target_z)
        setup = connect(timeout=30) if self.telemetry else rpc
        setup.enableApiControl(True, vehicle_name=DRONE)
        if not setup.isApiControlEnabled(vehicle_name=DRONE):
            raise RuntimeError("simulator API not ready")
        def request_arm():
            if getattr(self,"sim_clock",None) is not None:
                self.check()
                sync=self.telemetry.sync
                wait_start=time.monotonic()
                while not sync.ready() and time.monotonic()-wait_start<2.:
                    self.check()
                    if self.telemetry.link[1].armed or math.dist(ground[:3],self.local()[0])>.15:
                        raise RuntimeError("unexpected change waiting for clock alignment")
                    time.sleep(.01)
                with sync.cv:
                    record=sync.record()
                    self.log("timesync_arm",wait_s=time.monotonic()-wait_start,**record)
                    if self.telemetry.link[1].armed or not sync.ready():
                        raise RuntimeError("native clock lost before arming")
                    if math.dist(ground[:3],self.local()[0])>.15:
                        raise RuntimeError("unexpected motion before arming")
            return setup.armDisarm(True, vehicle_name=DRONE)
        if not request_arm():
            if not self.telemetry:
                raise RuntimeError("simulator API not ready")
            # A delayed EKF may still deny the initial request. Never bypass
            # PX4 preflight checks or retry if motion or arming has started.
            self.log("preflight_wait", reason="arm_denied")
            for _ in range(50):
                self.check()
                if self.telemetry.link[1].armed or math.dist(ground[:3], self.local()[0]) > .15:
                    raise RuntimeError("unexpected change during simulated preflight")
                time.sleep(.1)
            if not request_arm():
                raise RuntimeError("simulated preflight denied")
        self.log("armed", via="owned AirSim RPC")
        # Short RPC calls with an external timeout. No pose teleport, pause, frame stepping or reset.
        rpc.takeoffAsync(timeout_sec=15, vehicle_name=DRONE)
        deadline = time.monotonic()+25.
        while time.monotonic() < deadline:
            self.check()
            state = rpc.getMultirotorState(vehicle_name=DRONE)
            if (state.landed_state == self.api.LandedState.Flying and
                    state.kinematics_estimated.position.z_val < local_z-.8):
                break
            time.sleep(.15)
        else:
            raise TimeoutError("simulated takeoff")
        self.airborne = True
        self.log("takeoff", local=pose4(*self.local()))
        rpc.moveToZAsync(target_z, 1., timeout_sec=100, vehicle_name=DRONE)
        deadline = time.monotonic()+105.
        while time.monotonic() < deadline:
            self.check()
            state = rpc.getMultirotorState(vehicle_name=DRONE)
            if abs(state.kinematics_estimated.position.z_val-target_z) < .22:
                break
            time.sleep(.15)
        else:
            raise TimeoutError("start height unavailable")
        if self.telemetry:
            from .sitl_stream import Setpoints
            self.servo = Setpoints(self.stack,self.api,self.telemetry,local_heading,self.log)
        self.hold()
        if not self.servo:
            rpc.rotateToYawAsync(math.degrees(math.remainder(math.pi/2-local_heading, 2*math.pi)),
                                 timeout_sec=12., margin=2., vehicle_name=DRONE)
        self.wait_yaw(local_heading, local=True)
        self.hold()
        local, r = self.local()
        desired = pose.enu()
        measured_yaw = pose4(local, r)[3]
        if self.planner is not None:
            residual = math.remainder(desired[3]-measured_yaw, 2.*math.pi)
            self.log("heading_gate", measured_enu=measured_yaw, prescribed_enu=desired[3],
                     residual_deg=math.degrees(residual), alignment="sitl_enu")
            self.registration = Registration.sitl_enu(local, measured_yaw, desired[:3], desired[3])
        else:
            self.registration = Registration(local, measured_yaw, desired[:3], desired[3])
        self.log("registered", origin=local.tolist(), transform=self.registration.R.tolist(),
                 translation=self.registration.t.tolist())

    def mapping(self):
        if self.planner:
            if not getattr(self.stack.args, "outdoor_lidar", False):
                self.depth = DepthWorker(self.planner)
                self.depth.thread.start()
            if self.stack.lidar:
                from .lidar import LidarWorker
                self.lidar_worker = LidarWorker(self.planner)
                self.lidar_worker.thread.start()
            self.planner.ensure(self.check)
            time.sleep(1.)
            self.check()
            if self.stack.lidar:
                if not self.planner.prepared():
                    raise RuntimeError("LiDAR or depth lost after warm-up")
                self.log("lidar_ready", **self.planner.lidar.summary())

    def remaining(self):
        return BUDGET["distance_m"]-self.monitor.travel

    def hold(self):
        self.check()
        if self.servo:
            self.servo.hold()
        else:
            self.rpc.hoverAsync(vehicle_name=DRONE)
            self.rpc.ping()
        last = self.local()[0]
        if getattr(self,"sim_clock",None) and self.monitor is not None:
            # Repeated samples in a slow lockstep renderer are not proof of
            # settling. Require consecutive measured low speed in simulator time.
            started=self.telemetry.velocity()[0]
            until=time.monotonic()+18.
            while time.monotonic()<until:
                self.check()
                t,v,since=self.telemetry.velocity(interval=True)
                if since is not None:
                    since=max(started,since)
                    if t-since>=800_000_000:
                        self.log("hold_settled",stamp_ns=t,interval_ns=t-since,speed=float(np.linalg.norm(v)))
                        return
                time.sleep(.045)
            raise NoPlan("unstable_hold")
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
            if not self.servo:
                self.rpc.ping()
            current = pose4(*self.local())[3] if local else self.pose()[3]
            if abs(math.remainder(current-yaw, 2*math.pi)) < math.radians(3):
                return
            time.sleep(.08)
        raise NoPlan("turn_timeout")

    def turn(self, yaw):
        self.check()
        # AirSim's absolute yaw is clockwise in NED; the task map is ENU.
        bias = math.atan2(self.registration.R[1,0], self.registration.R[0,0])
        value = math.degrees(math.remainder(math.pi/2-yaw+bias, 2*math.pi))
        if self.servo:
            self.servo.hold(yaw-bias)
        else:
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
            if self.servo:
                self.servo.hold()
            elif self.stack.running:
                self.rpc.hoverAsync(vehicle_name=DRONE)
        self.hold()
        if math.dist(point, self.pose()[:3]) > .35:
            raise NoPlan("arrival_drift")
        # No early exits from Planner.track count as a completed visit.
        return self.planner is not None

    def follow_route(self, route, generation=1, *, inject=None):
        """Explicit outdoor SITL route. Coordinates are world ENU metres."""
        from .rolling import follow_route
        return follow_route(self, route, generation, inject=inject)

    def velocity(self, v):
        self.check()
        if self.servo:
            if self.planner and self.planner.outdoor is not None:
                self.planner.outdoor.send(v)
            else:
                self.servo.set_velocity(v)
            time.sleep(.035)
            return
        # The follower and the simulated PX4 velocity service both use the local
        # estimator frame. Only change ENU to NED here, after converting the goal.
        ned = NED_ENU @ vector(v)
        if np.linalg.norm(ned) > MOTION["speed_mps"]+.001:
            raise NoPlan("velocity_limit")
        self.rpc.moveByVelocityAsync(*ned.tolist(), duration=.07, vehicle_name=DRONE).join()

    def close(self):
        # All processes are per task. Discard the simulation even after an interrupted command.
        try:
            if self.servo:
                self.servo.close()
            if self.airborne and self.stack.procs.get("ue") and self.stack.procs["ue"].poll() is None:
                self.rpc.hoverAsync(vehicle_name=DRONE)
        finally:
            try:
                if self.lidar_worker:
                    self.lidar_worker.stop()
            finally:
                try:
                    if self.depth:
                        self.depth.stop()
                finally:
                    if getattr(self,"sim_clock",None) is not None:
                        self.telemetry.stop_outdoor()
                        self.log("odom_clock",waited=self.telemetry.waited,dropped=self.telemetry.dropped)
                        self.log("timesync_final",**self.telemetry.sync.record())
                        self.sim_clock.close()
