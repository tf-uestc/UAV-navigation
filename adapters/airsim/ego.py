"""Local-map EGO binding. Consume original timed splines, never the visualization preview."""
import copy
import json
import math
import threading
import time
import uuid

import numpy as np

from navigation_core.bspline import BSpline
from navigation_core.continuous import MOTION, NoPlan
from navigation_core.trajectory import Sample, TimedTrajectory, TrajectoryBuffer
from .ros_bridge import Bridge, Packet
from .stack import EGO_OFFSET


LIMITS = dict(x_m=19., y_m=19., z_m=3.5, speed_mps=.95, acceleration_mps2=1.2)


def odometry_payload(msg):
    """Payload excluding the transport sequence. No rounding of sensor fields."""
    pose,twist=msg.pose.pose,msg.twist.twist
    p,q,v,w=pose.position,pose.orientation,twist.linear,twist.angular
    return (p.x,p.y,p.z,q.x,q.y,q.z,q.w,v.x,v.y,v.z,w.x,w.y,w.z,
            *msg.pose.covariance,*msg.twist.covariance)


class OutdoorSamples:
    """Coalesce numerically identical measurements within one live planning map.

    The first reception time never moves forward on a repeat. Contradictory,
    older and stale messages must reach the original native revocation checks.
    """
    def __init__(self):
        self.last=None

    def duplicate(self,msg,center,now,wall,log):
        data=self.last
        stamp=msg.header.stamp.to_nsec()
        if data is None or center is not data[0] or stamp!=data[1]:
            return False
        previous=data[3]
        current=odometry_payload(msg)
        age=now-stamp
        dwell=wall-data[2]
        finite=all(map(math.isfinite,current+previous))
        same=(finite and previous==current)
        identical=(same and stamp>0 and 0<=age<250_000_000 and 0<=dwell<250_000_000)
        log("odometry_repeat",stamp_ns=stamp,previous_ns=data[1],ros_ns=now,
            original_wall_ns=data[2],mono_ns=wall,age_ns=age,identical_payload=same,
            coalesced=identical,finite=finite,
            differences=[k for k,(a,b) in enumerate(zip(previous,current)) if a!=b],
            previous_measurement=list(previous[:13]) if finite else None,
            measurement=list(current[:13]) if finite else None)
        return identical

    def sent(self,msg,center,wall):
        self.last=(center,msg.header.stamp.to_nsec(),wall,odometry_payload(msg))


def braking_radius(distance):
    """Start braking before the end-of-spline velocity check requests a new leg.

    The stop-to-stop controller may still be moving at the last knot. A
    20-36 cm leg must still make progress, but waiting until halfway can
    leave no time to brake in a rendered SITL scene. Leave 7.5 cm of required
    approach, then use at most the original 18 cm radius. Tracking acceptance,
    the post-braking hold, actual 5 cm progress and the visual stop are separate.
    """
    if not math.isfinite(distance) or distance < MOTION["ego_min_request_m"]:
        raise NoPlan("goal_too_close")
    return min(MOTION["arrival_m"], distance-.075)


def extrema(curve, samples, limits=LIMITS):
    """Audit the existing samples plus all knot boundaries, without retiming.

    For cubic EGO curves the acceleration is linear on each span. Its norm
    therefore cannot exceed the larger of the two endpoint norms.
    """
    peaks = {k: (0., 0.) for k in limits}

    def observe(t, p, v, a):
        values = (abs(p[0]), abs(p[1]), abs(p[2]), math.hypot(*v), math.hypot(*a))
        for key, value in zip(limits, values):
            if not math.isfinite(value):
                raise NoPlan("nonfinite_spline")
            if peaks[key][0] < value:
                peaks[key] = (value, t)

    for row in samples:
        observe(*row)
    velocity = curve.derivative()
    acceleration = velocity.derivative() if velocity else None
    if acceleration:
        for knot in curve.knots:
            if curve.begin < knot < curve.end:
                t = knot-curve.begin
                observe(t, curve.evaluate(t), velocity.evaluate(t), acceleration.evaluate(t))
    return {k: dict(value=value, t=t, limit=limits[k]) for k, (value, t) in peaks.items()}


def trajectory(msg, yaw, log=None, *, limits=LIMITS):
    if msg.emergency_stop:
        raise NoPlan("emergency_stop")
    curve = BSpline([(p.x, p.y, p.z) for p in msg.pos_pts], msg.knots, msg.order)
    if not .01 <= curve.duration <= 25:
        raise NoPlan("spline_duration")
    samples = list(curve.samples())
    peaks = extrema(curve, samples, limits)
    over = [k for k, item in peaks.items() if item["value"] > item["limit"]]
    if log:
        # Retain the actual rejected curve for a reproducible failure, never
        # the task coordinates or the model input. No post-gateway time scaling.
        evidence = dict(xyz=curve.points, knots=curve.knots, degree=curve.degree) if over else {}
        log("spline_limits", goal=msg.goal_id, trajectory=msg.traj_id, peaks=peaks,
            duration=curve.duration, exceeded=over, **evidence)
    if over:
        raise NoPlan("spline_outside_limits")
    points = [Sample(tuple(p), tuple(v), yaw, t) for t,p,v,_ in samples]
    return TimedTrajectory(msg.mission_id, msg.goal_id, msg.planner_session_id,
                           msg.traj_id, msg.start_time.to_sec(), tuple(points))


class Planner:
    def __init__(self, stack, telemetry, journal):
        import rospy
        from nav_msgs.msg import Odometry
        from ego_planner.msg import Bspline, GoalStatus
        from std_msgs.msg import String
        self.stack, self.telemetry, self.log = stack, telemetry, journal
        self.mode = getattr(stack.args, "rolling", "E0")
        if self.mode not in ("E0", "E1", "E2"):
            raise ValueError("invalid outdoor profile")
        self.outdoor = self.heartbeat = None
        self.ready = self.center = self.context = None
        self.frames = 0
        self.lock = threading.RLock()
        self.player = TrajectoryBuffer()
        self.seq, self.mission = 0, str(uuid.uuid4())
        self.pending, self.abort = [], None
        self.laser_map = getattr(stack.args, "outdoor_lidar", False)
        self.samples=OutdoorSamples() if self.laser_map else None
        self.bridge = None if self.laser_map else Bridge(offset=EGO_OFFSET, native=True)
        self.lidar = None
        if stack.lidar:
            from .lidar_bridge import LidarBridge
            self.lidar = LidarBridge(outdoor=self.laser_map,height=getattr(stack.args,"mount_z",None))
        self.odom = rospy.Publisher("/airsim/planning_odom", Odometry, queue_size=3)
        self.request = rospy.Publisher("/uav/planning/request", String, queue_size=3)
        self.cancel = rospy.Publisher("/uav/cancel_planning", String, queue_size=3)
        self.subs = [
            rospy.Subscriber("/uav/planning/readiness", String, self.readiness, queue_size=1),
            rospy.Subscriber("/uav/planning/result", String, self.result, queue_size=20),
            rospy.Subscriber("/uav/planning/trajectory", Bspline, self.spline, queue_size=5)]
        if self.laser_map:
            # Position control, the odometry history and EGO all receive the
            # same wire-verified measurement, including conflicting repeats.
            self.telemetry.planning_relay=self.relay
        else:
            self.subs.append(rospy.Subscriber("/mavros/local_position/odom",Odometry,
                                              self.relay,queue_size=5))
        if self.mode != "E0":
            self.subs.append(rospy.Subscriber("/uav/ego/status", GoalStatus, self.timing, queue_size=32))

    def timing(self, msg):
        audit = self.outdoor
        if msg.status == "NOT_READY":
            # Revocation must take effect before any optional diagnostic I/O.
            self.heartbeat = None
        if (getattr(self,"laser_map",False) and msg.status not in ("READY","ROLLING_PLAN")
                and (msg.status!="NOT_READY" or msg.reason not in ("","known_space_guard"))):
            # Emergency splines and the raw cause can arrive on separate
            # connections and in either order. Record both, also after cancel.
            self.log("native_status",status=msg.status,reason=msg.reason,goal=msg.goal_id,
                     planner=msg.planner_session_id,mission=msg.mission_id,
                     ready=msg.map_ready,stamp_ns=msg.header.stamp.to_nsec())
        if msg.status == "READY" and msg.map_ready and msg.reason == "known_space_guard":
            if audit is None or not audit.drop("planner_stall"):
                if getattr(self,"laser_map",False):
                    import rospy
                    delta=rospy.Time.now().to_nsec()-msg.header.stamp.to_nsec()
                    if delta<0:
                        # Never let an early packet replace a still-valid heartbeat
                        # or hold up an emergency status on this callback thread.
                        self.log("future_pulse_dropped",age_ns=delta,planner=msg.planner_session_id)
                        return
                self.heartbeat = (time.monotonic(), msg.header.stamp.to_nsec(), msg.planner_session_id)
        if audit is not None and msg.status == "ROLLING_PLAN" and msg.mission_id == self.mission:
            audit.timing(msg)

    def relay(self, msg):
        center = self.center
        if center is None or msg.header.frame_id != "map" or msg.child_frame_id != "base_link":
            return
        if getattr(self,"laser_map",False):
            import rospy
            ros_ns=rospy.Time.now().to_nsec()
            received=time.monotonic_ns()
            age=ros_ns-msg.header.stamp.to_nsec()
            if age<0:
                self.log("future_odometry_dropped",age_ns=age,stamp_ns=msg.header.stamp.to_nsec())
                return
            if self.samples.duplicate(msg,center,ros_ns,received,self.log):
                return
        audit = self.outdoor
        if audit is not None and not audit.odometry(msg):
            return
        local = copy.deepcopy(msg)
        p = local.pose.pose.position
        p.x, p.y, p.z = np.array([p.x, p.y, p.z])-center
        self.odom.publish(local)
        if getattr(self,"laser_map",False):
            self.samples.sent(msg,center,received)

    def depth(self, stamp, body, attitude, ranges, rgb=None):
        center = self.center
        if center is not None:
            self.bridge.publish(Packet(stamp, body-center, attitude, ranges, rgb))
            if self.center is center and self.bridge.depth.get_num_connections():
                self.frames += 1

    def readiness(self, msg):
        audit = self.outdoor
        if audit is not None and audit.drop("stale_map"):
            return
        self.ready = (time.monotonic(), json.loads(msg.data))

    def spline(self, msg):
        with self.lock:
            if self.context == (msg.mission_id, msg.goal_id, msg.planner_session_id):
                if msg.emergency_stop:
                    self.abort = "emergency_stop"
                    if self.outdoor is not None:
                        self.outdoor.stop_stream()
                if self.outdoor is not None and not self.outdoor.spline(msg):
                    return
                if msg.emergency_stop:
                    return
                if len(self.pending) < 8:
                    self.pending.append(msg)
                else:
                    self.abort = "delivery_backlog"
                if self.abort and self.outdoor is not None:
                    self.outdoor.stop_stream()
            elif self.outdoor is not None:
                self.log("rolling_discard", goal=msg.goal_id, trajectory=msg.traj_id,
                         planner=msg.planner_session_id, reason="context_mismatch")

    def result(self, msg):
        row = json.loads(msg.data)
        with self.lock:
            if (self.context and (row["mission_id"], row["goal_id"], row["planner_session_id"]) == self.context
                    and row["gateway_session_id"] == self.gateway):
                self.log("planner_status", status=row["status"], goal=self.seq, reason=row["reason"])
                if self.outdoor is not None:
                    self.outdoor.status(row)
                if row["status"] not in ("ACCEPTED", "PLANNING", "OK", "COMPLETED"):
                    if self.outdoor is not None:
                        self.outdoor.reject(row["reason"] or row["status"])
                    else:
                        self.abort = row["reason"] or row["status"]

    def prepared(self):
        data = self.ready
        return (data and time.monotonic()-data[0] < .55 and data[1]["ready"]
                and (self.lidar is None or self.lidar.ready())
                and self.request.get_num_connections() and self.cancel.get_num_connections())

    def ensure(self, check, goal=None):
        import rospy
        start = self.telemetry.current()[0]
        delta = np.array(goal if goal is not None else start)-start
        rolling = self.mode != "E0"
        if not rolling and (abs(delta[2]) > .9 or np.linalg.norm(delta) > MOTION["segment_m"]+.4):
            raise NoPlan("outside_local_horizon")
        if self.center is None or (not rolling and any(
                max(abs((p-self.center)[:2])) > 14 or not .51 <= p[2]-self.center[2] <= 2.39
                for p in [start, start+delta])):
            if self.context:
                raise RuntimeError("cannot shift an active map")
            previous = self.ready[1]["gateway_session_id"] if self.ready else None
            self.center, self.ready = None, None
            self.stack.planner()
            self.frames = 0
            # E0 admits z in [0.5, 2.4]. All profiles translate rays, odometry,
            # goals and spline samples by the same fixed local origin.
            center = start-np.array([0., 0., 1.45])
            if self.lidar is not None:
                self.lidar.reset(center)
            self.center = center
            self.log("map_reset", local_origin=self.center.tolist())
        else:
            previous = None
        timeout = time.monotonic()+15
        # The first map heartbeat alone does not imply repeated ray coverage.
        # After every shift, let the fresh graph integrate several frames at rest.
        def observations():
            if self.laser_map:
                return self.lidar.summary()["current_map_fused"]
            return self.frames
        while not self.prepared() or self.ready[1]["gateway_session_id"] == previous or observations() < 18:
            check()
            if time.monotonic() > timeout:
                if self.lidar is not None and not self.lidar.ready():
                    raise RuntimeError("no fresh LiDAR fusion acknowledgements; check lidar-fusion.patch")
                raise NoPlan("map_not_ready")
            time.sleep(.03)
        if previous is not None or self.laser_map:
            self.log("map_warm", frames=observations(), source="lidar" if self.laser_map else "depth")
        if (rospy.get_param("/ego_planner_node/fsm/require_known_space", False) is not True or
                rospy.get_param("/ego_planner_node/grid_map/obstacles_inflation", 0) < .35):
            raise RuntimeError("missing known-space guard or inflation")
        if rolling:
            from .rolling import verify_profile
            verify_profile(self, rospy.get_param)
        elif (rospy.get_param("/ego_planner_node/manager/stop_to_stop", False) is not True
                or rospy.get_param("/ego_planner_node/manager/short_leg_model", 0) != 2):
            raise RuntimeError("rebuild the AirSim planner with short-legs.patch and end-settle.patch")
        if self.lidar is not None:
            prefix = "/ego_planner_node/grid_map/"
            if (rospy.get_param(prefix+"airsim_lidar", False) is not True or
                    rospy.get_param(prefix+"enable_independent_cloud", True) is not False or
                    rospy.get_param(prefix+"outdoor_lidar", False) is not self.laser_map or
                    rospy.get_param(prefix+"lidar_model", 0) != (2 if self.laser_map else 1)):
                raise RuntimeError("unexpected LiDAR fusion configuration")
            if self.laser_map and (rospy.get_param("/ego_planner_node/fsm/managed_control", False) is not True
                    or any(rospy.get_param(prefix+k, None)!=v for k,v in {
                        "resolution":.1, "max_ray_length":7.5, "local_update_range_x":8.,
                        "local_update_range_y":8., "local_update_range_z":4.,
                        "virtual_ceil_height":3.8}.items())):
                raise RuntimeError("outdoor grid settings mismatch")
            if self.laser_map and getattr(self,"map_logged", None)!=self.ready[1]["gateway_session_id"]:
                self.map_logged=self.ready[1]["gateway_session_id"]
                self.log("outdoor_map_session",session=self.ready[1],
                         mount_z=self.lidar.mount_z,mode=self.mode,
                         receipts=self.lidar.summary(),origin=self.center.tolist())
                if getattr(self,"on_map_session",None):
                    self.on_map_session()
        return self.ready[1]

    def track(self, goal, yaw, check, velocity, turn):
        try:
            self.follow(goal, yaw, check, velocity)
        except NoPlan as exc:
            if str(exc) != "unknown_trajectory":
                raise
            # A stationary camera can repeat the same sparse rays after a map shift.
            # Cancelled trajectories are never replayed. Gather new bearings, then
            # submit a fresh goal once. Occupancy, session and timing checks still apply.
            self.log("replan", reason="unknown_trajectory", action="observe_new_bearings")
            for delta in (-.28, .28, 0.):
                check()
                turn(yaw+delta)
            self.follow(goal, yaw, check, velocity)

    def follow(self, goal, yaw, check, velocity):
        import rospy
        from std_msgs.msg import String
        if getattr(self, "mode", "E0") != "E0":
            raise RuntimeError("rolling profiles require follow_route")
        # A turn, depth warm-up or extra observation can change the range.
        # Never turn an unplanned short request into a successful movement.
        self.request_distance(goal, check)
        ready = self.ensure(check, goal)
        distance = self.request_distance(goal, check)
        brake_m = braking_radius(distance)
        self.seq += 1
        self.gateway = ready["gateway_session_id"]
        key = dict(schema_version=1, gateway_session_id=self.gateway, mission_id=self.mission)
        local = np.array(goal)-self.center
        with self.lock:
            self.abort, self.pending = None, []
            self.context = (self.mission, self.seq, ready["planner_session_id"])
            self.player.begin(*self.context)
        then = time.monotonic()
        accepted = False
        try:
            if self.outdoor is not None:
                self.outdoor.request(local)
            self.request.publish(String(data=json.dumps(dict(key, goal=local.tolist(), goal_id=self.seq,
                                                             frame_id="map"))))
            while True:
                check()
                if self.outdoor is not None:
                    self.outdoor.poll()
                if (not self.prepared() or self.ready[1]["gateway_session_id"] != self.gateway or
                        self.ready[1]["planner_session_id"] != self.context[-1]):
                    raise NoPlan("stale_map_or_session")
                p = self.telemetry.current()[0]-self.center
                elapsed = time.monotonic()-then
                if elapsed > (32. if accepted else MOTION["replan_s"]):
                    raise NoPlan("tracking_timeout" if accepted else "planner_timeout")
                now = rospy.Time.now().to_sec()
                with self.lock:
                    if self.abort:
                        raise NoPlan(self.abort)
                    # If this accepted leg has already reached its endpoint,
                    # cancel the goal and brake. Never play a late replacement.
                    if accepted and np.linalg.norm(local-p) <= brake_m:
                        return
                    for packet in self.pending:
                        traj = trajectory(packet, yaw, self.log)
                        if not -.35 < now-traj.start < .35 or not self.player.accept(traj, now):
                            raise NoPlan("expired_or_retired_spline")
                        if np.linalg.norm(np.array(traj.sample(now).position)-p) > .35:
                            raise NoPlan("handover_jump")
                        if accepted:
                            self.log("replan", reason="ego_update")
                        else:
                            self.log("plan", ok=True, ms=elapsed*1000, goal=self.seq,
                                     request_m=distance, brake_m=brake_m)
                        accepted = True
                        self.log("spline", goal=self.seq, trajectory=traj.traj_id, stamp=traj.start,
                                 samples=[[v.t, *v.position] for v in traj.points])
                    self.pending.clear()
                    reference = self.player.sample(now)
                    # Preview the velocity on this already validated spline,
                    # keeping position/error checks on its current timestamp.
                    # This compensates the measured SITL velocity response lag.
                    ahead = self.player.active.sample(now+.48) if reference is not None else None
                if reference is None:
                    time.sleep(.02)
                    continue
                if np.linalg.norm(local-p) <= brake_m:
                    return
                err = np.asarray(reference.position)-p
                if np.linalg.norm(err) > MOTION["max_follow_error_m"]:
                    raise NoPlan("tracking_divergence")
                v = np.array(ahead.velocity)+.9*err
                velocity(v/max(1., np.linalg.norm(v)/MOTION["speed_mps"]))
        except NoPlan as exc:
            if not accepted:
                self.log("plan", ok=False, ms=(time.monotonic()-then)*1000, reason=str(exc), goal=self.seq)
            raise
        finally:
            with self.lock:
                if self.outdoor is not None:
                    self.outdoor.stop_stream()
                self.context = None
                self.player.cancel()
            self.cancel.publish(String(data=json.dumps(dict(key, through_goal_id=self.seq))))

    def request_distance(self, goal, check):
        check()
        distance = math.dist(goal, self.telemetry.current()[0])
        if not math.isfinite(distance):
            raise NoPlan("invalid_local_goal")
        if distance < MOTION["ego_min_request_m"]:
            self.log("request_skipped", gap_m=distance, reason="goal_too_close")
            raise NoPlan("goal_too_close")
        return distance
