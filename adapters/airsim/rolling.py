"""Explicit, owned AirSim/PX4 SITL routes. Only gateway-authorized EGO splines can move."""
import copy
import json
import math
import time

import numpy as np

from navigation_core.bspline import BSpline
from navigation_core.continuous import MOTION, NoPlan, fly_route
from .ego import LIMITS, braking_radius, trajectory
from .geometry import Reject, matrix, vector
from .ros_bridge import components


# The opt-in 112 m map has two metres of horizontal reserve on each side.
# The existing z, speed, acceleration, tracking and command limits stay in force.
OUTDOOR_LIMITS = dict(LIMITS, x_m=54., y_m=54.)
RECOVERABLE = {"unknown_trajectory", "planner_timeout", "planning_deadline",
               "rolling_horizon_exhausted", "stale_rolling_solve", "stale_map_or_session",
               "map_or_odometry_stale", "stale_map_or_odometry", "missing_fresh_ego_map"}
DROPS = {"stale_map", "stale_odom", "planner_timeout", "planner_stall"}
LEG_WALL_NS = 180_000_000_000


def tracking_limit(distance):
    if not math.isfinite(distance) or distance < 0:
        raise ValueError("invalid mission distance")
    return round(max(32., 6.*distance)*1.e9)


def tracking_timeout(sim_ns, last_ns, begin_ns, limit_ns, wall_ns, stalled_ns):
    """The speed budget belongs to the simulated vehicle. Liveness never does."""
    if min(last_ns, begin_ns, limit_ns) <= 0 or sim_ns < last_ns or last_ns < begin_ns:
        return "rolling_clock_reset"
    if wall_ns < 0 or stalled_ns < 0:
        return "monotonic_reset"
    if stalled_ns > 12_000_000_000:
        return "no_progress_timeout"
    if wall_ns > LEG_WALL_NS:
        return "tracking_wall_timeout"
    if sim_ns-begin_ns > limit_ns:
        return "tracking_sim_timeout"
    return None


def verify_profile(planner, get_param):
    """Bind the new binary's acknowledgement to this exact planner session."""
    horizon=getattr(getattr(getattr(planner,"stack",None),"args",None),"horizon",2.8)
    if horizon not in (2.,2.8):
        raise RuntimeError("invalid guarded horizon")
    expected = {
        "fsm/outdoor_rolling": planner.mode,
        "fsm/rolling_session": planner.ready[1]["planner_session_id"],
        "fsm/planning_horizon": horizon, "manager/planning_horizon": horizon,
        "manager/max_vel": .52, "manager/max_acc": .52,
        "grid_map/map_size_x": 112., "grid_map/map_size_y": 112.,
        "grid_map/resolution": .1,
    }
    if (get_param("/ego_planner_node/manager/stop_to_stop", None) is not False or
            any(get_param("/ego_planner_node/"+k, None) != v for k, v in expected.items())):
        raise RuntimeError("outdoor planner profile or binary/session mismatch")


def clock():
    import rospy
    return rospy.Time.now().to_nsec()


def message(**row):
    from std_msgs.msg import String
    return String(data=json.dumps(row, allow_nan=False))


def vertices(route):
    result = [vector(p).tolist() for p in route]
    if not result:
        raise NoPlan("empty_route")
    return result


def straight_prefix(start, points):
    """Join only ordered, aligned survey vertices. Check each pass using odometry."""
    origin = vector(start)
    end = 1
    for j in range(1, len(points)):
        axis = vector(points[j])-origin
        length = np.linalg.norm(axis)
        if length < MOTION["ego_min_request_m"]:
            break
        axis /= length
        offsets = np.asarray(points[:j+1])-origin
        along = offsets @ axis
        if (along[0] <= 0 or np.any(np.diff(along) <= 0) or
                np.max(np.linalg.norm(offsets-np.outer(along, axis), axis=1)) > .05):
            break
        end = j+1
    return end


def curve(msg):
    return BSpline([(p.x, p.y, p.z) for p in msg.pos_pts], msg.knots, msg.order)


def terminal_action(gap, speed, closing, remaining, endpoint_error, follow_error):
    """Only continue the authorized last cubic, never project beyond it."""
    if not all(map(math.isfinite,(gap,speed,closing,remaining,endpoint_error,follow_error))):
        return "invalid_state"
    if not .10 < gap <= MOTION["arrival_m"]:
        return "terminal_gap" if gap<=.10 else "outside_braking_zone"
    if not 0. <= endpoint_error <= .03:
        return "nonterminal_spline"
    if not 0. <= follow_error <= min(.16,MOTION["max_follow_error_m"]):
        return "tracking_margin"
    if not .04 < speed <= .50 or closing < max(.04,.60*speed):
        return "velocity_margin"
    if remaining <= .48+.22+.05:
        return "time_margin"
    return "track_terminal"


def approach_cap(delta, velocity, command, remaining, endpoint_error, follow_error):
    """Only reduce a closing vector on the validated final cubic, never extend its life."""
    gap = math.hypot(*delta)
    speed = math.hypot(*velocity)
    desired = math.hypot(*command)
    if not all(map(math.isfinite, (gap, speed, desired, remaining, endpoint_error, follow_error))):
        return None
    if (not .10 < gap or speed <= .04 or desired <= .0 or remaining <= .48+.22+.05
            or not 0. <= endpoint_error <= .03
            or not 0. <= follow_error <= min(.16, MOTION["max_follow_error_m"])):
        return None
    closing = float(np.dot(delta, velocity))/gap
    planned = float(np.dot(delta, command))/gap
    if closing < max(.04, .60*speed) or planned < max(.04, .60*desired):
        return None
    # Spend half the configured 0.52 m/s² on slowing down. Reserve 0.48 s
    # (the feed-forward horizon) for lag in the excess above the entry speed.
    # d = (v²-u²)/(2a) + (v-u)*lag. This is a command cap, not a stopping guarantee.
    decel, lag, entry = .26, .48, .19
    budget = max(0., gap-MOTION["arrival_m"])
    limit = math.sqrt((entry+decel*lag)**2+2*decel*budget)-decel*lag
    if desired <= limit:
        return None
    return dict(scale=limit/desired, limit_mps=limit, closing_mps=closing,
                planned_closing_mps=planned, remaining_s=remaining, endpoint_error_m=endpoint_error)


def derivatives(spline, elapsed):
    velocity = spline.derivative()
    return (spline.evaluate(elapsed), velocity.evaluate(elapsed),
            velocity.derivative().evaluate(elapsed))


def handover(previous, packet):
    """Compare the original cubics at one ROS instant, before playback interpolation."""
    elapsed = (packet.start_time.to_nsec()-previous.start_time.to_nsec()) / 1e9
    old = curve(previous)
    if not 0 < elapsed < old.duration:
        raise NoPlan("nonoverlapping_splines")
    left, right = derivatives(old, elapsed), derivatives(curve(packet), 0.)
    return tuple(math.dist(a, b) for a, b in zip(left, right))


class Redirect(Exception):
    def __init__(self, route):
        self.route = vertices(route)


class Route:
    """A single serial route owner. ROS subscribers only queue packets or revoke authority."""
    def __init__(self, flight, generation, inject):
        self.flight, self.generation, self.inject = flight, generation, inject
        self.p, self.servo = flight.planner, flight.servo
        self.mode, self.log = self.p.mode, flight.log
        self.reg = flight.registration
        self.start = time.monotonic()
        self.travel = flight.monitor.travel
        self.measured = self.fault = self.packet = None
        self.dropped, self.stream_gap = 0, False
        self.announced, self.received, self.keys = {}, set(), {}

    def drop(self, kind):
        # Discard a real packet at a named boundary. The normal freshness,
        # delivery and watchdog code decides whether and when to brake.
        if self.fault != kind:
            return False
        self.dropped += 1
        if self.dropped == 1:
            self.log("rolling_drop", kind=kind, goal=self.p.seq, ros_ns=clock())
        return True

    def odometry(self, msg):
        stamp = msg.header.stamp.to_nsec()
        p, q = components(msg.pose.pose)
        v = msg.twist.twist.linear  # MAVROS child frame is base_link (FLU).
        try:
            velocity = matrix(q) @ vector([v.x, v.y, v.z])
            if self.measured is None or stamp > self.measured[0]:
                self.measured = stamp, vector(p), velocity, time.monotonic()
        except Reject:
            self.measured = None
        return not self.drop("stale_odom")

    def state(self):
        sample = self.measured
        if (sample is None or not 0 <= clock()-sample[0] <= 250_000_000 or
                not 0 <= time.monotonic()-sample[3] <= .25):
            raise NoPlan("route_odometry_stale")
        return sample[:3]

    def command(self, when, p, v, heading, tag, holding):
        """Snapshot actual AirSim RPC arguments, including brakes and expired leases."""
        sample = self.measured
        if holding and tag is not None:
            self.stream_gap = True
        key = tag or dict(generation=self.generation, goal=None, trajectory=None)
        return dict(**key, mode=self.mode, ros_ns=clock(), sent_s=when-self.log.start,
                    position=self.reg.world(sample[1] if sample else p).tolist(),
                    feedback_position=self.reg.world(p).tolist(), command=(self.reg.R @ v).tolist(),
                    heading=heading, holding=holding, odom_ns=sample[0] if sample else None,
                    velocity=(self.reg.R @ sample[2]).tolist() if sample else None)

    def stop_stream(self):
        self.servo.brake()

    def reject(self, reason):
        # The gateway result and the emergency spline arrive on different ROS
        # connections. A later transient result cannot turn a hard stop into a retry.
        if self.p.abort is None or self.p.abort in RECOVERABLE:
            self.p.abort = reason
        self.stop_stream()

    def timing(self, msg):
        key = self.keys.get(msg.goal_id)
        if key and msg.planner_session_id == key["planner"]:
            result = json.loads(msg.reason)
            with self.p.lock:
                if result["ok"] and self.p.context == (msg.mission_id, msg.goal_id, msg.planner_session_id):
                    self.expect(result["trajectory"])
            self.log("rolling_plan", **key, ros_ns=msg.header.stamp.to_nsec(), **result)

    def request(self, local):
        p = self.p
        self.announced.clear()
        self.received.clear()
        self.packet = None
        key = dict(mode=self.mode, generation=self.generation, goal=p.seq, mission=p.mission,
                   gateway=p.gateway, planner=p.context[-1])
        self.keys[p.seq] = key
        self.log("rolling_request", **key, target=self.reg.world(local+p.center).tolist(),
                 local_goal=local.tolist(), ros_ns=clock())

    def expect(self, trajectory_id):
        if trajectory_id not in self.received:
            self.announced.setdefault(trajectory_id, time.monotonic()+.22)

    def status(self, row):
        if row["status"] == "OK":
            self.expect(row["traj_id"])

    def spline(self, msg):
        """Record exactly the identified packet. Timing metadata alone cannot authorize it."""
        if not msg.emergency_stop and self.drop("planner_timeout"):
            return False
        try:
            if msg.order != 3 or not 4 <= len(msg.pos_pts) <= 256:
                raise ValueError("invalid cubic")
            curve(msg)
        except (TypeError, ValueError, IndexError):
            self.p.abort = self.p.abort or "invalid_spline"
            self.stop_stream()
            self.log("rolling_rejection", goal=msg.goal_id, reason="invalid_spline")
            return False
        if not msg.emergency_stop:
            self.packet = msg
            self.received.add(msg.traj_id)
            self.announced.pop(msg.traj_id, None)
        self.log("raw_spline", **self.keys[msg.goal_id], trajectory=msg.traj_id,
                 start_ns=msg.start_time.to_nsec(), ros_ns=clock(), degree=msg.order,
                 xyz=[[pt.x, pt.y, pt.z] for pt in msg.pos_pts], knots=list(msg.knots),
                 emergency=msg.emergency_stop)
        return True

    def authorize(self):
        p = self.p
        if p.abort:
            raise NoPlan(p.abort)
        ready = p.ready
        if p.context and ready and (ready[1]["gateway_session_id"] != p.gateway or
                                    ready[1]["planner_session_id"] != p.context[-1]):
            raise NoPlan("session_changed")
        if not p.context or not p.prepared():
            raise NoPlan("stale_map_or_session")
        if self.mode != "E0":
            # The gateway can still emit its own readiness while EGO's single
            # callback thread is stalled in the solver. Check both time domains.
            pulse = p.heartbeat
            if (not pulse or pulse[2] != p.context[-1] or
                    not 0 <= time.monotonic()-pulse[0] <= .35 or
                    not 0 <= clock()-pulse[1] <= 350_000_000):
                if getattr(p,"laser_map",False):
                    self.log("pulse_failed",wall_age=time.monotonic()-pulse[0] if pulse else None,
                             ros_age_ns=clock()-pulse[1] if pulse else None,
                             matched=bool(pulse and pulse[2]==p.context[-1]))
                raise NoPlan("planner_heartbeat_stale")
        if self.stream_gap:
            raise NoPlan("command_lease_expired")
        if self.announced and min(self.announced.values()) <= time.monotonic():
            raise NoPlan("planner_timeout")

    def send(self, v, heading=None):
        # Synchronize the final authorization with emergency and status callbacks.
        self.flight.check()
        with self.p.lock:
            self.authorize()
            active = self.p.player.active
            if active is None:
                raise NoPlan("missing_active_spline")
            if self.mode != "E0" and clock()/1e9 >= active.start+active.points[-1].t:
                raise NoPlan("rolling_spline_exhausted")
            tag = dict(generation=self.generation, goal=self.p.seq, trajectory=active.traj_id)
            self.servo.set_velocity(v, heading=heading, tag=tag)

    def poll(self):
        with self.p.lock:
            self.authorize()
            active = self.p.player.active
        if self.inject is None or self.fault:
            return
        stamp, p, v = self.state()
        context = dict(generation=self.generation, goal=self.p.seq, mode=self.mode,
                       trajectory=active.traj_id if active else None, odom_ns=stamp,
                       position=self.reg.world(p).tolist(), velocity=(self.reg.R @ v).tolist(),
                       elapsed_s=time.monotonic()-self.start, distance_m=self.flight.monitor.travel-self.travel)
        event = self.inject(context)
        if event is None:
            return
        kind = event["kind"]
        self.log("rolling_inject", **context, kind=kind, ros_ns=clock())
        if kind == "retarget":
            raise Redirect(event["route"])
        if kind == "cancel":
            # The owner's finally block retires the playback and publishes
            # through_goal_id on the real cancellation channel.
            raise NoPlan("cancelled")
        if kind in DROPS:
            if kind == "planner_stall" and self.mode == "E0":
                raise ValueError("direct heartbeat injection requires a rolling planner")
            self.fault, self.dropped = kind, 0
        elif kind == "emergency_stop" and self.packet is not None:
            stop = copy.copy(self.packet)
            stop.emergency_stop = True
            self.p.spline(stop)
            self.authorize()
        else:
            raise ValueError("unsupported injection or no active spline")

    def release_fault(self):
        if self.fault:
            self.log("rolling_restore", kind=self.fault, dropped=self.dropped,
                     goal=self.p.seq, ros_ns=clock())
            self.fault = None

    def accept(self, packet, previous, position, velocity, yaw, started, distance):
        player = self.p.player
        traj = trajectory(packet, yaw, self.log, limits=OUTDOOR_LIMITS)
        now_ns = clock()
        now = now_ns/1e9
        age = (now_ns-packet.start_time.to_nsec())/1e9
        if not 0 <= age < .35 or not player.accept(traj, now):
            raise NoPlan("expired_or_retired_spline")
        if math.dist(traj.sample(now).position, position) > .35:
            raise NoPlan("handover_jump")
        if previous is not None:
            dp, dv, da = handover(previous, packet)
            exact = max(dp, dv, da) < 1e-4
            # EGO may explicitly re-anchor on measured odometry after >20 cm
            # tracking error. Never treat such a reset as an exact C2 splice.
            old = curve(previous)
            t = (packet.start_time.to_nsec()-previous.start_time.to_nsec())/1e9
            anchor = (math.dist(old.evaluate(t), position) > .16 and
                      math.dist(traj.points[0].position, position) <= .12 and
                      math.dist(traj.points[0].velocity, velocity) <= .18)
            self.log("rolling_handover", **self.keys[self.p.seq], trajectory=traj.traj_id,
                     previous=previous.traj_id, ros_ns=now_ns, position_m=dp, velocity_mps=dv,
                     acceleration_mps2=da, exact_c2=exact, measured_restart=anchor and not exact)
            if dp > .35 or dv > .65 or (self.mode == "E2" and not exact and not anchor):
                raise NoPlan("discontinuous_handover")
            self.log("replan", reason="ego_update", goal=self.p.seq, trajectory=traj.traj_id)
        else:
            self.log("plan", ok=True, ms=(time.monotonic()-started)*1000, goal=self.p.seq,
                     request_m=distance, brake_m=braking_radius(distance))
        self.log("rolling_accept", **self.keys[self.p.seq], trajectory=traj.traj_id, ros_ns=now_ns,
                 age_s=age, duration_s=traj.points[-1].t)
        return packet

    def track(self, target, passes, yaw, *, final=False):
        """One world goal. All in-flight local horizon replacements belong to EGO."""
        p = self.p
        local = self.reg.local(target)-p.center
        if max(abs(local[:2])) > OUTDOOR_LIMITS["x_m"] or not -.75 <= local[2] <= 3.5:
            raise NoPlan("outside_tracking_volume")
        distance = p.request_distance(local+p.center, self.flight.check)
        if distance > self.flight.remaining():
            raise NoPlan("insufficient_remaining_distance")
        brake = braking_radius(distance)
        if not p.prepared():
            raise NoPlan("stale_map_or_session")
        ready = p.ready[1]
        if self.epoch != (ready["gateway_session_id"], ready["planner_session_id"]):
            raise NoPlan("session_changed")
        with p.lock:
            if p.context:
                raise RuntimeError("a planner goal is already active")
            p.seq += 1
            p.gateway = ready["gateway_session_id"]
            p.abort, p.pending = None, []
            p.context = (p.mission, p.seq, ready["planner_session_id"])
            p.player.begin(*p.context)
        key = dict(schema_version=1, gateway_session_id=p.gateway, mission_id=p.mission)
        start = last_tick = time.monotonic()
        start_wall_ns = progress_wall_ns = time.monotonic_ns()
        last_sim_ns = start_sim_ns = clock()
        sim_limit_ns = tracking_limit(distance)
        previous, accepted_distance = None, distance
        command_count = 0
        entered_terminal = False
        try:
            self.request(local)
            self.log("rolling_limits", **self.keys[p.seq], start_sim_ns=start_sim_ns,
                     start_wall_ns=start_wall_ns, distance_m=distance,
                     limit_sim_ns=sim_limit_ns, limit_wall_ns=LEG_WALL_NS)
            p.request.publish(message(**key, frame_id="map", goal=local.tolist(), goal_id=p.seq))
            while True:
                self.flight.check()
                self.poll()
                stamp, measured, velocity = self.state()
                position = measured-p.center
                gap = math.dist(local, position)
                tick = time.monotonic()
                if previous is None and tick-start > MOTION["replan_s"]:
                    raise NoPlan("planner_timeout")
                check_ns, wall_ns = clock(), time.monotonic_ns()
                why = tracking_timeout(check_ns, last_sim_ns, start_sim_ns, sim_limit_ns,
                                       wall_ns-start_wall_ns, wall_ns-progress_wall_ns)
                if why:
                    raise NoPlan(why)
                last_sim_ns = check_ns
                if gap < accepted_distance-.1:
                    accepted_distance, progress_wall_ns = gap, wall_ns
                with p.lock:
                    self.authorize()
                    packets, p.pending = p.pending, []
                for packet in packets:
                    previous = self.accept(packet, previous, position, velocity, yaw, start, distance)
                now_ns = clock()
                now = now_ns/1e9
                ref = p.player.sample(now)
                if ref is None:
                    if previous is not None:
                        raise NoPlan("rolling_clock_reset")
                    time.sleep(.015)
                    continue
                world = self.reg.world(measured)
                while passes and math.dist(world, passes[0]) <= MOTION["ego_settled_m"]:
                    point = passes.pop(0)
                    self.vertex(point, world, False)
                active = p.player.active
                if (gap <= brake or entered_terminal) and command_count and distance-gap > .05:
                    if passes:
                        raise NoPlan("missed_route_vertex")
                    if self.fault:
                        raise NoPlan("injection_not_observed")
                    speed=float(np.linalg.norm(velocity))
                    closing=float(np.dot(local-position,velocity)/max(gap,1.e-9))
                    remaining=active.start+active.points[-1].t-now
                    endpoint_error=math.dist(active.points[-1].position,local)
                    follow_error=math.dist(ref.position,position)
                    decision="standard"
                    if (final and self.mode=="E2" and distance>=1.
                            and not getattr(self.inject,"fault",None)):
                        decision=terminal_action(gap,speed,closing,remaining,endpoint_error,follow_error)
                    extend=decision=="track_terminal"
                    with p.lock:
                        self.authorize()
                        if p.pending:
                            continue
                        if not extend:
                            self.stop_stream()
                            p.context = None
                    if not entered_terminal or not extend:
                        self.log("rolling_terminal",**self.keys[p.seq],ros_ns=now_ns,
                                 odom_ns=stamp,trajectory=active.traj_id,enter=not entered_terminal,
                                 braking=not extend,decision=decision,nominal_m=brake,gap_m=gap,
                                 speed_mps=speed,closing_mps=closing,remaining_s=remaining,
                                 endpoint_error_m=endpoint_error,follow_error_m=follow_error)
                    if not extend:
                        if gap>brake:
                            raise NoPlan("terminal_reversal")
                        return
                    entered_terminal=True
                if now >= active.start + active.points[-1].t:
                    raise NoPlan("rolling_spline_exhausted")
                # Even a simultaneous loss of telemetry about replanning and
                # spline delivery cannot authorize the tail of a local piece.
                # EGO's maximum stride is 1.20 m, leaving 0.40 m for delivery.
                if (math.dist(active.points[-1].position, local) > .35 and
                        math.dist(ref.position, active.points[0].position) > 1.60):
                    raise NoPlan("planner_timeout")
                err = np.asarray(ref.position)-position
                error = np.linalg.norm(err)
                if error > MOTION["max_follow_error_m"]:
                    raise NoPlan("tracking_divergence")
                # Only the current validated spline supplies velocity feed-forward.
                # E2 slews the heading in turns without changing any EGO knots.
                ahead = active.sample(now+.48)
                v = np.array(ahead.velocity)+.9*err
                v /= max(1., np.linalg.norm(v)/MOTION["speed_mps"])
                if self.mode == "E2" and math.hypot(*v[:2]) > .12:
                    delta = math.remainder(math.atan2(v[1], v[0])-yaw, 2*math.pi)
                    step = min(tick-last_tick, .12)*.9
                    yaw += max(-step, min(step, delta))
                last_tick = tick
                extra = {}
                if (self.mode == "E2" and final and distance >= 1. and not passes
                        and not self.fault and not getattr(self.inject, "fault", None)):
                    cap = approach_cap(local-position, velocity, v,
                                       active.start+active.points[-1].t-now,
                                       math.dist(active.points[-1].position, local), float(error))
                    if cap is not None:
                        extra["approach_cap"] = dict(**cap, original=(self.reg.R @ v).tolist(),
                                                     target=self.reg.world(local+p.center).tolist(),
                                                     wall_ns=wall_ns)
                        v = v*cap["scale"]
                self.send(v, yaw)
                command_count += 1
                self.log("rolling_reference", **self.keys[p.seq], ros_ns=now_ns,
                         odom_ns=stamp, trajectory=active.traj_id, position=world.tolist(),
                         velocity=(self.reg.R @ velocity).tolist(), error_m=float(error), gap_m=gap,
                         reference=self.reg.world(np.asarray(ref.position)+p.center).tolist(),
                         reference_velocity=(self.reg.R @ ref.velocity).tolist(),
                         command=(self.reg.R @ v).tolist(), **extra)
                time.sleep(.035)
        except NoPlan as exc:
            if previous is None:
                self.log("plan", ok=False, reason=str(exc), goal=p.seq,
                         ms=(time.monotonic()-start)*1000)
            raise
        finally:
            with p.lock:
                self.stop_stream()
                p.context = None
                p.pending.clear()
                p.player.cancel()
            p.cancel.publish(message(**key, through_goal_id=p.seq))
            self.log("rolling_cancel", **self.keys[p.seq], ros_ns=clock())
            self.log("rolling_limit_end", **self.keys[p.seq], sim_ns=clock(), wall_ns=time.monotonic_ns(),
                     last_progress_wall_ns=progress_wall_ns)

    def vertex(self, target, actual, settled):
        self.log("rolling_vertex", generation=self.generation, goal=self.p.seq, mode=self.mode,
                 target=target, position=list(actual), gap_m=math.dist(target, actual),
                 settled=settled, ros_ns=clock())

    def brake(self, reason):
        self.stop_stream()
        self.log("rolling_brake", generation=self.generation, goal=self.p.seq, mode=self.mode,
                 reason=reason, ros_ns=clock())
        self.release_fault()
        self.flight.hold()
        stamp, pos, vel = self.state()
        self.log("rolling_stopped", generation=self.generation, goal=self.p.seq, mode=self.mode,
                 reason=reason, position=self.reg.world(pos).tolist(), velocity=(self.reg.R @ vel).tolist(),
                 odom_ns=stamp, ros_ns=clock())

    def recover(self, reason, yaw):
        """At most one fresh request per vertex, only after a verified stationary hold."""
        p = self.p
        previous = self.keys.get(p.seq)
        if not previous:
            raise NoPlan(reason)
        if reason == "unknown_trajectory":
            for turn in (-.28, .28, 0.):
                self.flight.turn(yaw+turn)
        ready = p.ensure(self.flight.check)
        if (ready["gateway_session_id"] != previous["gateway"] or
                ready["planner_session_id"] != previous["planner"]):
            raise NoPlan("session_changed")
        self.log("rolling_recovery", **previous, reason=reason, ros_ns=clock())

    def rolling(self, points, moving):
        flight = self.flight
        completed = False
        while points:
            pose = flight.pose()
            start = pose[:3]
            if math.dist(start, points[0]) <= MOTION["arrival_m"]:
                points.pop(0)
                continue
            count = straight_prefix(start, points)
            target, passes = points[count-1], points[:count-1]
            del points[:count]
            yaw = pose[3]
            if math.dist(start[:2], target[:2]) > .12:
                yaw = math.atan2(target[1]-start[1], target[0]-start[0])
            if not moving or abs(math.remainder(yaw-pose[3], 2*math.pi)) > math.radians(105):
                flight.turn(yaw)
            for attempt in range(2):
                try:
                    self.track(target, passes, flight.pose()[3], final=not points)
                    break
                except NoPlan as exc:
                    if self.mode != "E2" or attempt or str(exc) not in RECOVERABLE:
                        raise
                    self.brake(str(exc))
                    self.recover(str(exc), yaw)
            moving = self.mode == "E2" and bool(points)
            if not moving:
                flight.hold()
            actual = flight.pose()[:3]
            if math.dist(actual, target) > MOTION["ego_settled_m"]:
                raise NoPlan("arrival_drift")
            if math.dist(actual, target) >= math.dist(start, target)-.05:
                raise NoPlan("no_progress")
            self.vertex(target, actual, not moving)
            completed = True
        if not completed:
            raise NoPlan("empty_route")
        if moving:
            flight.hold()

    def run(self, route):
        ready = self.p.ensure(self.flight.check)
        self.epoch = ready["gateway_session_id"], ready["planner_session_id"]
        deadline = time.monotonic()+.5
        while self.measured is None and time.monotonic() < deadline:
            self.flight.check()
            time.sleep(.01)
        self.state()
        points = vertices(route)
        moving = False
        while True:
            try:
                if self.mode == "E0":
                    fly_route(self.flight, points, self.flight.pose()[2], self.generation, self.log)
                else:
                    self.rolling(points.copy(), moving)
                if self.fault:
                    raise NoPlan("injection_not_observed")
                self.log("rolling_complete", generation=self.generation, goal=self.p.seq,
                         mode=self.mode, ros_ns=clock())
                return self.generation
            except Redirect as redirect:
                self.generation += 1
                points = redirect.route
                moving = self.mode == "E2"
                self.log("rolling_retarget", generation=self.generation, retired_goal=self.p.seq,
                         mode=self.mode, route=points, ros_ns=clock())
                if not moving:
                    self.flight.hold()


def follow_route(flight, route, generation=1, *, inject=None):
    if (not flight.airborne or not flight.stack.running or not flight.stack.ego or
            not flight.stack.px4 or not all((flight.planner, flight.servo, flight.monitor,
                                             flight.telemetry, flight.registration))):
        raise RuntimeError("owned airborne PX4 SITL with monitored EGO required")
    if type(generation) is not int or generation <= 0:
        raise ValueError("positive route generation required")
    if inject is not None and flight.stack.args.stage != "smoke":
        raise ValueError("failure injection requires an unscored smoke run")
    owner = Route(flight, generation, inject)
    with flight.planner.lock:
        if flight.planner.context or flight.planner.outdoor:
            raise RuntimeError("another route is active")
        flight.planner.outdoor = owner
    with flight.servo.mutex:
        flight.servo.audit = owner
    try:
        return owner.run(route)
    except BaseException as exc:
        try:
            owner.brake(str(exc) or type(exc).__name__)
        except Exception as stop_error:
            owner.log("rolling_stop_unverified", reason=str(stop_error))
            raise exc from stop_error
        raise
    finally:
        owner.stop_stream()
        with flight.planner.lock:
            flight.planner.outdoor = None
        with flight.servo.mutex:
            flight.servo.audit = None
