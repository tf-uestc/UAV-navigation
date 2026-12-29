"""SITL development bench. Private ROS + real EGO + synthetic depth/odometry only."""
import argparse
from collections import Counter
import json
import math
import os
from pathlib import Path
import socket
from types import SimpleNamespace
import threading
import time

import numpy as np

from adapters.airsim.ego import Planner
from adapters.airsim.geometry import RAY_NORM, Registration, rotation
from adapters.airsim.instances import guard
from adapters.airsim.motion import Motion
from adapters.airsim.ros_bridge import Telemetry
from adapters.airsim.stack import Stack, established, wait
from navigation_core.bspline import BSpline
from navigation_core.continuous import Journal, MOTION, NoPlan
from navigation_core.storage import write_json


class Plant:
    """Generate only local ROS messages. There is no physical vehicle, RPC or MAVLink output."""
    def __init__(self, stack, out):
        import rospy
        from nav_msgs.msg import Odometry
        from mavros_msgs.msg import State
        self.stack, self.out = stack, out
        self.log = Journal(out/"events.jsonl")
        self.odom = rospy.Publisher("/mavros/local_position/odom", Odometry, queue_size=3)
        self.state = rospy.Publisher("/mavros/state", State, queue_size=2)
        self.telemetry = Telemetry()
        self.planner = Planner(stack, self.telemetry, self.log)
        self.mutex = threading.Lock()
        self.stop = threading.Event()
        self.error = None
        self.yaw = 0.
        self.heading = 0.
        self.pos = np.array([0., 0., 1.45])
        self.vel = np.zeros(3)
        self.speed = np.zeros(3)
        self.dynamic = False
        self.front_m = 9.
        self.samples = []
        self.thread = threading.Thread(target=self.feed, daemon=True)

    def check(self):
        self.stack.check()
        if self.error:
            raise self.error
        self.telemetry.current()

    def feed(self):
        import rospy
        from nav_msgs.msg import Odometry
        from mavros_msgs.msg import State
        try:
            last = time.monotonic()
            while not self.stop.is_set():
                now = time.monotonic()
                with self.mutex:
                    dt = now-last
                    if self.dynamic:
                        self.vel += (self.speed-self.vel)*(1.-math.exp(-dt/.20))
                        self.pos += dt*self.vel
                        diff = math.remainder(self.heading-self.yaw, 2.*math.pi)
                        self.yaw += min(2.*dt,max(-2.*dt,diff))
                    pos, yaw, vel = self.pos.copy(), self.yaw, self.vel.copy()
                last = now
                stamp = rospy.Time.now()
                att = rotation(yaw)
                msg = Odometry()
                msg.header.stamp, msg.header.frame_id, msg.child_frame_id = stamp, "map", "base_link"
                msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z = pos
                msg.pose.pose.orientation.w = math.cos(yaw/2)
                msg.pose.pose.orientation.z = math.sin(yaw/2)
                body = msg.twist.twist.linear
                body.x, body.y, body.z = att.T @ vel
                self.state.publish(State(connected=True, armed=False))
                self.odom.publish(msg)
                front = self.front_m
                if len(self.samples) % 3 == 0 and front is not None:
                    self.planner.depth(stamp.to_nsec(), pos, att, front*RAY_NORM)
                self.samples.append([now-self.log.start, *pos, yaw, *vel])
                self.stop.wait(.02)
        except BaseException as exc:
            self.error = exc

    def start(self):
        self.thread.start()
        wait(lambda: self.telemetry.latest and self.telemetry.link, 8., self.stack.check, "synthetic odometry")
        self.planner.ensure(self.check)
        time.sleep(1.6)
        self.check()

    def close(self):
        self.stop.set()
        if self.thread.ident is not None:
            self.thread.join(4.)
        if self.thread.is_alive() or self.error:
            raise RuntimeError("synthetic plant did not stop cleanly") from self.error
        np.savetxt(self.out/"motion.csv", self.samples, fmt="%.6f", delimiter=",",
                   header="t,x,y,z,yaw,vx,vy,vz", comments="")


def sweep(plant, short=False, lengths=None):
    """Hold a fixed observed start, vary distance & velocity estimates, never follow a setpoint."""
    from ego_planner.msg import Bspline
    import rospy

    class Received(Exception):
        pass

    def no_output(_):
        raise Received()

    incoming = {}
    planner = plant.planner
    def record(msg):
        if msg.mission_id == planner.mission and not msg.emergency_stop:
            incoming.setdefault(msg.goal_id, msg)
    subscription = rospy.Subscriber("/uav/planning/trajectory", Bspline, record, queue_size=8)
    time.sleep(.45)
    distances = [.19, .201, .21, .22, .25, .30, .35, .40, .45, .48, .50, .519, .52, .6, 1.2, 2.4]
    if not short:
        distances = sorted(set(distances + [x/100 for x in range(20, 61)]))
    if lengths is not None:
        distances = json.loads(lengths.read_bytes())
        if not isinstance(distances, list) or not 1 <= len(distances) <= 100 or not all(
                type(v) in (int,float) and .2 <= v <= 2.4 for v in distances):
            raise ValueError("expected a bounded list of anonymous local lengths")
    rows = []
    for vx in ([0.] if short else [0., -.05, .05]):
        with plant.mutex:
            plant.vel[0] = vx
        time.sleep(.25)
        for dist in distances:
            if dist < .2 and vx:
                continue
            seq = planner.seq
            begin = time.monotonic()
            try:
                planner.follow(plant.pos+[dist,0.,0.], 0., plant.check, no_output)
                result = "no_motion"
            except Received:
                result = "ok"
            except NoPlan as exc:
                result = str(exc)
            row = dict(distance=dist, vx=vx, result=result, elapsed_s=time.monotonic()-begin,
                       requests=planner.seq-seq)
            time.sleep(.10)
            if planner.seq > seq and planner.seq in incoming:
                msg = incoming[planner.seq]
                xyz = [(p.x,p.y,p.z) for p in msg.pos_pts]
                curve = BSpline(xyz, msg.knots, msg.order)
                values = list(curve.samples())
                row.update(duration=curve.duration, speed=max(math.hypot(*v) for _,_,v,_ in values),
                           accel=max(math.hypot(*a) for _,_,_,a in values),
                           xy=max(max(abs(p[0]),abs(p[1])) for _,p,_,_ in values),
                           z=max(abs(p[2]) for _,p,_,_ in values))
                plant.log("bench_curve", xyz=xyz, knots=list(msg.knots), degree=msg.order,
                          seq=planner.seq, **row)
            elif result in ("ok","spline_outside_limits"):
                raise AssertionError("missing spline recording")
            rows.append(row)
    subscription.unregister()
    return dict(kind="short_leg_grid" if lengths is None else "residual_length_grid",
                rows=rows, counts=dict(Counter(r['result'] for r in rows)))


class SyntheticMotion(Motion):
    """Production stage, turn, brake and tracker. Replace only the vehicle I/O."""
    def __init__(self, plant):
        self.plant = plant
        self.telemetry, self.planner, self.log = plant.telemetry, plant.planner, plant.log
        self.servo = SimulatedHold(plant)
        self.registration = Registration(plant.pos, 0., [31.,-55.,10.], 0.)

    def check(self):
        self.plant.check()

    def remaining(self):
        return 200.

    def velocity(self, v):
        if not np.isfinite(v).all() or np.linalg.norm(v) > MOTION["speed_mps"]+1.e-6:
            raise AssertionError("command out of range")
        with self.plant.mutex:
            self.plant.speed[:] = v
        time.sleep(.035)


class SimulatedHold:
    def __init__(self, plant):
        self.plant = plant

    def hold(self, heading=None):
        with self.plant.mutex:
            self.plant.speed.fill(0.)
            if heading is not None:
                self.plant.heading = heading


def loop(plant):
    from navigation_core.continuous import fly_route
    flight = SyntheticMotion(plant)
    origin = np.asarray(flight.pose()[:3])
    # Short starts, a clipped approach with a short remainder, turns and
    # the return to the origin. No target labels or navigation model.
    corners = [[.21,0.], [.55,0.], [3.15,0.], [3.15,2.], [0.,2.], [0.,0.]]
    plant.dynamic = True
    flight.hold()
    fly_route(flight, [list(origin[:2]+xy) for xy in corners], origin[2], 1, plant.log)
    flight.turn(0.)
    current = flight.pose()
    gap = math.dist(current[:3], origin)
    records = plant.log.rows
    legs = [q['gap_m'] for q in records if q['event']=='settled_leg']
    plans = [q for q in records if q['event']=='plan']
    failed = [q['reason'] for q in plans if not q['ok']]
    if (gap > MOTION['ego_settled_m'] or len(legs)!=len(corners) or abs(current[3])>.0524
            or not plans or any(x!='unknown_trajectory' for x in failed)):
        raise AssertionError((gap,legs,failed))
    return dict(kind="synthetic_loop", corners=corners, closure_m=gap, yaw_error_rad=current[3],
                leg_gaps_m=legs, successful_plans=len(plans)-len(failed), failed=failed,
                max_speed_mps=max(math.hypot(*q[-3:]) for q in plant.samples))


def drift(plant):
    """Controlled fault at the first post-tracking hold, in the synthetic plant only.

    Preserve the production turn, tracking, planning and arrival checks. Each
    condition starts 1.2 m from a new goal. Only the first brake is perturbed.
    """
    from navigation_core.continuous import navigate
    from navigation_core.interfaces import EndEpisode, Frame, Observation, PoseENU

    class Leg:
        # The old route loop lives inside navigate(). Use that same entry
        # point on both revisions with a single prescribed local intention.
        def __init__(self, destination):
            self.destination = destination
            self.calls = SimpleNamespace(closed=False)

        def fork(self):
            return self

        def plan(self, folder):
            if folder.name == "step-000":
                return dict(kind="visit", route=[self.destination.tolist()])
            return dict(kind="halt", reason="fixture_complete")

        def survey(self):
            p = PoseENU(*flight.pose())
            frame = Frame("synthetic", 1, p)
            obs = Observation((128,0,127.5,0,128,127.5,0,0,1), (frame,), origin=p)
            write_json(self.out/"views.json", obs.record())

    class BrakeExperiment(SyntheticMotion):
        target = None
        residual = None
        followed = False

        def velocity(self, v):
            self.followed = True
            super().velocity(v)

        def hold(self):
            super().hold()
            if self.residual is not None and self.followed:
                # A deterministic position-estimate step after braking. Do not
                # edit the measured position in the adapter or the planner.
                with plant.mutex:
                    original = plant.pos.copy()
                    plant.pos[:] = self.target - [self.residual, 0., 0.]
                    plant.vel.fill(0.)
                    shift = math.dist(plant.pos, original)
                plant.log("synthetic_drift", first_hold_m=self.residual, shift_m=shift)
                self.residual = None
                time.sleep(.22)
                self.check()

    flight = BrakeExperiment(plant)
    plant.dynamic = True
    flight.hold()
    rows = []
    for ticket, residual in enumerate((.17, .185, .195, .215, .24, .245, .255, .31, .365), 1):
        offset = len(plant.log.rows)
        dest = np.array(flight.pose()[:3]) + [1.2, 0., 0.]
        flight.target = flight.registration.local(dest)
        flight.followed = False
        flight.residual = residual
        begin = time.monotonic()
        scripted = Leg(dest)
        directory = plant.out/("condition-%02d" % ticket)
        directory.mkdir()
        try:
            navigate(flight, scripted, scripted, directory, plant.log)
        except EndEpisode as exc:
            if str(exc) != "fixture_complete":
                raise
        else:
            raise AssertionError("expected fixture end")
        elapsed = time.monotonic() - begin
        events = plant.log.rows[offset:]
        failures = [e["reason"] for e in events if e["event"] == "replan" and "consecutive" in e]
        result = failures[-1] if failures else "completed"
        fault, = [e for e in events if e["event"] == "synthetic_drift"]
        goals = [e for e in events if e["event"] == "local_goal"]
        plans = [e for e in events if e["event"] == "plan"]
        if not plans or not plans[0]["ok"] or flight.residual is not None:
            raise AssertionError("control leg failed")
        rows.append(dict(first_hold_m=residual, shift_m=fault["shift_m"], result=result,
                         local_goals=len(goals), plans=len(plans),
                         hysteresis=any(e["event"] == "settled_leg" and e["used_hysteresis"] for e in events),
                         elapsed_s=elapsed, end_gap_m=math.dist(flight.pose()[:3],dest)))
        flight.hold()
    return dict(kind="synthetic_brake_step", rows=rows,
                counts=dict(Counter(r["result"] for r in rows)))


def run(case, out, lengths=None):
    if (case=="lengths") != (lengths is not None):
        raise ValueError("supply --lengths only for a residual length grid")
    out = out.resolve()
    guard(out)
    out.mkdir(parents=True)
    with socket.socket() as sock:
        sock.bind(("127.0.0.1",0))
        port = sock.getsockname()[1]
    stack = Stack(SimpleNamespace(controller="simpleflight", motion="ego"), None, out)
    stack.env.update(ROS_MASTER_URI="http://127.0.0.1:"+str(port))
    for k in ("ROS_MASTER_URI", "ROS_HOME", "ROS_LOG_DIR", "ROS_IP", "ROS_HOSTNAME"):
        os.environ[k] = stack.env[k]
    try:
        stack.start("master", ["roscore", "-p", str(port)])
        wait(lambda: established(port), 15, stack.check, "private master unavailable")
        import rospy
        rospy.init_node("ego_short_leg_probe", disable_signals=True)
        plant = Plant(stack, out)
        try:
            plant.start()
            if case in ("loop", "drift"):
                result = (loop if case == "loop" else drift)(plant)
            else:
                result = sweep(plant, case == "quick", lengths)
        finally:
            try:
                plant.close()
            finally:
                rospy.signal_shutdown("end of isolated bench")
        result.update(real_planner=True, rendered=False, controller=False, observations=len(plant.samples))
        write_json(out/"summary.json", result)
        print(json.dumps({k:v for k,v in result.items() if k!="rows"}), flush=True)
    finally:
        stack.__exit__()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("case", choices=["quick", "grid", "loop", "drift", "lengths"])
    ap.add_argument("out", type=Path)
    ap.add_argument("--lengths",type=Path)
    args = ap.parse_args()
    run(args.case, args.out, args.lengths)
