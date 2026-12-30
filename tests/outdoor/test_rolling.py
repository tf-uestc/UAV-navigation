"""Protocol replay with synthetic spline packets and a fixed odometry tape, never a flight score."""
import json
import math
import sys
import threading
import unittest
from types import SimpleNamespace as NS
from unittest.mock import patch

import numpy as np

from adapters.airsim.ego import Planner
from adapters.airsim.geometry import Registration, Reject
from adapters.airsim.motion import Motion
from adapters.airsim.rolling import follow_route, handover, straight_prefix, verify_profile
from adapters.airsim.sitl_stream import Setpoints
from navigation_core.continuous import MOTION, NoPlan
from navigation_core.trajectory import TrajectoryBuffer


def stamp(s):
    ns = int(round(s*1e9))
    return NS(to_sec=lambda: ns/1e9, to_nsec=lambda: ns)


def packet(goal, tid, t, x, speed=.5, duration=4.):
    return NS(mission_id="test", planner_session_id="planner", goal_id=goal, traj_id=tid,
              start_time=stamp(t), order=3, emergency_stop=False, knots=[0.]*4+[duration]*4,
              pos_pts=[NS(x=x+speed*duration*i/3, y=0., z=1.45) for i in range(4)])


class Journal:
    start = 0.

    def __init__(self):
        self.rows = []

    def __call__(self, event, **row):
        self.rows.append(json.loads(json.dumps(dict(event=event, **row), allow_nan=False)))

    def get(self, name):
        return [row for row in self.rows if row["event"] == name]


class Replay:
    """Scripted MAVROS samples and ROS callbacks. No AirSim client and no FCU endpoint."""
    def __init__(self, mode="E2", corrupt=None):
        self.t, self.x, self.origin, self.last_relay = 20., 0., 0., 20.
        self.tid, self.turns, self.holds = 0, [], []
        self.requests, self.cancels, self.issued = [], [], []
        self.corrupt = corrupt
        self.log = Journal()
        self.stack = NS(running=True, ego=True, px4=True, args=NS(stage="smoke"))
        self.airborne, self.monitor = True, NS(travel=0.)
        self.registration = Registration([1., 2., 11.], 0., [400., -300., 30.], 0.)
        self.telemetry = NS(current=lambda: (np.array([1.+self.x, 2., 11.]), np.eye(3)))
        p = self.planner = Planner.__new__(Planner)
        p.mode, p.seq, p.mission, p.log = mode, 0, "test", self.log
        p.center, p.telemetry, p.lock = np.array([1., 2., 9.55]), self.telemetry, threading.RLock()
        p.context = p.outdoor = p.abort = p.lidar = p.heartbeat = None
        p.player, p.pending = TrajectoryBuffer(), []
        p.request = NS(publish=self.request, get_num_connections=lambda: 1)
        p.cancel = NS(publish=lambda m: self.cancels.append(json.loads(m.data)), get_num_connections=lambda: 1)
        p.odom = NS(publish=lambda m: setattr(self, "last_relay", self.t))
        p.ensure = self.ensure
        servo = self.servo = Setpoints.__new__(Setpoints)
        servo.telemetry = self.telemetry
        servo.mutex, servo.heading = threading.Lock(), 0.
        servo.audit = servo.tag = None
        servo.set_velocity = self.issue
        self.time = NS(monotonic=lambda: self.t, monotonic_ns=lambda: round(1e9*self.t), sleep=self.tick)

    def pose(self):
        return [400.+self.x, -300., 30., 0.]

    def check(self):
        if self.t > 120.:
            raise AssertionError("test deadline")

    def remaining(self):
        return 200.-self.monitor.travel

    def turn(self, yaw):
        self.turns.append(yaw)
        self.tick(.05)

    def hold(self):
        self.holds.append(self.x)
        self.tick(.65)

    def move(self, point, ticket):
        return Motion.move(self, point, ticket)

    def velocity(self, v):
        Motion.velocity(self, v)

    def issue(self, v, **kw):
        Setpoints.set_velocity(self.servo, v, **kw)
        self.issued.append((self.x, kw["tag"], np.array(v)))
        observation = self.servo.audit.command(self.t, self.telemetry.current()[0], v, 0., kw["tag"], False)
        self.log("velocity_command", **observation)

    def tick(self, dt):
        self.t += dt
        p = self.planner
        if p.context:
            # Independent tape at 0.5 m/s. No feedback from the issued commands.
            self.x += dt*.5
            self.monitor.travel += dt*.5
        msg = NS(header=NS(frame_id="map", stamp=stamp(self.t)), child_frame_id="base_link",
                 pose=NS(pose=NS(position=NS(x=1.+self.x, y=2., z=11.), orientation=NS(w=1., x=0., y=0., z=0.))),
                 twist=NS(twist=NS(linear=NS(x=.5 if p.context else 0., y=0., z=0.))))
        p.relay(msg)
        if p.mode != "E0":
            p.timing(NS(status="READY", reason="known_space_guard", map_ready=True,
                        planner_session_id="planner", header=msg.header))
        p.readiness(NS(data=json.dumps(dict(ready=True, gateway_session_id="gateway",
                                            planner_session_id="planner"))))
        if p.context and self.t-self.last_relay > .25:
            self.result("NOT_READY", "stale_map_or_odometry")
        if p.context and p.mode != "E0" and self.x-self.origin > .85 and self.target-self.x > .4:
            self.emit()

    def ensure(self, check, goal=None):
        self.tick(.01)
        return self.planner.ready[1]

    def request(self, msg):
        row = json.loads(msg.data)
        self.requests.append(row)
        self.target = row["goal"][0]
        self.result("ACCEPTED")
        self.emit()

    def result(self, status, reason=""):
        self.planner.result(NS(data=json.dumps(dict(status=status, reason=reason,
            goal_id=self.planner.seq, mission_id="test", gateway_session_id="gateway",
            planner_session_id="planner", traj_id=self.tid))))

    def emit(self):
        self.tid += 1
        self.origin = self.x
        p = self.planner
        msg = packet(p.seq, self.tid, self.t, self.x, duration=min(4., 2*(self.target-self.x)))
        if self.corrupt:
            self.corrupt(self, msg)
        if p.mode != "E0":
            p.timing(NS(goal_id=p.seq, mission_id="test", planner_session_id="planner",
                        header=NS(stamp=stamp(self.t)), status="ROLLING_PLAN",
                        reason=json.dumps(dict(ok=True, trajectory=self.tid, ms=1.2,
                                               attempt=self.tid, reason="replan"))))
        p.spline(msg)
        self.result("OK")

    def run(self, route=(3.,), inject=None):
        modules = {"rospy": NS(Time=NS(now=lambda: stamp(self.t))), "std_msgs.msg": NS(String=NS)}
        with patch.dict(sys.modules, modules), patch("adapters.airsim.rolling.clock", lambda: stamp(self.t).to_nsec()), \
                patch("adapters.airsim.rolling.time", self.time), patch("adapters.airsim.motion.time", self.time), \
                patch("adapters.airsim.ego.time", self.time):
            return follow_route(self, [[400.+x, -300., 30.] for x in route], 7, inject=inject)


def once(kind, at=.25, **payload):
    events = [dict(kind=kind, **payload)]
    def inject(ctx):
        if events and ctx["distance_m"] >= at:
            return events.pop()
    return inject

class FlightProtocol(unittest.TestCase):
    def test_cap_bound_to_current_final_cubic_and_not_faults(self):
        for mode, route, fault, enabled in (("E2",(3.,),None,True), ("E1",(3.,),None,False),
                                            ("E2",(.86,),None,False), ("E2",(3.,),"stale_map",False)):
            callback = lambda context: None
            callback.fault = fault
            f = Replay(mode)
            f.run(route, inject=callback)
            rows = f.log.get("rolling_reference")
            adjusted = [r for r in rows if "approach_cap" in r]
            self.assertIs(bool(adjusted), enabled)
            for r in adjusted:
                c = r["approach_cap"]
                self.assertLess(c["scale"], 1.)
                self.assertGreater(c["remaining_s"], .75)
                self.assertLessEqual(c["endpoint_error_m"], .03)
                self.assertEqual(c["target"], [403.,-300.,30.])
                self.assertGreater(c["wall_ns"], 0)
                np.testing.assert_allclose(r["command"], np.asarray(c["original"])*c["scale"])
            self.assertEqual(f.planner.context, None)

    def test_a_healthy_gateway_cannot_mask_a_stalled_ego_thread(self):
        for mode in ("E1", "E2"):
            f = Replay(mode)
            with self.assertRaisesRegex(NoPlan, "planner_heartbeat_stale"):
                f.run(inject=once("planner_stall"))
            self.assertEqual(len(f.requests), 1)
            self.assertTrue(f.planner.ready[1]["ready"])
            self.assertLess(f.x, .48)
            self.assertTrue(f.log.get("rolling_stopped"))
            self.assertGreater(f.log.get("rolling_restore")[0]["dropped"], 0)

    def test_late_transient_status_cannot_downgrade_emergency(self):
        def stop(f, msg):
            msg.emergency_stop = True
            f.planner.spline(msg)
            f.result("MAP_NOT_READY", "stale_map_or_odometry")
        f = Replay("E2", stop)
        with self.assertRaisesRegex(NoPlan, "emergency_stop"):
            f.run()
        self.assertEqual(len(f.requests), 1)
        self.assertFalse(f.log.get("rolling_recovery"))
        self.assertFalse(f.issued)

    def test_unknown_retakes_bearings_once_but_occupied_is_terminal(self):
        def denied(f, msg):
            f.result("FAILED", "unknown_trajectory")
        f = Replay("E2", denied)
        with self.assertRaisesRegex(NoPlan, "unknown_trajectory"):
            f.run()
        self.assertEqual(len(f.requests), 2)
        self.assertEqual(len(f.turns), 4)
        self.assertFalse(f.issued)
        f = Replay("E2", lambda replay, msg: replay.result("FAILED", "occupied_trajectory"))
        with self.assertRaisesRegex(NoPlan, "occupied_trajectory"):
            f.run()
        self.assertEqual(len(f.requests), 1)
        self.assertFalse(f.issued)

    def test_dropped_updates_cannot_coast_to_the_local_endpoint(self):
        f = Replay("E1")
        emit = f.emit
        f.emit = lambda: emit() if not f.tid else None
        with self.assertRaisesRegex(NoPlan, "planner_timeout"):
            f.run((5.,))
        self.assertLess(f.x, 1.65)
        self.assertEqual(len(f.log.get("raw_spline")), 1)

    def test_session_changes_and_inexact_splices_are_terminal(self):
        f = Replay("E2")
        old_tick = f.tick
        def restart(dt):
            old_tick(dt)
            if f.x > .25:
                f.planner.ready[1]["planner_session_id"] = "retired"
        f.time.sleep = restart
        with self.assertRaisesRegex(NoPlan, "session_changed"):
            f.run()
        self.assertEqual(len(f.requests), 1)
        def kink(f, msg):
            if f.tid > 1:
                msg.pos_pts[1].y += .05
        f = Replay("E2", kink)
        with self.assertRaisesRegex(NoPlan, "discontinuous_handover"):
            f.run()
        self.assertFalse(f.log.get("rolling_handover")[-1]["exact_c2"])

    def test_one_far_goal_and_multiple_moving_replans(self):
        for mode in ("E1", "E2"):
            with self.subTest(mode=mode):
                f = Replay(mode)
                self.assertEqual(f.run((1., 2., 3., 4.)), 7)
                self.assertEqual(len(f.requests), 1)
                np.testing.assert_allclose(f.requests[0]["goal"], [4., 0., 1.45])
                self.assertEqual(len(f.holds), 1)
                self.assertEqual(len(f.log.get("rolling_vertex")), 4)
                joins = f.log.get("rolling_handover")
                self.assertGreaterEqual(len(joins), 3)
                self.assertTrue(all(row["exact_c2"] for row in joins))
                self.assertEqual(len(f.log.get("rolling_plan")), len(f.log.get("raw_spline")))
                self.assertEqual(len(f.log.get("rolling_reference")), len(f.issued))
                self.assertTrue(all(np.linalg.norm(cmd) <= MOTION["speed_mps"] for _, _, cmd in f.issued))
                self.assertTrue(all(np.linalg.norm(cmd) > .1 for x, _, cmd in f.issued if .3 < x < 3.5))
                self.assertEqual(f.cancels[0]["through_goal_id"], 1)
                self.assertIsNone(f.planner.context)
                self.assertIsNone(f.planner.player.active)
                self.assertIsNone(f.servo.audit)
                self.assertEqual(f.servo.due, 0.)

    def test_e0_uses_existing_segment_cap(self):
        f = Replay("E0")
        self.assertEqual(f.run((4.,)), 7)
        np.testing.assert_allclose([r["goal"][0] for r in f.requests], [2.4, 4.])
        self.assertEqual(len(f.log.get("rolling_request")), 2)
        self.assertEqual(len(f.log.get("raw_spline")), 2)
        self.assertEqual(len(f.log.get("settled_leg")), 1)
        self.assertEqual(len(f.holds), 2)

    def test_retarget_retires_identity_and_cancels_old_goal(self):
        f = Replay()
        self.assertEqual(f.run(inject=once("retarget", route=[[404., -300., 30.]])), 8)
        self.assertEqual([row["goal_id"] for row in f.requests], [1, 2])
        self.assertEqual([row["through_goal_id"] for row in f.cancels], [1, 2])
        tags = [(tag["generation"], tag["goal"]) for _, tag, _ in f.issued]
        self.assertEqual(set(tags), {(7, 1), (8, 2)})
        self.assertEqual(tags, sorted(tags))
        self.assertEqual(len(f.log.get("rolling_complete")), 1)
        self.assertGreater(f.x, 3.7)

    def test_abort_brakes_and_never_replays(self):
        for kind in ("cancel", "emergency_stop", "stale_odom", "stale_map", "planner_timeout"):
            with self.subTest(kind=kind):
                f = Replay("E1")
                with self.assertRaises(NoPlan):
                    f.run(inject=once(kind))
                self.assertEqual(len(f.requests), 1)
                self.assertEqual(len(f.cancels), 1)
                self.assertEqual(f.servo.due, 0.)
                self.assertIsNone(f.planner.player.active)
                self.assertFalse(f.log.get("rolling_complete"))
                self.assertTrue(f.log.get("rolling_stopped"))
                if kind.startswith("stale") or kind == "planner_timeout":
                    self.assertGreater(f.log.get("rolling_restore")[0]["dropped"], 0)
                if kind == "emergency_stop":
                    self.assertTrue(f.log.get("raw_spline")[-1]["emergency"])

    def test_e2_only_recovers_bounded_transient_failures_at_rest(self):
        for kind in ("stale_odom", "stale_map", "planner_timeout"):
            f = Replay()
            self.assertEqual(f.run(inject=once(kind)), 7)
            self.assertEqual(len(f.requests), 2)
            events = [row["event"] for row in f.log.rows]
            self.assertLess(events.index("rolling_stopped"), events.index("rolling_recovery"))
            self.assertEqual(f.cancels[0]["through_goal_id"], 1)
            self.assertTrue(any(tag["goal"] == 2 for _, tag, _ in f.issued))
        for kind in ("cancel", "emergency_stop"):
            f = Replay()
            with self.assertRaises(NoPlan):
                f.run(inject=once(kind))
            self.assertFalse(f.log.get("rolling_recovery"))
        f = Replay()
        with self.assertRaisesRegex(NoPlan, "stale_map_or_session"):
            f.run(inject=lambda ctx: dict(kind="stale_map") if ctx["trajectory"] else None)
        self.assertEqual(len(f.requests), 2)

    def test_rejects_stale_jump_and_bad_numbers(self):
        def inject(case):
            def mutate(f, msg):
                if case == "nonfinite":
                    msg.pos_pts[0].x = math.nan
                elif case == "expired":
                    msg.start_time = stamp(f.t-.4)
                elif case == "identity":
                    msg.goal_id += 1
                elif case == "jump" and f.tid > 1:
                    for pt in msg.pos_pts:
                        pt.x += .4
                elif case == "retired" and f.tid > 1:
                    msg.traj_id = 1
            return mutate
        for case in ("nonfinite", "expired", "identity", "jump", "retired"):
            f = Replay("E1", inject(case))
            with self.subTest(case=case), self.assertRaises(NoPlan):
                f.run()
            self.assertFalse(f.log.get("rolling_complete"))
            self.assertTrue(f.log.get("rolling_brake"))
            self.assertEqual(f.servo.due, 0.)

    def test_polygon_and_rollback_are_not_straight_prefixes(self):
        points = [[1., 0., 0.], [2., 0., 0.], [2., 1., 0.]]
        self.assertEqual(straight_prefix([0., 0., 0.], points), 2)
        self.assertEqual(straight_prefix([0., 0., 0.], points[:2]+points[:1]), 2)
        self.assertEqual(straight_prefix([0., 0., 0.], [[0., 0., 1.], [0., 0., 2.]]), 2)
        with self.assertRaisesRegex(NoPlan, "nonoverlapping"):
            handover(packet(1, 1, 2., 0.), packet(1, 2, 6., 2.))

    def test_profile_and_security_boundaries(self):
        f = Replay()
        f.stack.args.stage = "mission"
        with self.assertRaises(ValueError):
            f.run(inject=once("cancel"))
        f.stack.px4 = False
        with self.assertRaisesRegex(RuntimeError, "owned airborne"):
            f.run()
        f.planner.ready = (20., {"planner_session_id": "abc"})
        with self.assertRaisesRegex(RuntimeError, "profile"):
            verify_profile(f.planner, lambda name, default: False)


class Stream(unittest.TestCase):
    def test_dispatch_and_stale_telemetry_brake(self):
        for stale in (False, True):
            f = Replay()
            s = f.servo
            s.closed, s.error = threading.Event(), None
            s.log, s.api = f.log, NS(YawMode=lambda rate, degrees: degrees)
            s.last, s.sent, s.max_gap = 0., 0, 0.
            s.audit = NS(command=lambda when, pos, v, heading, tag, holding: dict(
                tag=tag, command=v.tolist(), holding=holding))
            if stale:
                def missing():
                    raise Reject("missing")
                s.telemetry.current = missing
            Setpoints.set_velocity(s, [.3, .2, .1], tag={"trajectory": 4})
            calls = []
            def dispatch(*args, **kwargs):
                calls.append(args)
                if not stale:
                    self.assertTrue(s.mutex.locked())
                def join():
                    self.assertFalse(s.mutex.locked())
                    s.closed.set()
                return NS(join=join)
            with patch("adapters.airsim.sitl_stream.connect",
                       return_value=NS(moveByVelocityAsync=dispatch)):
                s.stream()
            if stale:
                self.assertIsInstance(s.error, Reject)
                self.assertEqual(calls, [(0., 0., 0.)])
                self.assertEqual(s.due, 0.)
                self.assertTrue(f.log.get("rolling_blind_brake"))
            else:
                self.assertIsNone(s.error)
                self.assertEqual(calls, [(.2, .3, -.1)])
                self.assertEqual(f.log.get("velocity_command")[0]["command"], [.3, .2, .1])


if __name__ == "__main__":
    unittest.main()
