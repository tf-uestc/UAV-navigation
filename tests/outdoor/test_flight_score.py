"""Synthetic audit artifacts exercise the scoring contract without running any simulator."""
import copy
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from tools.outdoor.flight_score import KINDS, digest, score, summarize


START = [0., 0., 10.]
END = [4., 0., 10.]
BASE = 1798639200000000000
MONO = 820000000000
STEP = 100_000_000
WALL = 125_000_000


def fixture(folder, mode="E2", pause=0, fault=None, kind="straight"):
    dynamic = kind == "dynamic"
    initial = [8., 0., 10.] if dynamic else END
    route = dict(id="a", kind="fault" if fault else kind, split="D", start_enu=START,
                 vertices=[initial], gate_m=.5, timeout_s=30., fault=fault, trigger_m=.7)
    if dynamic:
        route.update(retarget_route=[END])
    attempt = dict(route_id="a", mode=mode, complete=not fault, stage="smoke", run_id="r001",
                   start_ok=True, reason=fault or "done", config_sha="a"*64, build_sha="b"*64,
                   manifest_sha=digest([route]))
    events, trace = [], []
    def event(name, i, offset=0., **fields):
        events.append(dict(event=name, s=10.+i*.125+offset, **fields))
    event("registered", -2, translation=[0., 0., 9.], transform=[[1,0,0],[0,1,0],[0,0,1]])
    event("flight_begin", 0, sim_ns=BASE, mono_ns=MONO)
    speed = [0.]*5+[.5]*20
    if fault:
        speed += [0.]*10
    else:
        speed += [0.]*pause + [.5]*60
    end = len(speed)
    speed += [0.]*13
    x = 0.
    for i, v in enumerate(speed):
        ros = BASE+10**10+i*WALL
        trace.append(dict(s=i*.125, sim_ns=BASE+i*STEP, mono_ns=MONO+i*WALL,
                          read_end_ns=MONO+i*WALL+3_000_000, ros_ns=ros, odom_ns=ros-10_000_000,
                          ned=[0.,x,-10.], velocity_ned=[0.,v,0.], acceleration_ned=[0.,0.,0.],
                          local_enu=[x,0.,1.], quaternion_xyzw=[0.,0.,0.,1.],
                          collision=False, collision_ns=0, object=""))
        x += v*.1
    second = 33 if dynamic else 53+pause if mode == "E0" else 35+pause
    for n, index in enumerate([5] if fault else [5, second]):
        g = 1+n if dynamic or mode == "E0" else 1
        tid, gen = n+1, 1+n if dynamic else 1
        key = dict(goal=g, generation=gen, mode=mode, gateway="gw", planner="epoch", mission="m")
        if not n or g == 2:
            target = ([2.4,0.,10.] if not n else END) if mode == "E0" else (END if n else initial)
            event("rolling_request", index, -.09, **key, target=target, local_goal=[target[0],0.,1.45])
            if mode == "E0":
                event("local_goal", index, -.1, start=START if not n else [2.4,0.,10.], goal=target)
            event("plan", index, -.01, goal=g, ms=80., ok=True)
        if mode != "E0":
            event("rolling_plan", index, -.02, **key, trajectory=tid, ok=True, ms=3.)
        t0 = trace[index]["ros_ns"]
        p = (index-5)*.05
        xyz = [[p+k*.4*9/3., 0., 1.45] for k in range(4)]
        event("raw_spline", index, -.015, **key, trajectory=tid, start_ns=t0,
              degree=3, xyz=xyz, knots=[0.]*4+[9.]*4, emergency=False)
        event("spline" if mode == "E0" else "rolling_accept", index, -.005, **key, trajectory=tid)
        until = 20 if fault else 32 if dynamic and not n else second if not n else end
        for i in range(index, until):
            if mode != "E0":
                event("rolling_reference", i, **key, trajectory=tid, command=[.4,0.,0.],
                      ros_ns=trace[i]["ros_ns"])
            event("velocity_command", i, .02, mode=mode, generation=gen, goal=g, trajectory=tid,
                  holding=False, command=[.4, 0., 0.], position=[trace[i]["ned"][1],0.,10.],
                  sent_s=10.+i*.125, ros_ns=trace[i]["ros_ns"])
    if fault:
        event("rolling_inject", 20, kind=fault, distance_m=.75, trajectory=1, goal=1, generation=1)
        if mode != "E0":
            event("rolling_cancel", 21, goal=1)
        event("rolling_brake", 21, .001, goal=1, reason="cancelled" if fault == "cancel" else fault)
        event("rolling_stopped", 31, goal=1, reason=fault)
    else:
        event("rolling_complete", end, -.01, generation=2 if dynamic else 1)
    if dynamic:
        event("rolling_inject", 32, kind="retarget", distance_m=1.35, trajectory=1, goal=1, generation=1)
        event("rolling_retarget", 32, .001, retired_goal=1, generation=2, route=[END])
    event("flight_end", end, sim_ns=BASE+end*STEP, mono_ns=MONO+end*WALL)
    processes = [dict(role=role, pid=i+1) for i, role in enumerate(("ue","px4","planner","mavros"))]
    def save():
        events.sort(key=lambda e: e["s"])
        (folder/"attempt.json").write_text(json.dumps(attempt), encoding="utf8")
        for name, rows in (("events", events), ("trajectory", trace), ("processes", processes)):
            (folder/(name+".jsonl")).write_text("".join(json.dumps(r)+"\n" for r in rows), encoding="utf8")
    save()
    return route, trace, events, attempt, save


class Scoring(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)

    def test_true_sim_time_and_direct_curve_recalculation(self):
        route, *_ = fixture(self.root)
        row = score(route, "E2", self.root)
        self.assertEqual(row["errors"], [])
        self.assertTrue(row["passed"])
        self.assertAlmostEqual(row["metrics"]["flight_s"], 8.5)
        self.assertAlmostEqual(row["metrics"]["sim_per_wall"], .8)
        self.assertAlmostEqual(row["metrics"]["path_m"], 4.)
        self.assertAlmostEqual(row["metrics"]["settled_s"], 1.2)
        self.assertAlmostEqual(row["metrics"]["straight_effective_mps"], .5)
        self.assertEqual(row["moving_replans"], 1)
        self.assertTrue(row["handover"][0]["exact_c2"])
        self.assertEqual(row["cruise_stops"], 0)
        self.assertEqual(row["metrics"]["switch_ms"]["p50"], 3750.)
        self.assertEqual(row["metrics"]["solver_ms"]["n"], 2)
        self.assertAlmostEqual(row["metrics"]["truth_tracking_m"]["max"], 0.)
        self.assertAlmostEqual(row["metrics"]["estimate_tracking_m"]["max"], 0.)
        json.dumps(row, allow_nan=False)

    def test_stops_have_time_and_speed_boundaries(self):
        for count, result in ((5, 0), (6, 1), (12, 1)):
            route, trace, events, _, save = fixture(self.root, mode="E0", pause=count)
            row = score(route, "E0", self.root)
            self.assertTrue(row["completed"], row["errors"])
            self.assertEqual(row["cruise_stops"], result)
            self.assertEqual(row["passed"], not result)
            if count == 6:
                cruise, = [r for r in row["stops"] if r["phase"] == "cruise"]
                self.assertEqual(cruise["duration_s"], .5)
                for r in trace[25:31]:
                    r["velocity_ned"] = [0., .10, 0.]
                save()
                row = score(route, "E0", self.root)
                self.assertEqual(row["cruise_stops"], 0)
                self.assertEqual(row["stop_sensitivity"]["0.15@0.50"], 1)

    def test_collision_and_missing_do_not_disappear(self):
        route, rows, _, _, save = fixture(self.root)
        rows[22].update(collision=True, collision_ns=rows[22]["sim_ns"], object="tree")
        save()
        row = score(route, "E2", self.root)
        self.assertFalse(row["completed"])
        self.assertIs(row["collision"], True)
        self.assertEqual(row["first_collision"]["object"], "tree")
        del rows[15:21]
        save()
        row = score(route, "E2", self.root)
        self.assertIsNone(row["cruise_stops"])
        self.assertIs(row["collision"], True)
        self.assertIn("sample_gap", row["errors"])
        (self.root/"trajectory.jsonl").unlink()
        missing = score(route, "E2", self.root)
        self.assertIsNone(missing["collision"])
        self.assertFalse(missing["completed"])

    def test_world_order_and_endpoint_settling(self):
        route, trace, _, _, save = fixture(self.root)
        route["vertices"] = [[3.,0.,10.],[1.,0.,10.],END]
        self.assertIn("missed_gate", score(route, "E2", self.root)["errors"])
        route["vertices"] = [END]
        for r in trace[-4:]:
            r["velocity_ned"] = [0.,.2,0.]
        save()
        self.assertIn("unsettled_endpoint", score(route, "E2", self.root)["errors"])
        trace[-1]["ned"] = [0.,3.49,-10.]
        save()
        self.assertIn("outside_endpoint", score(route, "E2", self.root)["errors"])

    def test_require_independent_geometry_or_known_space_receipt(self):
        for kind in ("forest", "detour", "unknown"):
            proof = self.root/"evidence.json"
            route, *_ = fixture(self.root, kind=kind)
            key = ("obstacle" if kind != "unknown" else "unknown")+"_verified"
            proof.write_text(json.dumps({key: 1}), encoding="utf8")
            self.assertFalse(score(route, "E2", self.root)["completed"])
            proof.write_text(json.dumps({key: True}), encoding="utf8")
            self.assertTrue(score(route, "E2", self.root)["completed"])

    def test_e0_cancellation_distinct_from_completion(self):
        route, trace, events, _, save = fixture(self.root, mode="E0", fault="cancel")
        row = score(route, "E0", self.root)
        self.assertEqual(row["errors"], [])
        self.assertTrue(row["fault_response"]["verified"])
        self.assertFalse(row["completed"])
        self.assertAlmostEqual(row["fault_response"]["stop_m"], .25)
        old = next(e for e in events if e["event"] == "velocity_command")
        events.append(dict(old, s=13.2, sent_s=13.1))
        save()
        row = score(route, "E0", self.root)
        self.assertFalse(row["fault_response"]["verified"])
        self.assertIn("retired_command", row["errors"])

    def test_fault_injection_needs_packet_loss_evidence(self):
        route, _, events, _, save = fixture(self.root, fault="stale_map")
        self.assertIn("no_drop_receipt", score(route, "E2", self.root)["errors"])
        events += [dict(event="rolling_drop", s=12.52, kind="stale_map"),
                   dict(event="rolling_restore", s=12.65, kind="stale_map", dropped=4)]
        save()
        row = score(route, "E2", self.root)
        self.assertTrue(row["passed"], row["errors"])

    def test_e0_and_e2_dynamic_replacement(self):
        for mode in ("E0", "E2"):
            route, _, events, _, save = fixture(self.root, mode=mode, kind="dynamic")
            row = score(route, mode, self.root)
            self.assertTrue(row["passed"], row["errors"])
            self.assertGreater(row["intervention"]["first_new_ms"], 0)
            for e in events:
                if e["event"] == "rolling_retarget":
                    e["generation"] = 1
            save()
            self.assertIn("invalid_retarget", score(route, mode, self.root)["errors"])

    def test_corrupt_or_unobserved_authority_rejects(self):
        for kind in ("order", "plan", "raw", "epoch", "command"):
            route, trajectory, events, _, save = fixture(self.root)
            if kind == "order":
                trajectory[3]["sim_ns"] = trajectory[2]["sim_ns"]
            if kind == "plan":
                events[:] = [e for e in events if e["event"] != "rolling_plan"]
            if kind == "raw":
                events[:] = [e for e in events if e["event"] != "raw_spline"]
            if kind == "epoch":
                next(e for e in events if e["event"] == "raw_spline")["planner"] = "stale"
            if kind == "command":
                next(e for e in events if e["event"] == "velocity_command")["command"] = [.8,0,0]
            save()
            self.assertFalse(score(route, "E2", self.root)["completed"], kind)

    def test_fixed_denominator_and_first_attempt(self):
        route, *_ = fixture(self.root)
        good = score(route, "E2", self.root)
        cases = [dict(route, id=str(i), kind=sorted(KINDS)[i % len(KINDS)], split="H",
                      vertices=[[4.+i,0.,10.]]) for i in range(20)]
        cases.append(dict(route, id="fault", kind="fault", fault="cancel", split="H"))
        sha = digest(cases)
        rows = [dict(copy.deepcopy(good), route_id=r["id"], run_id="run-"+r["id"],
                     manifest_sha=sha, route_sha=digest(r), kind=r["kind"], split="H") for r in cases[:-1]]
        rows.insert(0, dict(rows[0], run_id="failed-first", completed=False, passed=False))
        agg = summarize(cases, rows)
        group = agg["splits"]["H"]["E2"]
        self.assertEqual(group["completed"], 19)
        self.assertEqual(group["planned"], 20)
        self.assertEqual(group["fault_planned"], 1)
        self.assertEqual(group["completion_rate"], .95)
        self.assertTrue(group["passed"])
        self.assertEqual(len(agg["duplicates"]), 1)
        self.assertFalse(agg["splits"]["H"]["E0"]["passed"])
        missing = summarize(cases, rows[:-1])["splits"]["H"]["E2"]
        self.assertEqual(missing["completed"], 18)
        self.assertIsNone(missing["cruise_stops"])
        self.assertIsNone(missing["collisions"])
        self.assertFalse(missing["passed"])
        rows[2]["collision"] = True
        self.assertFalse(summarize(cases, rows)["splits"]["H"]["E2"]["passed"])
        rows[2]["collision"] = False
        rows[2]["manifest_sha"] = "wrong"
        self.assertFalse(summarize(cases, rows)["splits"]["H"]["E2"]["passed"])


if __name__ == "__main__":
    unittest.main()
