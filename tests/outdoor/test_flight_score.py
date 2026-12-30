"""Synthetic audit artifacts exercise the scoring contract without running any simulator."""
import copy
import hashlib
import json
import math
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
ROS = BASE+10**10


def canonical(value):
    return json.dumps(value, sort_keys=True, separators=(",", ":"), ensure_ascii=True, allow_nan=False).encode()


def fixture(folder, mode="E2", pause=0, fault=None, kind="straight"):
    dynamic = kind == "dynamic"
    initial = [8., 0., 10.] if dynamic else END
    route = dict(id="a", kind="fault" if fault else kind, split="D", start_enu=START, yaw_enu=math.pi/2,
                 vertices=[initial], gate_m=.5, timeout_s=30., fault=fault, trigger_m=.7)
    if dynamic:
        route.update(retarget_route=[END])
    sensor = dict(Enabled=True, SensorType=6, ExternalController=False, DataFrame="SensorLocalFrame",
                  NumberOfChannels=40, RotationsPerSecond=10, PointsPerSecond=200000, Range=70,
                  HorizontalFOVStart=0., HorizontalFOVEnd=359.999, VerticalFOVUpper=7., VerticalFOVLower=-52.,
                  Z=.08)
    settings = dict(ClockSpeed=1, Vehicles=dict(Drone_1=dict(VehicleType="PX4Multirotor", X=0, Y=0, Z=0, Yaw=0,
                    UseTcp=True, UseSerial=False, Sensors=dict(ego_lidar=sensor), Cameras={})))
    (folder/"settings.json").write_bytes(canonical(settings))
    (folder/"route.json").write_bytes(canonical(route))
    (folder/"manifest.json").write_bytes(canonical([route]))
    builds = dict(ego="a"*64, release="b"*64, px4="c"*64)
    reason = {"cancel": "cancelled", "stale_map": "stale_map_or_session",
              "stale_odom": "stale_map_or_odometry", "planner_stall": "planner_heartbeat_stale"}.get(fault, fault)
    attempt = dict(route_id="a", mode=mode, complete=not fault, stage="route", run_id="r001", split="D",
                   started_ns=BASE, ended_ns=BASE+60*10**9, generation=2 if dynamic else 1,
                   start_ok=True, reason=reason or "completed", config_sha=digest(settings),
                   build_sha=digest(builds), builds=builds,
                   manifest_sha=digest([route]))
    events, trace = [], []
    def event(name, i, offset=0., **fields):
        events.append(dict(event=name, s=10.+i*.125+offset, **fields))
    event("registered", -5, translation=[0., 0., 9.], transform=[[1,0,0],[0,1,0],[0,0,1]])
    event("map_reset", -4, local_origin=[0.,0.,-.45])
    event("spawn_check", -3, start_error_m=0., yaw_error_deg=0.)
    mapping = {"fsm/managed_control": True, "fsm/require_known_space": True, "fsm/outdoor_rolling": mode,
               "grid_map/airsim_lidar": True, "grid_map/outdoor_lidar": True, "grid_map/lidar_model": 2,
               "grid_map/resolution": .1, "grid_map/max_ray_length": 7.5, "grid_map/obstacles_inflation": .35,
               "grid_map/local_update_range_x": 8., "grid_map/local_update_range_z": 4.,
               "grid_map/local_update_range_y": 8., "grid_map/enable_independent_cloud": False,
               "grid_map/virtual_ceil_height": 3.8, "manager/max_vel": .52, "manager/max_acc": .52,
               "manager/stop_to_stop": mode == "E0", "fsm/planning_horizon": 2.8}
    event("map_config", -2, settings=mapping, depth_publisher=False,
          session=dict(ready=True, gateway_session_id="gw", planner_session_id="epoch"),
          laser_receipts=dict(fused=18, published=21, current_map_fused=18, points_fused=18000))
    event("flight_begin", 0, sim_ns=BASE, mono_ns=MONO, ros_ns=ROS, vertices=copy.deepcopy(route["vertices"]))
    speed = [0.]*5+[.5]*20
    if fault:
        speed += [0.]*10
    else:
        speed += [0.]*pause + [.5]*60
    end = len(speed)
    speed += [0.]*13
    x = 0.
    for i, v in enumerate(speed):
        ros = ROS+i*WALL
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
            aim = END if n else initial
            target = ([2.4,0.,10.] if not n else END) if mode == "E0" else aim
            event("rolling_request", index, -.09, **key, target=target, local_goal=[target[0],0.,1.45])
            if mode == "E0":
                event("local_goal", index, -.1, start=START if not n else [2.4,0.,10.],
                      goal=target, generation=gen, destination=aim)
            event("plan", index, -.01, goal=g, ms=80., ok=True)
        if mode != "E0":
            event("rolling_plan", index, -.02, **key, trajectory=tid, ok=True, ms=3.)
        t0 = trace[index]["ros_ns"]
        p = (index-5)*.05
        xyz = [[p+k*.4*9/3., 0., 1.45] for k in range(4)]
        event("raw_spline", index, -.015, **key, trajectory=tid, start_ns=t0,
              degree=3, xyz=xyz, knots=[0.]*4+[9.]*4, emergency=False)
        event("spline" if mode == "E0" else "rolling_accept", index, -.005, **key, trajectory=tid,
              stamp=t0/1.e9)
        until = 20 if fault else 32 if dynamic and not n else second if not n else end
        for i in range(index, until):
            if mode != "E0":
                event("rolling_reference", i, **key, trajectory=tid, command=[.4,0.,0.],
                      ros_ns=trace[i]["ros_ns"])
            event("velocity_command", i, .02, mode=mode, generation=gen, goal=g, trajectory=tid,
                  holding=False, command=[.4, 0., 0.], position=[trace[i]["ned"][1],0.,10.],
                  sent_s=10.+i*.125, rpc_s=.019, ros_ns=trace[i]["ros_ns"])
        if mode != "E0" and (n or dynamic or fault):
            event("rolling_cancel", 21 if fault else until, .0005 if fault or not n else -.02, **key)
    tracking = {e["sent_s"] for e in events if e["event"] == "velocity_command"}
    for i in range(end):
        if 10.+i*.125 not in tracking:
            event("velocity_command", i, .02, mode=mode, generation=1, goal=None, trajectory=None,
                  holding=True, command=[0.,0.,0.], position=[trace[i]["ned"][1],0.,10.],
                  sent_s=10.+i*.125, rpc_s=.019, ros_ns=trace[i]["ros_ns"])
    if fault:
        event("rolling_inject", 20, kind=fault, mode=mode, distance_m=.75, trajectory=1, goal=1, generation=1)
        event("rolling_brake", 21, .001, goal=1, generation=1, mode=mode, reason=reason)
        event("rolling_stopped", 31, goal=1, generation=1, mode=mode, reason=reason, velocity=[0.,0.,0.])
    else:
        event("rolling_complete", end, -.01, generation=2 if dynamic else 1, mode=mode, goal=g)
    if dynamic:
        event("rolling_inject", 32, kind="retarget", distance_m=1.35, mode=mode, trajectory=1, goal=1, generation=1)
        event("rolling_retarget", 32, .001, retired_goal=1, generation=2, route=[END])
    event("flight_end", end, sim_ns=BASE+end*STEP, mono_ns=MONO+end*WALL, ros_ns=ROS+end*WALL, completed=not fault)
    event("post_hold", end+12, sim_ns=BASE+(end+12)*STEP, mono_ns=MONO+(end+12)*WALL, ros_ns=ROS+(end+12)*WALL)
    event("lidar_summary", end+13, maps=1, fused=95, published=100)
    exe = dict(ue="CabinLake-Linux-Shipping", px4="px4", mavros="roslaunch", planner="roslaunch")
    processes = [dict(role=role, pid=i+1, ticks=str(i+100), executable=exe[role]) for i, role in enumerate(exe)]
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
                self.assertIsNone(row["cruise_stops"])
                self.assertEqual(row["velocity_only_cruise_stops"], 0)
                self.assertIn("contradictory_stop", row["errors"])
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
            self.assertFalse(score(route, "E2", self.root)["completed"])

    def test_clock_proof_cannot_be_disabled_by_dropping_launch_file(self):
        for tag in ("boot_sample","timesync_arm","missing_launch","bad_profile"):
            route,*_=fixture(self.root)
            if tag in ("boot_sample","timesync_arm"):
                with (self.root/"events.jsonl").open("a",encoding="utf8") as f:
                    print(json.dumps({"event":tag,"s":204.5}),file=f)
            else:
                attempt=self.root/"attempt.json"
                data=json.loads(attempt.read_bytes())
                data["native_clock"]="passthrough_epoch_uint32_ms" if tag=="missing_launch" else "bad"
                attempt.write_text(json.dumps(data),encoding="utf8")
            r=score(route,"E2",self.root)
            self.assertFalse(r["completed"])
            self.assertIn("unverified_clock" if tag!="bad_profile" else "invalid_clock_profile",r["errors"])

    def test_untagged_row_is_recorded_as_corruption(self):
        route,*_=fixture(self.root)
        with (self.root/"events.jsonl").open("a",encoding="utf8") as f:
            print('{"s":198.0}',file=f)
        r=score(route,"E2",self.root)
        self.assertFalse(r["completed"])
        self.assertIn("malformed_events.jsonl",r["errors"])

    def test_e0_cancellation_distinct_from_completion(self):
        route, trace, events, _, save = fixture(self.root, mode="E0", fault="cancel")
        row = score(route, "E0", self.root)
        self.assertEqual(row["errors"], [])
        self.assertTrue(row["fault_response"]["verified"])
        self.assertFalse(row["completed"])
        self.assertAlmostEqual(row["fault_response"]["stop_m"], .25)
        old = next(e for e in events if e["event"] == "velocity_command" and not e["holding"])
        events.append(dict(old, s=13.2, sent_s=13.1))
        save()
        row = score(route, "E0", self.root)
        self.assertFalse(row["fault_response"]["verified"])
        self.assertIn("retired_command", row["errors"])

    def test_fault_injection_needs_packet_loss_evidence(self):
        route, _, events, _, save = fixture(self.root, fault="stale_map")
        self.assertIn("no_drop_receipt", score(route, "E2", self.root)["errors"])
        events += [dict(event="rolling_drop", s=12.52, goal=1, kind="stale_map"),
                   dict(event="rolling_restore", s=12.65, goal=1, kind="stale_map", dropped=4)]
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
        for kind in ("order", "plan", "raw", "epoch", "command", "old_accept", "old_plan",
                     "old_reference", "stale_request", "map_changed", "wrong_target", "map_frame", "sparse"):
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
            if kind.startswith("old_"):
                name = "rolling_"+kind[4:]
                next(e for e in events if e["event"] == name)["planner"] = "other"
            if kind == "stale_request":
                for e in events:
                    if "planner" in e:
                        e["planner"] = "old"
            if kind == "map_changed":
                next(e for e in events if e["event"] == "map_config")["settings"]["grid_map/lidar_model"] = 1
            if kind == "wrong_target":
                for e in events:
                    if e["event"] == "rolling_request":
                        e["target"], e["local_goal"] = [3., 1., 10.], [3., 1., 1.45]
            if kind == "map_frame":
                next(e for e in events if e["event"] == "map_reset")["local_origin"] = [4.,0.,1.]
            if kind == "sparse":
                events[:] = [e for e in events if e["event"] != "velocity_command" or
                             e["s"] < 11. or 14.3 < e["s"] < 14.6]
            save()
            result = score(route, "E2", self.root)
            self.assertFalse(result["completed"], kind)
            if kind == "sparse":
                self.assertIn("command_gap", result["errors"])

    def test_file_bindings_and_launch_receipts(self):
        for case in ("manifest", "route", "settings", "config_sha", "build_sha", "wrong_profile",
                     "builds", "flight_begin", "flight_end", "post_hold", "processes", "stale_config"):
            route, _, events, attempt, save = fixture(self.root)
            if case in ("manifest", "route", "settings"):
                (self.root/(case+".json")).write_text("[]" if case == "manifest" else "{}", encoding="utf8")
            elif case in ("config_sha", "build_sha"):
                attempt[case] = "invalid"
            elif case == "builds":
                attempt["builds"]["ego"] = "f"*64
            elif case == "wrong_profile":
                f = self.root/"settings.json"
                cfg = json.loads(f.read_bytes())
                cfg["Vehicles"]["Drone_1"]["VehicleType"] = "SimpleFlight"
                f.write_bytes(canonical(cfg))
                attempt["config_sha"] = hashlib.sha256(f.read_bytes()).hexdigest()
            elif case == "stale_config":
                next(e for e in events if e["event"] == "map_config")["session"]["ready"] = False
            elif case == "flight_begin":
                next(e for e in events if e["event"] == case)["vertices"] = [[999,999,999]]
            elif case == "flight_end":
                next(e for e in events if e["event"] == case)["completed"] = False
            elif case == "post_hold":
                events[:] = [e for e in events if e["event"] != "post_hold"]
            save()
            if case == "processes":
                f = self.root/"processes.jsonl"
                f.write_bytes(f.read_bytes().replace(b'"px4"', b'"other"'))
            result = score(route, "E2", self.root)
            self.assertFalse(result["passed"], case)
            self.assertFalse(result["run_verified"], case)

    def test_velocity_cannot_hide_position_stop(self):
        route, trace, _, _, save = fixture(self.root)
        for sample in trace[20:32]:
            sample["ned"] = trace[19]["ned"]
        save()
        result = score(route, "E2", self.root)
        self.assertFalse(result["passed"])
        self.assertIn("position_velocity_conflict", result["errors"])
        self.assertIn("contradictory_stop", result["errors"])
        self.assertEqual(result["metrics"]["position_cruise_stops"], 1)
        self.assertIsNone(result["cruise_stops"])

    def test_sim_clock_does_not_compare_ros_stamps_to_wall_seconds(self):
        route, trace, events, _, save = fixture(self.root)
        for r in trace:
            r.update(wall_ns=r["ros_ns"], ros_ns=r["sim_ns"], odom_ns=r["sim_ns"]-10_000_000,
                     sim_begin_ns=r["sim_ns"]-1_000_000, sim_end_ns=r["sim_ns"]+1_000_000,
                     repeated=False, slow_read=False)
        trace[2].update(ros_ns=trace[1]["ros_ns"], odom_ns=trace[1]["odom_ns"])
        for e in events:
            if e["event"] == "map_config":
                e.update(use_sim_time=True, mount_z=-.08)
            if e["event"] in ("flight_begin", "flight_end", "post_hold"):
                e.update(wall_ns=e["ros_ns"], ros_ns=e["sim_ns"])
            elif "ros_ns" in e:
                e["ros_ns"] = BASE+(e["ros_ns"]-ROS)*4//5
            if e["event"] == "raw_spline":
                e["start_ns"] = BASE+(e["start_ns"]-ROS)*4//5
                e["knots"] = [k*.8 for k in e["knots"]]
        save()
        row = score(route, "E2", self.root)
        self.assertTrue(row["passed"], row["errors"])
        self.assertEqual(row["repeated_ros_ns"], 1)
        self.assertAlmostEqual(row["metrics"]["sim_per_wall"], .8)
        trace[4]["sim_end_ns"] += 4000
        save()
        self.assertFalse(score(route, "E2", self.root)["passed"])
        trace[4]["sim_end_ns"] -= 4000
        next(e for e in events if e["event"] == "map_config")["mount_z"] = .08
        save()
        self.assertIn("map_clock_or_mount", score(route, "E2", self.root)["errors"])

    def test_repeated_tick_is_counted_once_and_preserves_contacts_and_solver_timings(self):
        route, trace, _, _, save = fixture(self.root)
        earlier = dict(trace[9], mono_ns=trace[9]["mono_ns"]-5_000_000, ros_ns=trace[9]["ros_ns"]-5_000_000,
                       read_end_ns=trace[9]["mono_ns"]-2_000_000, odom_ns=trace[9]["odom_ns"]-5_000_000)
        trace.insert(9, earlier)
        save()
        result = score(route, "E2", self.root)
        self.assertTrue(result["passed"], result["errors"])
        self.assertEqual((result["repeated_sim_ns"], result["raw_samples"]-result["samples"]), (1, 1))
        earlier["collision"] = True
        save()
        self.assertTrue(score(route, "E2", self.root)["collision"])
        earlier["ned"] = [99., 0., 0.]
        save()
        result = score(route, "E2", self.root)
        self.assertIn("inconsistent_repeat", result["errors"])
        earlier["sim_ns"] += 1
        save()
        result = score(route, "E2", self.root)
        self.assertEqual(result["reversed_sim_ns"], 1)
        self.assertEqual(result["solves"], 2)
        self.assertEqual(len(result["timings"]["plan_ms"]), 1)

    def test_fault_receipts_require_applicable_reason_owner_and_measured_hold(self):
        for case in ("wrong_reason", "wrong_goal", "no_hold", "late_drop", "fake_recovery"):
            route, _, events, _, save = fixture(self.root, fault="stale_map")
            events += [dict(event="rolling_drop", s=12.52, goal=1, kind="stale_map"),
                       dict(event="rolling_restore", s=12.65, goal=1, kind="stale_map", dropped=4)]
            if case == "wrong_reason":
                for event in events:
                    if event["event"] in ("rolling_brake", "rolling_stopped"):
                        event["reason"] = "other_error"
            if case == "wrong_goal":
                events[-1]["goal"] = 2
            if case == "no_hold":
                events[:] = [e for e in events if e["event"] != "velocity_command" or e["s"] < 12.63]
            if case == "late_drop":
                events[-2]["s"] = 12.64
            if case == "fake_recovery":
                events.append(dict(event="rolling_recovery", s=14., goal=1, reason="stale_map_or_session"))
            save()
            row = score(route, "E2", self.root)
            self.assertFalse(row["fault_response"]["verified"], case)
            self.assertFalse(row["passed"], case)

    def test_fixed_denominator_and_first_attempt(self):
        route, *_ = fixture(self.root)
        good = score(route, "E2", self.root)
        cases = [dict(route, id=str(i), kind=sorted(KINDS)[i % len(KINDS)], split="H",
                      vertices=[[4.+i,0.,10.]]) for i in range(20)]
        cases.append(dict(route, id="fault", kind="fault", fault="cancel", split="H"))
        sha = digest(cases)
        rows = [dict(copy.deepcopy(good), route_id=r["id"], run_id="run-"+r["id"],
                     manifest_sha=sha, route_sha=digest(r), kind=r["kind"], split="H") for r in cases[:-1]]
        rows.insert(0, dict(rows[0], run_id="failed-first", started_ns=BASE-1, completed=False, passed=False))
        agg = summarize(cases, rows)
        group = agg["splits"]["H"]["E2"]
        self.assertEqual(group["completed"], 19)
        self.assertEqual(group["planned"], 20)
        self.assertEqual(group["fault_planned"], 1)
        self.assertEqual(group["completion_rate"], .95)
        self.assertTrue(group["routes_passed"])
        self.assertFalse(group["passed"])
        self.assertFalse(group["faults_passed"])
        self.assertEqual(group["fault_unverified"], ["fault"])
        self.assertEqual(len(agg["duplicates"]), 1)
        self.assertEqual(summarize(cases, list(reversed(rows)))["splits"]["H"]["E2"], group)
        self.assertFalse(summarize(cases, [dict(rows[0], started_ns=BASE)]+rows[1:])["splits"]["H"]["E2"]["routes_passed"])
        self.assertFalse(agg["splits"]["H"]["E0"]["passed"])
        missing = summarize(cases, rows[:-1])["splits"]["H"]["E2"]
        self.assertEqual(missing["completed"], 18)
        self.assertIsNone(missing["cruise_stops"])
        self.assertIsNone(missing["collisions"])
        self.assertFalse(missing["passed"])
        rows[2]["collision"] = True
        self.assertFalse(summarize(cases, rows)["splits"]["H"]["E2"]["routes_passed"])
        rows[2]["collision"] = False
        rows[2]["manifest_sha"] = "wrong"
        self.assertFalse(summarize(cases, rows)["splits"]["H"]["E2"]["routes_passed"])

    def test_geometry_cannot_be_repeated_with_new_metadata(self):
        route, *_ = fixture(self.root)
        cases = [dict(route, id=str(i), kind="straight", split="H", trigger_m=i, obstacle=i, unknown=i)
                 for i in range(20)]
        self.assertEqual(summarize(cases, [])["splits"]["H"]["E2"]["distinct_routes"], 1)
        with self.assertRaises(ValueError):
            summarize([], [])


if __name__ == "__main__":
    unittest.main()
