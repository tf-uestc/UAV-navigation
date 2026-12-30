"""Only generated jobs, measurements and receipts. No flight, command or host environment changes."""
import csv
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from tests.outdoor.test_course import design
from tools.outdoor import course as c, flight_analysis as fa, flight_bundle as b


def synthetic(root, split="D", panel=False, cases=None, mutate=None):
    cases = cases or {}
    review, batch = root/"review", root/"control"
    for folder in (review, batch, batch/"ledger"):
        folder.mkdir()
    roster = design(root/"synthetic", split)
    if panel:
        roster = [dict(roster[i % 2], id="panel-%d" % i, start_enu=[i+20,0,2]) for i in range(7)]
    modes = ["E2"] if panel else list(b.MODES)
    jobs = c.panel_jobs(roster,modes) if panel else c.schedule(roster)
    builds = dict(ego="a"*64, release="b"*64, px4="c"*64)
    pins = dict(jobs_sha=b.digest(jobs), manifest_sha=b.digest(roster), release_sha=builds["release"])
    frozen = dict(schema=c.SCHEMA, cutoff=c.CUTOFF, static={}, split=split, modes=modes, total=len(jobs), **pins)
    if panel:
        frozen["development_panel"] = True
    (batch/"freeze.json").write_bytes(b.canonical(frozen))
    (batch/"jobs.json").write_bytes(b.canonical(jobs))
    state = c.Batch(batch, frozen, {r["id"]:r for r in roster}, jobs, b.digest(frozen))
    files = {"manifest.json":b.canonical(roster), "plan.json":b.canonical(jobs)}
    rows, scores = [], []
    for n,job in enumerate(jobs,1):
        case = cases.get(n)
        route, mode = state.route, job["mode"]
        special = route["kind"] in b.SCENES
        resumed = None
        if case == "resumed":
            (batch/"pauses").mkdir(exist_ok=True)
            resumed = c.archive_stop(state,c.mark_stop(batch)["stop_sha"])
        state.record(dict(builds=builds, resumed=resumed))
        archive, measured, score = None, {}, None
        complete = case not in ("startup","interrupted","collision","no_scene","failure")
        startup = case not in ("startup","interrupted")
        missing = {"startup":["startup","score_binding"], "interrupted":["startup","flight_exit"],
                   "no_scene":["evidence.json","score_binding"], "replay_only":["score.json"],
                   "gap":["score_binding"], "score_exit":["score_exit"]}.get(case, [])
        capture = 11 if case == "interrupted" else 10 if case in ("startup","gap","no_scene") else 0
        flight = 3 if case == "interrupted" else int(not complete)
        release = builds["release"] if case not in ("interrupted","release") else None
        if case != "interrupted":
            attempt = dict(**job, start_ok=startup, complete=complete, started_ns=1, ended_ns=40_000_000_001,
                           builds=builds, split=split, manifest_sha=pins["manifest_sha"])
            config = {"manager/max_vel":.52, "manager/stop_to_stop":mode=="E0", "fsm/outdoor_rolling":mode,
                      "grid_map/resolution":.2 if case == "map" else .1, "fsm/planning_horizon":2.}
            events = [dict(event="map_config",settings=config,use_sim_time=True,mount_z=.31,depth_publisher=False),
                      dict(event="flight_begin",mono_ns=1),dict(event="flight_end",mono_ns=31_000_000_001)]
            if mode == "E0":
                events += [dict(event="local_goal", goal=[i,0,0], destination=[4,0,0]) for i in (2,4)]
            else:
                events.append(dict(event="rolling_handover", measured_restart=True))
            if case == "failure":
                events.append(dict(event="rolling_brake",reason="unknown_trajectory"))
            key = b"".join(b.canonical(event)+b"\n" for event in events)
            original = {name:b"{}\n" for name in b.REQUIRED | {"ue.log","telemetry.launch","host.json"}}
            original.update({"route.json":b.canonical(route), "manifest.json":files["manifest.json"],
                             "attempt.json":b.canonical(attempt), "events.jsonl":key})
            if special and case != "no_scene":
                original.update({"evidence.json":b"{}", "scene-verification.json":b"{}"})
            measured = {k:b.measure(v) for k,v in original.items()}
            inputs = {"attempt.json","route.json","manifest.json","settings.json","events.jsonl",
                      "trajectory.jsonl","processes.jsonl","evidence.json"}
            stops = 1 if case == "stops" else 0
            done = complete and case not in ("gap","unsettled")
            passed = done and not stops
            failed = case == "failure"
            speed = fa.fs.stats([.0,.4,.6])
            metrics = dict(speed_mps=speed, acceleration_mps2=speed, jerk_mps3=speed, wall_s=30.,
                           flight_s=20.+int(mode[1]), path_m=11., settled_s=0. if case == "unsettled" else .7,
                           final_error_m=.15, position_cruise_stops=stops, goal_switch_ms={"n":int(mode=="E0")})
            joins = [] if mode == "E0" else [dict(exact_c2=False, moving=True, **{k:.15 for k in fa.JOINS})]
            score = dict(**job, kind=route["kind"], split=split, route_sha=b.digest(route),
                         manifest_sha=pins["manifest_sha"], config_sha=measured["settings.json"]["sha256"],
                         map_sha=b.digest([config,True]), sensor_sha="e"*64 if case == "sensor" else "f"*64,
                         build_sha=b.digest(builds), run_verified=startup, started_ns=1, completed=done,
                         passed=passed, errors=[] if done else ["execution_failed"], reason="synthetic",
                         collision=case=="collision" if startup else None, cruise_stops=stops if startup else None,
                         gates=[dict(sim_ns=12)], handover=joins, moving_replans=len(joins), metrics=metrics,
                         timings=dict(solver_ms=[4.,40.] if failed else [3.], failed_solver_ms=[40.] if failed else []),
                         files={k:measured[k]["sha256"] for k in inputs & measured.keys()})
            if case == "gap":
                score.update(cruise_stops=None, collision=None, errors=["sample_gap"])
            if case == "startup":
                score.update(gates=[], metrics={}, errors=["startup_failed"])
            if case == "stops":
                score.update(stops=[dict(phase="cruise", qualifies=True, duration_s=.7)],
                             position_stops=[dict(duration_s=.6)], stop_sensitivity={"0.10@0.50":1})
            if case != "replay_only":
                measured["score.json"] = b.measure(b.canonical(score))
            members = dict(measured)
            if release:
                members["release.json"] = dict(size=18,sha256=release)
            archive = dict(archive=dict(size=20,sha256=b.digest(job)),members=members)
            prefix = "attempts/%06d/" % n
            files.update({prefix+k:v for k,v in original.items() if k in b.SHARED})
            files[prefix+"events.key.jsonl"] = key
            files[prefix+"diagnostics.json"] = b"{}"
        program = "interrupted" if case=="interrupted" else "completed" if complete else "failed"
        passed = score and score["passed"]
        verdict = dict(status="missing" if missing else "passed" if passed else "failed",
                       start_ok=startup, program=program, missing=missing, score_passed=passed)
        for stage in ("flight","scene","seal"):
            result = c.outcome("exited", int(stage == "flight" and not complete))
            if stage == "scene" and not special:
                result = c.outcome("not_required")
            if stage == "seal" and case in ("score_exit","silent_exit"):
                result = c.outcome("interrupted")
            selected = {k:v for k,v in measured.items() if stage==("scene" if k in c.SCENE else
                                                                   "seal" if k=="score.json" else "flight")}
            payload = dict(exit=result, present=archive is not None, members=selected, log=None)
            if stage == "seal":
                payload["verdict"] = verdict
            state.record(payload)
        rows.append(dict(**job, number=n, flight_code=flight, capture_code=capture, issues=[],
                         score_passed=passed, release_sha=release, raw=archive))
        scores.append(score)
    matrix = b.matrix(roster, rows, scores)
    if mutate:
        mutate(rows,scores,matrix,files)
    head = b.digest([b.SCHEMA,pins["manifest_sha"],pins["jobs_sha"]])
    for row in rows:
        head = row["link"] = b.link(head,row)
    files["matrix.json"] = b.canonical(matrix)
    files["scores.jsonl"] = b"".join(b.canonical(dict(number=i,score=s))+b"\n" for i,s in enumerate(scores,1))
    members = {k:b.measure(v) for k,v in files.items()}
    index = dict(schema=b.SCHEMA,rows=rows,review=members,missing_pairs=matrix["missing_pairs"])
    files["index.json"] = b.canonical(index)
    packed = b.write_archive(review/"review.tar.gz", files, dict(members, **{"index.json":b.measure(files["index.json"])}))
    receipt = b.build_receipt(index, packed)
    (review/"receipt.json").write_bytes(b.canonical(receipt))
    return dict(review=review,batch=batch,receipt_sha=b.digest(receipt),checkpoint=state.head,**pins)


class Analysis(unittest.TestCase):
    def test_through_actual_course_evidence_and_both_archives(self):
        from tests.outdoor.test_evidence import forest
        from tools.outdoor import evidence
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            design_root, fixture, route = forest(root)
            # This fixture predates course's non-dynamic trigger rule.
            def put(path, value):
                path.write_bytes(b.canonical(value))
                return b.digest(value)
            proof = c.exact(design_root/"witnesses.json")
            proof[route["id"]]["trigger_m"] = route["trigger_m"] = None
            route["obstacle"]["sha256"] = b.digest(proof[route["id"]])
            wsha = put(design_root/"witnesses.json",proof)
            msha = put(design_root/"manifest.json",[route])
            design_info = dict(c.exact(design_root/"design.json"),manifest_sha=msha,witnesses_sha=wsha)
            dsha = put(design_root/"design.json",design_info)
            static = design_root/"compact-verification.json"
            put(static,dict(c.exact(static),manifest_sha=msha,witnesses_sha=wsha,design_sha=dsha))
            batch, release, dest = root/"batch", root/"release.json", root/"light"
            release_sha = put(release, {"tools/outdoor/"+k+".py":"b"*64 for k in
                              ("course","flight","evidence","flight_score","flight_bundle","verify_boot")})
            frozen = c.freeze(design_root,batch,release,development_panel=True)
            state = c.inspect(batch)
            attempt = b.read_json(fixture/"attempt.json")
            builds = dict(attempt["builds"], release=release_sha)
            state.record(dict(builds=builds,resumed=None))
            run = state.folder
            run.mkdir()
            for key,source in b.inventory(fixture).items():
                (run/key).parent.mkdir(parents=True,exist_ok=True)
                (run/key).write_bytes(source.read_bytes())
            put(run/"manifest.json",[route])
            put(run/"route.json",route)
            put(run/"attempt.json",dict(attempt,run_id=state.job["run_id"],slot=0,builds=builds,
                                        build_sha=b.digest(builds),manifest_sha=msha))
            for filename in ("planner.log","px4.log","ue.log","mavros.log","telemetry.launch"):
                (run/filename).write_bytes(b"fixture\n")
            for filename in ("field.json","ports.json","host.json"):
                put(run/filename,dict(n=1))
            put(run/"resources.jsonl",dict(s=2.,cpu_pct=0.,gpu_pct=None,ram_mib=128))
            state.record(c.capture(state,"flight",c.outcome("exited",0)))
            report = evidence.evaluate(design_root,run)
            self.assertTrue(report["scene_verified"],report["errors"])
            evidence.archive(run,report,static)
            state.record(c.capture(state,"scene",c.outcome("exited",0)))
            c.save_score(batch,1)
            seal = c.capture(state,"seal",c.outcome("exited",0))
            seal["verdict"] = c.verdict(state,seal)
            self.assertEqual(seal["verdict"]["status"],"passed",seal["verdict"])
            state.record(seal)
            receipt = b.pack(batch/"manifest.json",batch/"runs",dest,plan=batch/"jobs.json",release=[release])
            with patch.object(fa.fs,"score",side_effect=AssertionError("must not re-score")):
                data = fa.analyze(dest,batch,checkpoint=c.inspect(batch).head,receipt_sha=b.digest(receipt),
                                  **{k:frozen[k] for k in c.PINS})
            flight, = data["flights"]
            self.assertTrue(flight["arrival"] and flight["scene_verified"] and flight["passed"])
            self.assertEqual(flight["same_goal_switches"],1)
            self.assertAlmostEqual(flight["metrics"]["path_m"],4.)
            self.assertEqual(flight["score_sha"],c.sha(run/"score.json"))

    def setup_batch(self, **args):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        # No timestamp substitution or modification of os.environ.
        with patch.object(c, "once", lambda p,data:p.write_bytes(data)):
            return synthetic(self.root, **args)

    def test_release_matrix_modes_and_executed_switches(self):
        args = self.setup_batch()
        with patch.object(fa.fs,"score",side_effect=AssertionError("must not re-score")):
            data = fa.analyze(**args)
        self.assertEqual([r["number"] for r in data["flights"]],list(range(1,19)))
        e0, e1, e2 = data["flights"][:3]
        self.assertEqual((e0["e0_segments"],e0["e0_clipped_segments"],e0["goal_switches"]), (2,1,1))
        self.assertEqual((e0["same_goal_switches"], e1["same_goal_switches"],e2["moving_replans"]),(0,1,1))
        self.assertIsNone(e1["e0_segments"])
        self.assertEqual((e2["wall_marker_s"], e2["attempt_wall_s"],e2["metrics"]["flight_s"]),(31.,40.,22.))
        self.assertTrue(data["all_pairs_comparable"])
        self.assertTrue(data["full_archive_and_seals"])
        self.assertNotEqual(e0["map_sha"],e1["map_sha"])
        self.assertEqual(e0["common_map_sha"],e1["common_map_sha"])
        self.assertEqual(data["matched"]["E2-E0"]["delta"]["flight_s"]["mean"],2.)
        self.assertFalse(data["preregistered"]["splits"]["D"]["E2"]["formal_eligible"])

    def test_postrun_read_only_exports(self):
        args = self.setup_batch(cases={1:"stops",2:"failure",3:"collision",4:"unsettled",5:"startup",
                                      6:"interrupted",7:"no_scene",8:"replay_only",9:"gap"})
        snapshot = {p:b.measure(p) for p in self.root.rglob("*") if p.is_file()}
        dest = self.root/"out"
        hashes = fa.export(dest=dest,**args)
        self.assertEqual({p:b.measure(p) for p in snapshot},snapshot)
        self.assertEqual(b.read_json(dest/"hashes.json"),hashes)
        self.assertTrue(all(c.sha(dest/k)==v for k,v in hashes.items()))
        data = b.read_json(dest/"analysis.json")
        rows = data["flights"]
        stop,failed,collision,unsettled,start,lost,absent,replayed,gap = rows[:9]
        self.assertEqual((stop["arrival"],stop["completed"],stop["passed"]),(True,True,False))
        self.assertEqual((stop["cruise_stops"],stop["position_cruise_stops"]),(1,1))
        self.assertEqual(stop["low_speed_intervals"][0]["duration_s"],.7)
        self.assertTrue(failed["arrival"])
        self.assertFalse(failed["completed"])
        self.assertEqual(failed["brake_reasons"],{"unknown_trajectory":1})
        self.assertTrue(collision["collision"])
        self.assertFalse(unsettled["arrival"])
        self.assertTrue(start["startup_failure"])
        self.assertIsNone(lost["startup_failure"])
        self.assertIsNone(lost["collision"])
        self.assertIsNone(lost["score_passed"])
        self.assertTrue(all(r["data_missing"] for r in rows[4:9]))
        self.assertIsNone(absent["scene_verified"])
        self.assertTrue(replayed["score_passed"])
        self.assertFalse(replayed["passed"])
        self.assertIsNone(gap["position_cruise_stops"])
        self.assertIsNone(gap["arrival"])
        self.assertEqual(data["by_mode"]["E1"]["pooled_timing"]["failed_solver_ms"]["n"],1)
        self.assertEqual(data["by_kind"]["straight"]["collision"],1)
        self.assertEqual(data["by_mode_kind"]["E0"]["straight"]["passed"],0)
        self.assertTrue(data["pairs"][0]["comparable"])
        self.assertFalse(data["pairs"][0]["both_completed"])
        self.assertNotIn("wall_s",data["pairs"][0]["delta"])
        with (dest/"flights.csv").open(encoding="utf-8-sig",newline="") as fp:
            records = list(csv.DictReader(fp))
        self.assertEqual(len(records),18)
        self.assertEqual(records[5]["collision"],"")
        self.assertEqual(records[1]["metrics_flight_s"],"21.0")
        self.assertRaises(ValueError,fa.export,dest=dest,**args)
        self.assertRaises(ValueError,fa.export,dest=args["batch"]/"nested",**args)
        self.assertRaises(ValueError,fa.export,dest=args["review"]/"nested",**args)
        self.assertEqual(hashes,fa.export(dest=self.root/"out2",**args))

    def test_only_synthetic_full_holdout(self):
        data = fa.analyze(**self.setup_batch(split="H",cases={1:"stops",2:"failure"}))
        self.assertEqual(data["planned"],72)
        self.assertEqual(len(data["pairs"]),72)
        self.assertEqual(data["matched"]["E2-E1"]["both_completed"],23)
        group = data["preregistered"]["splits"]["H"]
        self.assertTrue(group["E2"]["passed"])
        self.assertTrue(group["E1"]["meets_targets"])  # 23/24, no stop or collision
        self.assertFalse(group["E0"]["meets_targets"])
        self.assertEqual(group["E0"]["completed"],24)
        self.assertEqual(group["E0"]["cruise_stops"],1)
        self.assertEqual(data["by_mode"]["E0"]["passed"],23)
        self.assertEqual(data["by_mode_kind"]["E2"]["forest"]["planned"],4)
        self.assertTrue(data["acceptance"]["final_eligible"])
        self.assertTrue(data["by_mode"]["E2"]["actual_pass"])
        self.assertTrue(data["by_mode"]["E1"]["actual_pass"])
        self.assertFalse(data["by_mode"]["E0"]["actual_pass"])

    def test_formal_gate_never_promotes_a_replay_or_an_incomplete_publication(self):
        for case,problem in (("replay_only","score.json"), ("release","release_missing"),
                             ("score_exit","score_exit"), ("silent_exit","score_exit")):
            with self.subTest(case=case):
                args = self.setup_batch(split="H",cases={3:case})
                data = fa.analyze(**args)
                gate = data["acceptance"]
                raw = data["preregistered"]["splits"]["H"]["E2"]
                self.assertTrue(raw["passed"])
                self.assertEqual(raw["completed"],24)
                self.assertTrue(gate["by_mode"]["E2"]["original_summary"]["passed"])
                self.assertEqual(data["by_mode"]["E2"]["passed"],24 if case=="release" else 23)
                self.assertFalse(gate["final_eligible"])
                self.assertEqual(gate["blocking_jobs"][problem],[3])
                self.assertFalse(data["full_archive_and_seals"])
                self.assertFalse(data["all_pairs_comparable"])
                for mode in b.MODES:
                    self.assertFalse(gate["by_mode"][mode]["actual_pass"])
                    self.assertFalse(data["by_mode"][mode]["actual_pass"])
                    self.assertIn(problem,data["by_mode"][mode]["acceptance_reasons"])

    def test_acknowledged_pause_pending_stop_and_orphan_marker(self):
        args = self.setup_batch(split="H",cases={3:"resumed"})
        gate = fa.analyze(**args)["acceptance"]
        self.assertTrue(gate["final_eligible"])
        self.assertEqual(gate["resumed_pauses"],1)
        c.mark_stop(args["batch"])
        gate = fa.analyze(**args)["acceptance"]
        self.assertFalse(gate["final_eligible"])
        self.assertIn("stop_pending",gate["reasons"])
        (args["batch"]/"STOP").rename(args["batch"]/"pauses"/"unclaimed.stop")
        gate = fa.analyze(**args)["acceptance"]
        self.assertIn("unbound_pause",gate["reasons"])
        self.assertFalse(gate["by_mode"]["E2"]["actual_pass"])
        next((args["batch"]/"pauses").glob("003-*.stop")).write_bytes(b"changed")
        with patch.object(b,"verify",side_effect=AssertionError("opened before pause verification")):
            self.assertRaises(ValueError,fa.analyze,**args)

    def test_unbalanced_development_panel(self):
        data = fa.analyze(**self.setup_batch(panel=True))
        self.assertEqual(len(data["flights"]),7)
        self.assertEqual(set(data["by_mode"]),{"E2"})
        self.assertEqual(data["sources"]["missing_pairs"],14)
        self.assertFalse(data["preregistered"]["splits"]["D"]["E2"]["meets_targets"])
        self.assertEqual(data["matched"]["E2-E1"]["scheduled"],0)
        self.assertTrue(all(p["excluded"] == ["not_scheduled"] for p in data["pairs"]))
        self.assertIn("development_only",data["acceptance"]["reasons"])
        self.assertFalse(data["by_mode"]["E2"]["actual_pass"])

    def test_build_map_pairing_and_missing_publication(self):
        data = fa.analyze(**self.setup_batch(cases={1:"map",2:"sensor",3:"release"}))
        self.assertIn("common_map_sha",data["pairs"][0]["excluded"])
        self.assertIn("sensor_sha",data["pairs"][0]["excluded"])
        self.assertIn("release_sha",data["pairs"][1]["excluded"])
        self.assertFalse(data["all_pairs_comparable"])
        self.assertFalse(data["full_archive_and_seals"])
        self.assertEqual(data["sources"]["release_missing"],[3])

    def test_partial_or_wrong_final_head_refused_before_review(self):
        args = self.setup_batch(panel=True)
        path = args["batch"]/"ledger"/"007.seal.json"
        item = c.exact(path)
        with patch.object(b,"verify",side_effect=AssertionError("opened too early")):
            for key in ("manifest_sha","jobs_sha","release_sha","checkpoint"):
                self.assertRaises(ValueError,fa.analyze,**dict(args,**{key:"0"*64}))
            self.assertRaises(ValueError,fa.analyze,**dict(args,checkpoint=item["previous"]))
            path.rename(path.with_suffix(".invalid"))
            self.assertRaises(ValueError,fa.export,dest=self.root/"refused",**args)
        self.assertFalse((self.root/"refused").exists())

    def test_changed_receipt_or_intermediate_seal(self):
        args = self.setup_batch(panel=True)
        self.assertRaises(ValueError,fa.analyze,**dict(args,receipt_sha="0"*64))
        p = args["batch"]/"ledger"/"001.flight.json"
        item = c.exact(p)
        item["payload"]["exit"]["code"] = 34
        item.pop("receipt_sha")
        p.write_bytes(b.canonical(dict(**item,receipt_sha=b.digest(item))))
        self.assertRaises(ValueError,fa.analyze,**args)

    def test_pinned_new_review_cannot_replace_sealed_measurements(self):
        def changed(rows,scores,matrix,files):
            scores[0]["metrics"]["wall_s"] = 99999.
        def changed_member(rows,scores,matrix,files):
            rows[0]["raw"]["members"]["events.jsonl"]["sha256"] = "f"*64
        def changed_decision(rows,scores,matrix,files):
            matrix["summary"]["splits"]["D"]["E2"]["passed"] = True
        def changed_metrics(rows,scores,matrix,files):
            matrix["summary"]["splits"]["D"]["E2"]["metrics"]["path_m"]["mean"] += .5
        def changed_identity(rows,scores,matrix,files):
            scores[0]["run_id"] = scores[1]["run_id"]
        for mutation in (changed, changed_member, changed_decision, changed_identity, changed_metrics):
            with self.subTest(mutation=mutation.__name__):
                args = self.setup_batch(panel=True,mutate=mutation)
                b.verify(args["review"],review_only=True,receipt_sha=args["receipt_sha"])
                self.assertRaises(ValueError,fa.analyze,**args)


if __name__ == "__main__":
    unittest.main()
