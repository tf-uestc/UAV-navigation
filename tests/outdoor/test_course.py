"""Synthetic control files and in-process stand-ins. Never start a simulator."""
from collections import Counter, defaultdict
from contextlib import nullcontext
from itertools import permutations
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from tools.outdoor import course as c


def put(path, value):
    path.write_bytes(c.canonical(value))


def design(folder, split):
    folder.mkdir()
    roster = []
    for i in range(24 if split == "H" else 6):
        kind = c.KINDS[i % 6]
        name = "%s-synthetic-%02d" % (split, i)
        ref = dict(id=name, sha256=c.digest(name))
        roster.append(dict(id=name, kind=kind, split=split, start_enu=[i,0.,2.], yaw_enu=0.,
                           vertices=[[i+11,0.,2.]], gate_m=.5, timeout_s=205., fault=None,
                           mount_z=.31, horizon=2., obstacle=ref if kind in ("detour", "forest") else None,
                           unknown=ref if kind == "unknown" else None,
                           retarget_route=[[i+8,6.,2.]] if kind == "dynamic" else None,
                           trigger_m=3. if kind == "dynamic" else None))
    put(folder/"manifest.json", roster)
    put(folder/"witnesses.json", {"sentinel":"separate analysis only"})
    put(folder/"design.json", {"synthetic":True})
    summary = dict(manifest_sha=c.digest(roster), split=split, routes=len(roster),
                   by_kind=dict(Counter(r["kind"] for r in roster)), geometry_replayed=True,
                   raw_replayed=split == "H", design_sha=c.sha(folder/"design.json"),
                   witnesses_sha=c.sha(folder/"witnesses.json"))
    put(folder/("verified-raw.json" if split == "H" else "compact-verification.json"), summary)
    return roster


class MockRig(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.tmp = Path(tmp.name)
        self.source = self.tmp/"design"
        self.root = self.tmp/"out"
        self.release = self.tmp/"release.json"
        put(self.release, {"tools/outdoor/"+name+".py": "a"*64 for name in
                           ("course","flight","evidence","flight_score","flight_bundle","verify_boot")})
        self.builds = dict(release=c.sha(self.release), ego="b"*64, px4="c"*64)
        self.calls, self.options, self.owned = [], {}, set()
        self.epoch = c.CUTOFF-100000
        self.space = 37*c.GIB
        self.bind(c, "exclusive", lambda root: nullcontext((4, 6)))
        self.bind(c, "live_builds", lambda batch: self.builds)
        self.bind(c, "idle", lambda folder: None)
        self.bind(c.time, "time", lambda: self.epoch)
        self.bind(c.shutil, "disk_usage", lambda path: SimpleNamespace(free=self.space))
        self.bind(c.os, "fsync", lambda fd: None)
        self.bind(c, "invoke", self.invoke)

    def bind(self, target, name, value):
        change = patch.object(target, name, value)
        change.start()
        self.addCleanup(change.stop)

    def freeze(self, split="D", minimal=False):
        self.roster = design(self.source, split)
        self.frozen = c.freeze(self.source, self.root, self.release, e2_only=minimal)
        self.pins = {key:self.frozen[key] for key in c.PINS}

    def go(self, **limits):
        return c.run(self.source, self.root, self.pins, **limits)

    def invoke(self, b, source, stage, fds):
        self.assertEqual(fds, (4, 6))
        key = (b.ordinal, stage)
        self.assertNotIn(key, self.owned)
        self.owned.add(key)
        args = c.command(b, source, stage)
        self.calls.append((key, args))
        mode = self.options.get(b.ordinal)
        if mode == "interrupt_"+stage:
            raise KeyboardInterrupt
        folder = b.folder
        if stage == "flight":
            self.assertFalse(folder.exists())
            self.assertTrue(b.file("claim").exists())
            self.assertFalse(any(str(source) in arg or "witness" in arg for arg in args))
            self.assertEqual(args[args.index("--frozen-sha")+1], self.pins["manifest_sha"])
            self.assertIn("--execute", args)
            if mode == "no_folder":
                return c.outcome("exited", 1)
            folder.mkdir()
            for name in c.bundle.REQUIRED | {"host.json", "telemetry.launch", "ue-tail.log"}:
                (folder/name).write_bytes(b"{}\n")
            put(folder/"manifest.json", self.roster)
            put(folder/"route.json", b.route)
            put(folder/"attempt.json", dict(**b.job, split=b.route["split"], stage="route", slot=0,
                manifest_sha=self.pins["manifest_sha"], build_sha=c.digest(self.builds), builds=self.builds,
                complete=mode not in ("program_fail","startup"), start_ok=mode != "startup",
                started_ns=1, ended_ns=2))
            (folder/"witness").mkdir()
            (folder/"witness"/"01234567-abcd-abcd-abcd-0123456789ab.ogw").write_bytes(b"sample")
            roles = ("ue", "px4", "mavros", "planner")
            if mode == "no_planner":
                roles = roles[:-1]
            (folder/"processes.jsonl").write_bytes(b"".join(c.canonical(dict(role=r))+b"\n" for r in roles))
            if mode == "stop":
                (b.root/"STOP").touch()
            if mode == "die_after_flight":
                raise KeyboardInterrupt
            return c.outcome("exited", int(mode in ("program_fail","startup")))
        if stage == "scene":
            self.assertIn(b.route["kind"], c.bundle.SCENES)
            self.assertIn("--write", args)
            self.assertTrue(b.file("flight").exists())
            if mode == "no_proof":
                return c.outcome("exited", 1)
            summary = c.read_json(source/("verified-raw.json" if b.route["split"] == "H"
                                          else "compact-verification.json"))
            put(folder/"scene-verification.json", summary)
            proof = dict(run_id=b.job["run_id"], route_sha=c.digest(b.route),
                         files={"attempt.json":c.sha(folder/"attempt.json")},
                         static=dict(verification_sha=c.digest(summary)), scene_verified=mode != "scene_fail")
            put(folder/"evidence.json", dict(**proof, receipt_sha=c.digest(proof)))
            return c.outcome("exited", int(mode == "scene_fail"))
        self.assertEqual(stage, "seal")
        self.assertTrue(b.file("scene").exists())
        self.assertFalse((folder/"score.json").exists())
        if mode == "real_score":
            c.save_score(self.root, b.ordinal)
            return c.outcome("exited",0)
        row = dict(**b.job, route_sha=c.digest(b.route), manifest_sha=self.pins["manifest_sha"],
                   build_sha=c.digest(self.builds), run_verified=True, collision=False, cruise_stops=0,
                   completed=mode not in ("program_fail","startup","scene_fail"), errors=[],
                   passed=mode not in ("program_fail","policy_fail","scene_fail","startup"),
                   files={"attempt.json":c.sha(folder/"attempt.json")})
        if mode == "worker":
            with patch.object(c.flight_score, "score", return_value=row):
                c.save_score(self.root, b.ordinal)
        else:
            put(folder/"score.json", row)
        return c.outcome("exited", 0)


class Plans(MockRig):
    def test_holdout_multiplicity_and_latin_order(self):
        self.freeze("H")
        roster, routes, jobs = c.bundle.load_jobs(self.root/"manifest.json", self.root/"runs",
                                                 self.root/"jobs.json", None, self.pins["manifest_sha"])
        self.assertEqual(c.schedule(roster[::-1]), jobs)
        self.assertEqual(len(jobs), 72)
        self.assertEqual(len({(j["route_id"],j["mode"]) for j in jobs}), 72)
        self.assertEqual(len({j["run_id"] for j in jobs}), 72)
        orders, by_kind = Counter(), defaultdict(list)
        for i in range(0, len(jobs), 3):
            ids = {j["route_id"] for j in jobs[i:i+3]}
            self.assertEqual(len(ids), 1)
            order = tuple(j["mode"] for j in jobs[i:i+3])
            orders[order] += 1
            by_kind[routes[ids.pop()]["kind"]].append(order)
        self.assertEqual(orders, {p:4 for p in permutations(c.bundle.MODES)})
        for block in by_kind.values():
            for position in range(3):
                self.assertEqual({row[position] for row in block[:3]}, set(c.bundle.MODES))
        self.assertRaises(ValueError, c.schedule, roster, True)
        self.assertRaises(FileExistsError, c.freeze, self.source, self.root, self.release)

    def test_dev_selection_and_private_fields(self):
        self.freeze(minimal=True)
        jobs = c.inspect(self.root).jobs
        self.assertEqual([j["mode"] for j in jobs], ["E2"]*6)
        self.assertEqual(len(c.schedule(self.roster)), 18)
        for m in c.bundle.MODES:
            self.assertEqual([job["mode"] for job in c.schedule(self.roster,modes=[m])], [m]*6)
        pair = c.schedule(self.roster, modes=["E2","E0"])
        self.assertEqual(Counter(j["mode"] for j in pair[::2]), {"E0":3,"E2":3})
        self.assertRaises(ValueError, c.schedule, self.roster, modes=["E0","E0"])
        for mutation in (dict(truth=[1,2,3]), dict(trigger_m=1), dict(fault="cancel"),
                         dict(unknown={"point":[1,2,3]}), dict(mount_z=.29), dict(timeout_s=1.e9)):
            task = dict(self.roster[0], **mutation)
            self.assertRaises(ValueError, c.schedule, [task, *self.roster[1:]])
        self.assertRaises(ValueError, c.freeze, self.source, self.source/"inside", self.release)

    def test_changed_pins_and_order_refused(self):
        self.freeze()
        for key in c.PINS:
            self.assertRaises(ValueError, c.run, self.source, self.root, dict(self.pins, **{key:"0"*64}))
        for name in ("release", "manifest", "jobs"):
            path = self.root/(name+".json")
            data = path.read_bytes()
            path.write_bytes(data+b" ")
            self.assertRaises(ValueError, self.go)
            path.write_bytes(data)
        jobs = c.exact(self.root/"jobs.json")
        jobs[0], jobs[1] = jobs[1], jobs[0]
        put(self.root/"jobs.json", jobs)
        put(self.root/"freeze.json", dict(self.frozen, jobs_sha=c.digest(jobs)))
        self.assertRaises(ValueError, c.inspect, self.root)
        self.assertFalse(self.calls)

    def test_mutated_survey_never_sent_to_flight(self):
        self.freeze()
        put(self.source/"witnesses.json", {"new":"unregistered"})
        self.assertRaises(ValueError, self.go)
        self.assertFalse(self.calls)


class Dispatch(MockRig):
    def test_nine_chunks_and_read_only_status(self):
        self.freeze("H")
        head = None
        progress = []
        for step in range(9):
            row = self.go(max_jobs=8, checkpoint=head, progress=progress.append)
            head = row["head"]
            self.assertEqual(row["sealed"], 8*(step+1))
            if step != 8:
                self.assertTrue(row["results_locked"])
                self.assertFalse({"passed","failed","program"} & set(row))
        self.assertTrue(all(set(r) == {"number","head","start_ok"} for r in progress))
        self.assertEqual(row["passed"],72)
        self.assertEqual(row["reason"], "finished")
        self.assertEqual(self.go()["launched_claims"], 0)
        self.assertEqual(Counter(k[1] for k in self.owned), {"flight":72, "scene":36, "seal":72})
        before = {p:p.stat().st_mtime_ns for p in self.root.rglob("*")}
        self.assertEqual(c.summary(c.inspect(self.root, self.pins, checkpoint=head))["head"], head)
        self.assertEqual(before, {p:p.stat().st_mtime_ns for p in self.root.rglob("*")})

    def test_ordinary_failures_continue_and_missing_is_never_a_pass(self):
        self.freeze(minimal=True)
        self.options.update({1:"program_fail", 2:"policy_fail", 3:"no_proof", 4:"scene_fail",
                             5:"no_planner", 6:"no_folder"})
        row = self.go()
        self.assertEqual((row["passed"], row["failed"], row["missing"]), (0,3,3))
        self.assertEqual(row["unverified"], [3,5,6])
        self.assertEqual(row["program"], {"completed":4, "failed":1, "interrupted":1})
        self.assertEqual(len(list((self.root/"runs").iterdir())), 5)
        self.assertEqual([k for k, _ in self.calls if k[0] == 4],
                         [(4, "flight"), (4, "scene"), (4, "seal")])

    def test_interrupt_before_and_after_creation_never_reissues_job(self):
        self.freeze()
        self.options.update({1:"interrupt_flight", 2:"die_after_flight", 3:"worker"})
        self.assertRaises(KeyboardInterrupt, self.go)
        self.assertEqual(c.summary(c.inspect(self.root))["active"]["number"], 1)
        self.assertRaises(KeyboardInterrupt, self.go)
        self.assertEqual(c.summary(c.inspect(self.root))["active"]["number"], 2)
        result = self.go(max_jobs=1)
        self.assertEqual((result["sealed"], result["missing"], result["passed"]), (3,2,1))
        self.assertEqual([k[0] for k,_ in self.calls if k[1] == "flight"], [1,2,3])
        self.assertRaises(ValueError, c.save_score, self.root, 3)

    def test_interrupted_postprocessing_is_retained(self):
        self.freeze(minimal=True)
        self.options.update({1:"interrupt_seal", 3:"interrupt_scene"})
        self.assertRaises(KeyboardInterrupt, self.go)
        self.assertRaises(KeyboardInterrupt, self.go)
        result = self.go(max_jobs=1)
        self.assertEqual((result["sealed"],result["missing"]), (4,2))
        self.assertEqual(result["unverified"], [1,3])
        self.assertFalse((self.root/"runs"/"d-001-e2"/"score.json").exists())

    def test_stop_blocks_new_dispatch_not_active_audit(self):
        self.freeze(minimal=True)
        self.options[3] = "stop"
        row = self.go()
        self.assertEqual((row["reason"],row["sealed"]), ("stop",3))
        self.assertEqual(self.calls[-1][0], (3,"seal"))
        self.assertEqual(self.go()["launched_claims"], 0)
        self.assertEqual(self.go(resume_stop=row["stop_sha"])["sealed"],6)
        self.assertRaises(ValueError, self.go, resume_stop=row["stop_sha"])

    def test_pause_after_two_missing_startups_across_invocations(self):
        self.freeze()
        self.options.update({1:"startup", 2:"startup", 3:"program_fail", 4:"program_fail"})
        self.go(max_jobs=1)
        row = self.go(max_jobs=3)
        self.assertEqual((row["reason"], row["sealed"], row["startup_failures"]), ("startup",2,2))
        self.assertEqual(self.go()["launched_claims"], 0)
        self.assertRaises(ValueError, self.go, resume_stop="0"*64)
        row = self.go(max_jobs=3, resume_stop=row["stop_sha"])
        self.assertEqual((row["sealed"], row["startup_failures"]), (5,0))
        self.assertEqual(c.inspect(self.root).head, row["head"])
        self.assertEqual(len(list((self.root/"pauses").iterdir())), 1)

    def test_operator_stop_and_build_drift(self):
        self.freeze()
        with patch.object(c, "emit") as out:
            self.assertEqual(c.main(["--stop", str(self.root)]), 0)
        marker = out.call_args.args[0]["stop_sha"]
        self.assertEqual(self.go()["reason"], "stop")
        self.go(resume_stop=marker, max_jobs=1)
        self.builds["px4"] = "e"*64
        self.assertRaises(ValueError, self.go)
        self.assertEqual(c.inspect(self.root).ordinal, 2)
        self.assertFalse((self.root/"ledger"/"002.claim.json").exists())

    def test_disk_budget_and_absolute_finish_window(self):
        self.freeze()
        self.assertEqual(self.go(wall_s=1100)["reason"], "time")
        self.space = 9*c.GIB
        self.assertEqual(self.go()["reason"], "disk")
        self.space = 20*c.GIB
        self.epoch = c.CUTOFF-(205+c.STARTUP+c.CLEANUP+2*c.AUDIT+c.RESERVE)
        self.assertEqual(self.go(wall_s=10**9)["reason"], "time")
        self.epoch -= 6
        self.assertEqual(self.go(stop_requested=lambda:True)["reason"], "stop")
        self.assertFalse(self.calls)
        self.assertEqual(self.go(max_jobs=1)["sealed"], 1)

    def test_changed_prior_record_or_raw_bytes_block_restart(self):
        self.freeze()
        first = self.go(max_jobs=2)
        self.assertRaises(ValueError, self.go, checkpoint="e"*64)
        self.assertEqual(self.go(max_jobs=1, checkpoint=first["head"])["sealed"], 3)
        count = len(self.calls)
        folder = self.root/"runs"/"d-001-e0"
        proof = next((folder/"witness").glob("*.ogw"))
        for p in (proof, folder/"score.json", folder/"events.jsonl", self.root/"ledger"/"001.flight.json"):
            data = p.read_bytes()
            p.write_bytes(bytes([data[0]^1])+data[1:])
            self.assertRaises(ValueError, self.go)
            p.write_bytes(data)
        old = self.root/"ledger"/"002.claim.json"
        old.rename(old.with_suffix(".other"))
        self.assertRaises(ValueError, self.go)
        self.assertEqual(len(self.calls), count)

    def test_unknown_or_future_folder_fails_closed(self):
        self.freeze()
        (self.root/"runs"/"d-005-e0").mkdir()
        self.assertRaises(ValueError, self.go)
        self.assertFalse(self.calls)

    def test_real_scorer_records_partial_failure_after_process_exit(self):
        self.freeze(minimal=True)
        self.options[1] = "real_score"
        result = self.go(max_jobs=1)
        self.assertEqual(result["missing"],1)
        score = c.exact(self.root/"runs"/"d-001-e2"/"score.json")
        self.assertFalse(score["passed"])
        self.assertTrue(score["errors"])

    def test_rehashed_success_and_foreign_slot_cannot_be_claimed(self):
        self.freeze(minimal=True)
        self.options[1] = "policy_fail"
        self.go(max_jobs=1)
        seal = self.root/"ledger"/"001.seal.json"
        original = seal.read_bytes()
        item = c.exact(seal)
        item["payload"]["verdict"]["status"] = "passed"
        item.pop("receipt_sha")
        put(seal, dict(**item,receipt_sha=c.digest(item)))
        self.assertRaises(ValueError, self.go)
        seal.write_bytes(original)
        state = c.inspect(self.root)
        issue = c.Batch(self.root, state.frozen, state.routes, state.jobs, state.head, builds=self.builds)
        path = issue.folder/"attempt.json"
        meta = c.read_json(path)
        meta["slot"] = 1
        put(path, meta)
        self.assertRaises(ValueError, c.attempt, issue)


class Child(unittest.TestCase):
    def test_pinned_sources_and_installed_binaries(self):
        with TemporaryDirectory() as tmp:
            base = Path(tmp)
            code, batch, sitl = base/"code", base/"batch", base/"sitl"
            (code/"tools/outdoor").mkdir(parents=True)
            batch.mkdir()
            names = {}
            for name in ("course","flight","evidence","flight_score","flight_bundle","verify_boot"):
                rel = "tools/outdoor/"+name+".py"
                (code/rel).write_bytes(b"# fixture")
                names[rel] = c.sha(code/rel)
            put(batch/"release.json", names)
            item = SimpleNamespace(root=batch, frozen=dict(release_sha=c.sha(batch/"release.json")))
            px4, ego = sitl/"bin/px4", base/"lib/ego_planner/ego_planner_node"
            for binary in (px4, ego):
                binary.parent.mkdir(parents=True)
                binary.write_bytes(binary.name.encode())
            fake = Mock()
            fake.RosPack.return_value.get_path.return_value = str(base/"share/ego_planner")
            with patch.dict(c.os.environ, {"SITL_BUILD":str(sitl)}, clear=True), \
                    patch.object(c.sys,"platform","linux"), patch.object(c,"ROOT",code), \
                    patch.object(Path,"cwd",return_value=code), patch.dict(c.sys.modules, rospkg=fake):
                self.assertEqual(c.live_builds(item),
                                 dict(release=c.sha(batch/"release.json"),ego=c.sha(ego),px4=c.sha(px4)))
                (code/"tools/outdoor/flight.py").write_bytes(b"# unrelated")
                self.assertRaises(ValueError, c.live_builds, item)

    def test_timeout_targets_only_the_direct_child_and_waits_for_exit(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root/"logs").mkdir()
            batch = SimpleNamespace(route={"timeout_s":205}, root=root, ordinal=1)
            child = Mock()
            child.wait.side_effect = [subprocess.TimeoutExpired("test",805), 1]
            with patch.object(c.subprocess,"Popen",return_value=child) as launch, \
                    patch.object(c,"command",return_value=["mock"]):
                result = c.invoke(batch, None, "flight", (3,4))
            self.assertEqual(result["state"], "timeout")
            self.assertEqual(launch.call_args.kwargs["pass_fds"], (3,4))
            self.assertTrue(launch.call_args.kwargs["start_new_session"])
            child.send_signal.assert_called_once_with(c.signal.SIGINT)
            self.assertEqual(child.wait.call_count, 2)
            child.kill.assert_not_called()


if __name__ == "__main__":
    unittest.main()
