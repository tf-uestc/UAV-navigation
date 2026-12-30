"""Offline batch storage tests. No simulator or measurement holdout data."""
from pathlib import Path
import json
import tarfile
from tempfile import TemporaryDirectory
from unittest.mock import patch
import unittest

from tools.outdoor import evidence, flight_bundle as b
if __package__:
    from .test_evidence import forest
else:
    from test_evidence import forest


def dump(path, data):
    path.write_bytes(b.canonical(data))


def inside(path, name):
    with tarfile.open(path) as tar:
        return tar.extractfile(name).read()


class Storage(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.pool = self.root/"pool"
        self.pool.mkdir()
        design,path,route = forest(self.pool)
        self.run = path
        self.manifest = design/"manifest.json"
        self.release = self.root/"release.json"
        # No source tree exists at these paths. The archive stores only the manifest.
        self.release.write_bytes(json.dumps({"tools/outdoor/flight.py":"a"*64, "run.py":"b"*64},
                                            indent=2).encode())
        meta = b.read_json(path/"attempt.json")
        meta["run_id"] = path.name
        meta["builds"]["release"] = b.measure(self.release)["sha256"]
        meta["build_sha"] = b.digest(meta["builds"])
        dump(path/"attempt.json", meta)
        self.job = dict(run_id=path.name, route_id=route["id"], mode=meta["mode"])
        self.plan = self.root/"jobs.json"
        dump(self.plan, [self.job])
        for key in ("planner", "mavros", "px4", "ue-tail"):
            (path/(key+".log")).write_bytes(b"Warning: test udp://127.0.0.1:14540@127.0.0.1:14560\n")
        for name in ("field.json", "ports.json", "host.json"):
            dump(path/name, dict(n=1))
        dump(path/"resources.jsonl", dict(s=2., cpu_pct=0., gpu_pct=None, ram_mib=128))
        verdict = evidence.evaluate(design, path)
        self.assertTrue(verdict["scene_verified"], verdict["errors"])
        evidence.archive(path, verdict, design/"compact-verification.json")
        self.dest = self.root/"review"
        self.light = self.dest/"review.tar.gz"
        self.raw = self.dest/"raw/000001.tar.gz"

    def pack(self):
        return b.pack(self.manifest, self.pool, self.dest, plan=self.plan)

    def test_full_replay_immutable_streams_and_reuse(self):
        # Extra files outside the allowlist and unrelated sibling folders are untouched.
        (self.run/"other.py").write_bytes(b"not a flight artifact")
        log = self.run/"sitl/log/2026-12-30"
        log.mkdir(parents=True)
        (log/"15_07_12.ulg").write_bytes(b"ULog\x01\x12\x35")
        original = (self.run/"trajectory.jsonl").read_bytes()
        receipt = self.pack()
        self.assertEqual(receipt["capture_codes"], {"0":1})
        self.assertFalse(receipt["fully_captured"])  # E0 and E1 remain missing.
        self.assertEqual(receipt["missing_pairs"], 2)
        _, index = b.verify(self.dest, receipt_sha=b.digest(receipt))
        members = index["rows"][0]["raw"]["members"]
        self.assertEqual(len([n for n in members if n.endswith(".ogw")]), 1)
        self.assertIn("sitl/log/2026-12-30/15_07_12.ulg", members)
        self.assertNotIn("other.py", members)
        prefix = "attempts/000001/"
        self.assertEqual(inside(self.light, prefix+"trajectory.jsonl"), original)
        self.assertEqual(inside(self.raw, "events.jsonl"), (self.run/"events.jsonl").read_bytes())
        kept = inside(self.light, prefix+"events.key.jsonl").splitlines(True)
        self.assertEqual(kept, [line for line in (self.run/"events.jsonl").read_bytes().splitlines(True)
                                if json.loads(line)["event"] not in {"lidar_sent", "rolling_reference"}])
        self.assertEqual(b.pack(self.manifest, self.pool, self.dest, only=["flight"]), receipt)
        (self.run/"planner.log").write_bytes(b"changed source")
        with self.assertRaises(ValueError):
            self.pack()
        self.assertEqual((self.run/"trajectory.jsonl").read_bytes(), original)
        b.verify(self.dest)

    def test_missing_partial_unbound_and_aborted_are_not_successes(self):
        meta = b.read_json(self.run/"attempt.json")
        meta.update(complete=False, reason="timeout", error="TimeoutError")
        dump(self.run/"attempt.json", meta)
        (self.run/"trajectory.jsonl").write_bytes(b"{truncated")
        (self.pool/"other").mkdir()
        dump(self.pool/"other/attempt.json", dict(meta, run_id="other", route_id="wrong"))
        dump(self.plan, [self.job, dict(self.job, run_id="absent"), dict(self.job, run_id="other")])
        r = self.pack()
        self.assertEqual(r["capture_codes"], {"10":1,"11":1,"12":1})
        self.assertEqual(r["flight_codes"], {"1":1,"3":2})
        self.assertFalse(r["fully_captured"])
        self.assertEqual((r["archives"], r["attempts"]), (1,3))
        self.assertEqual(inside(self.raw, "trajectory.jsonl"), b"{truncated")
        self.assertIn(b"Warning: test", inside(self.light, "attempts/000001/diagnostics.json"))
        self.assertEqual(len(inside(self.light, "scores.jsonl").splitlines()), 3)

    def test_review_only_and_corrupt_archives(self):
        receipt = self.pack()
        control = self.dest/"receipt.json"
        dump(control, dict(receipt, fully_captured=True))
        with self.assertRaises(ValueError):
            b.verify(self.dest, review_only=True)
        dump(control, receipt)
        data = self.raw.read_bytes()
        self.raw.write_bytes(data[:-3])
        b.verify(self.dest, review_only=True)
        with self.assertRaises(ValueError):
            self.pack()
        self.raw.write_bytes(data)
        with self.assertRaises(ValueError):
            b.verify(self.dest, receipt_sha="0"*64)
        self.light.write_bytes(self.light.read_bytes()+b"tail")
        with self.assertRaises(ValueError):
            b.verify(self.dest, review_only=True, receipt_sha=b.digest(receipt))

    def test_early_failure_keeps_partial_bytes_and_never_promotes_retry(self):
        failed = self.pool/"early"
        failed.mkdir()
        (failed/"manifest.json").write_bytes(self.manifest.read_bytes())
        (failed/"route.json").write_bytes((self.run/"route.json").read_bytes())
        (failed/"attempt.json").write_bytes(b'{"stage":"route"')
        dump(self.plan, [dict(self.job, run_id="early"), self.job])
        r = self.pack()
        self.assertEqual(r["archives"], 2)
        self.assertEqual(r["flight_codes"], {"3":1,"0":1})
        matrix = json.loads(inside(self.light, "matrix.json"))
        self.assertEqual(matrix["summary"]["splits"]["D"]["E2"]["completed"], 0)
        self.assertFalse(matrix["fully_captured"])
        self.assertEqual(inside(self.raw, "attempt.json"), b'{"stage":"route"')

    def test_reject_links_and_non_regular_tar_members(self):
        import io
        from types import SimpleNamespace
        original = Path.lstat
        def linked(path):
            st = original(path)
            if path == self.run/"px4.log":
                return SimpleNamespace(st_mode=st.st_mode, st_nlink=2)
            return st
        with patch.object(Path, "lstat", linked):
            self.assertEqual(self.pack()["capture_codes"], {"13":1})
        bad = self.root/"invalid.tar.gz"
        with tarfile.open(bad, "w:gz") as t:
            info = tarfile.TarInfo("events.jsonl")
            info.mode = 0o600
            info.size = 1
            for _ in range(2):
                t.addfile(info, io.BytesIO(b"x"))
        with self.assertRaisesRegex(ValueError, "unexpected tar member"):
            b.replay_archive(bad, b.measure(bad))
        link = self.root/"link.tar.gz"
        with tarfile.open(link, "w:gz") as t:
            info.type = tarfile.SYMTYPE
            info.size = 0
            info.linkname = "../dummy"
            t.addfile(info)
        with self.assertRaisesRegex(ValueError, "unexpected tar member"):
            b.replay_archive(link, b.measure(link))

    def test_offline_readback_detects_member_change_despite_new_archive_hash(self):
        self.pack()
        members = {"events.jsonl":b"new data"}
        archive = self.root/"other.tar.gz"
        spec = b.write_archive(archive, members, {"events.jsonl":b.measure(members["events.jsonl"])})
        actual = b.replay_archive
        def altered(path, expected, review=False):
            if not review:
                return actual(archive, spec)
            return actual(path, expected, review)
        with patch.object(b, "replay_archive", altered):
            with self.assertRaisesRegex(ValueError, "raw members changed"):
                b.verify(self.dest)

    def test_scorer_exception_is_distinct_and_raw_data_survives(self):
        with patch("tools.outdoor.flight_score.score", side_effect=RuntimeError("test")):
            receipt = self.pack()
        self.assertEqual(receipt["capture_codes"], {"14":1})
        self.assertEqual(receipt["flight_codes"], {"0":1})
        self.assertIsNone(json.loads(inside(self.light, "scores.jsonl"))["score"])
        self.assertEqual(inside(self.raw, "trajectory.jsonl"), (self.run/"trajectory.jsonl").read_bytes())

    def test_path_and_content_policy(self):
        dump(self.plan, [dict(self.job, run_id="../flight")])
        with self.assertRaises(ValueError):
            self.pack()
        dump(self.plan, [self.job, self.job])
        with self.assertRaises(ValueError):
            self.pack()
        dump(self.plan, [self.job])
        with self.assertRaises(ValueError):
            b.pack(self.manifest, self.pool, self.run/"dest", plan=self.plan)
        data = b" "* (b.CHUNK-4) + b"password=synthetic-test"
        (self.run/"mavros.log").write_bytes(data)
        receipt = self.pack()
        self.assertEqual(receipt["capture_codes"], {"13":1})
        self.assertEqual(receipt["archives"], 0)
        self.assertFalse(self.raw.exists())
        self.assertNotIn(b"synthetic-test", inside(self.light,"index.json"))

    def test_boot_sample_first_last_hundreds_and_conflicting_pair(self):
        rows = [dict(event="boot_sample", header_ns=i, sysid=1, payload=str(i)) for i in range(232)]
        rows[151]["header_ns"] = 25
        rows.extend([dict(event="boot_reject"), dict(event="timesync_final", valid=232),
                     dict(event="rolling_inject"), dict(event="rolling_retarget")])
        issues = set()
        out = self.root/"events.key.jsonl"
        result = b.key_events(b"".join(b.canonical(r)+b"\n" for r in rows), out, issues)
        self.assertEqual(issues, {"boot_conflict"})
        self.assertEqual(result["boot_conflicts"], 1)
        self.assertEqual([json.loads(s) for s in out.read_bytes().splitlines()],
                         [rows[i] for i in (0,25,99,151,199,231)]+rows[232:])

    def test_launch_in_both_archives_and_unchanged_on_reuse(self):
        cfg = self.run/"telemetry.launch"
        xml = b'<launch><param name="/use_sim_time" value="true"/></launch>'
        cfg.write_bytes(xml)
        (self.run/"other.launch").write_bytes(b"unrelated")
        self.pack()
        self.assertEqual(inside(self.raw, "telemetry.launch"), xml)
        self.assertEqual(inside(self.light, "attempts/000001/telemetry.launch"), xml)
        with tarfile.open(self.raw) as t:
            self.assertNotIn("other.launch", t.getnames())
        cfg.write_bytes(b"<launch/>")
        with self.assertRaises(ValueError):
            self.pack()
        self.assertEqual(inside(self.raw, "telemetry.launch"), xml)

    def test_missing_launch_is_incomplete_with_boot_or_formal_clock(self):
        with (self.run/"events.jsonl").open("ab") as stream:
            stream.write(b'{"event":"boot_sample","sysid":1,"header_ns":1,"payload":"a","s":100}\n')
        self.assertEqual(self.pack()["capture_codes"], {"10":1})
        diag = json.loads(inside(self.light, "attempts/000001/diagnostics.json"))
        self.assertIn("missing_or_empty:telemetry.launch", diag["issues"])
        self.assertFalse(diag["native_clock"]["verified"])
        self.assertEqual(diag["native_clock"]["files"]["events.jsonl"],
                         b.measure(self.run/"events.jsonl")["sha256"])
        for split,meta in [("H",{}), ("D",{"native_clock":"passthrough_epoch_uint32_ms"})]:
            issues = set()
            clock = b.clock_audit(self.run, dict(split=split), meta, {}, {}, {}, issues)
            self.assertTrue(clock["required"])
            self.assertIn("missing_or_empty:telemetry.launch", issues)

    def test_clock_receipt_requires_raw_files_and_full_wire_hash(self):
        (self.run/"telemetry.launch").write_bytes(b"<launch/>")
        files = {name:b.measure(self.run/name) for name in b.CLOCK_FILES}
        attempt = dict(run_id=self.run.name)
        events = dict(count=dict(timesync_start=1, boot_sample=125, timesync_final=1), wire_sha="f"*64)
        ok = dict(files={k:v["sha256"] for k,v in files.items()}, accepted=125, wire_sha="f"*64,
                  run=self.run.name, stage="route", closure_verified=True, release_min_ms=15)
        for change in ({}, {"wire_sha":"a"*64}, {"accepted":1}, {"release_min_ms":0},
                       {"files":{**ok["files"], "telemetry.launch":"e"*64}}):
            issues = set()
            check = b.clock_audit(self.run, dict(split="D"), attempt, events, files,
                                  dict(native_clock=dict(ok, **change)), issues)
            self.assertEqual(check["verified"], not change)
            self.assertEqual("unverified_clock" in issues, bool(change))

    def test_release_must_be_bound_to_actual_build_and_preserve_bytes(self):
        result = b.pack(self.manifest, self.pool, self.dest, plan=self.plan, release=[self.release])
        self.assertEqual(result["release_missing"], [])
        self.assertEqual(inside(self.raw,"release.json"), self.release.read_bytes())
        with tarfile.open(self.raw) as tar:
            self.assertFalse(any(n.endswith(".py") for n in tar.getnames()))
        self.release.write_bytes(self.release.read_bytes()+b"\n")
        other = self.root/"repacked"
        missing = b.pack(self.manifest, self.pool, other, plan=self.plan, release=[self.release])
        self.assertEqual(missing["release_missing"], [1])
        self.assertFalse(missing["archive_complete"])
        self.assertEqual(inside(self.light, "scores.jsonl"), inside(other/"review.tar.gz","scores.jsonl"))
        with tarfile.open(other/"raw/000001.tar.gz") as tar:
            self.assertNotIn("release.json", tar.getnames())
        with self.assertRaises(ValueError):
            b.pack(self.manifest, self.pool, self.dest, plan=self.plan, release=[self.release])

    def test_disallow_non_manifest_data_and_unsafe_launch(self):
        for data in ({"../outside.py":"a"*64}, {"/root/unknown.py":"a"*64},
                     {"run.py":"code"}, {"settings.key":"a"*64}, {}):
            dump(self.release, data)
            with self.assertRaises(ValueError):
                b.releases([self.release])
        (self.run/"telemetry.launch").write_bytes(b'<launch><param name="password" value="fake"/></launch>')
        self.assertEqual(self.pack()["capture_codes"], {"13":1})


if __name__ == "__main__":
    unittest.main()
