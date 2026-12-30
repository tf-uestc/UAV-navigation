"""Admission and interruption tests. No ROS or live flight calls."""
from contextlib import nullcontext
import json
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from tools.outdoor import fault_series as suite
from tools.outdoor import course


PANEL = Path(__file__).resolve().parents[2]/"docs/outdoor/fault-panel.json"


class Admission(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name).resolve()/"batch"
        src = self.root.parent/"release.json"
        src.write_bytes(b"{}")
        self.builds = dict(release=course.sha(src), ego="a"*64, px4="b"*64)
        self.pin = suite.freeze(self.root, PANEL, src, self.builds)

    def test_membership(self):
        plan, head = suite.verify_prefix(self.root, self.pin, 0)
        self.assertEqual(self.pin, head)
        self.assertEqual(plan["builds"], self.builds)
        for n, name in enumerate(suite.LABELS, 1):
            b = suite.stage(self.root, plan, n)
            self.assertEqual(b.folder.name, name)
            self.assertEqual(b.route["fault"], None if n < 5 else b.route["id"])
            self.assertEqual(b.route["trigger_m"], 2.)
            self.assertEqual(b.route["horizon"], 2.)
            command = course.command(b, None, "flight")
            self.assertIn("E2", command)
            self.assertIn(suite.MANIFEST, command)
            self.assertNotIn("--mount-z", command)
            self.assertNotIn("--horizon", command)

    def test_tamper(self):
        with self.assertRaises(ValueError):
            suite.verify_prefix(self.root, "0"*64, 0)
        with self.assertRaises(ValueError):
            suite.verify_prefix(self.root, self.pin, 1)
        with self.assertRaises(ValueError):
            suite.verify_prefix(self.root, self.pin, -1)
        (self.root/"manifest.json").write_bytes(b"[]")
        with self.assertRaises(ValueError):
            suite.verify_prefix(self.root, self.pin, 0)

    def test_claim_is_one_shot(self):
        with patch.object(course, "exclusive", return_value=nullcontext((99,100))), \
             patch.object(course, "idle"), patch.object(course.Window, "guard", return_value=None), \
             patch.object(course, "live_builds", return_value=self.builds), \
             patch.object(course, "invoke", side_effect=RuntimeError("lost supervisor")) as invoke:
            with self.assertRaises(ValueError):
                suite.one(self.root, self.pin, "x", 1)
            with self.assertRaises(RuntimeError):
                suite.one(self.root, self.pin, self.pin, 1)
            self.assertTrue((self.root/"receipts"/"01-warm.begin.json").is_file())
            with self.assertRaises(ValueError):
                suite.one(self.root, self.pin, self.pin, 1)
            self.assertEqual(invoke.call_count, 1)

    def test_changed_binary_or_time_exhausted(self):
        with patch.object(course, "exclusive", return_value=nullcontext((99,100))), \
             patch.object(course, "live_builds", return_value=dict(self.builds, ego="0"*64)), \
             patch.object(course, "invoke") as invoke:
            for blocked in ("time", None):
                with patch.object(course.Window, "guard", return_value=blocked):
                    with self.assertRaises(ValueError):
                        suite.one(self.root, self.pin, self.pin, 1)
            invoke.assert_not_called()
        self.assertFalse(list((self.root/"receipts").iterdir()))

    def test_missing_build_and_foreign_exit(self):
        b = suite.stage(self.root, course.exact(self.root/"freeze.json"), 1)
        ok = dict(start_ok=True, complete=False, builds=b.builds, build_sha=suite.digest(b.builds))
        outcome = course.outcome("exited", 1)
        suite.verify_exit(b, ok, outcome)
        for op in (dict(ok, build_sha=None), dict(ok, builds={}), dict(ok, complete=0),
                   dict(ok, start_ok=1), dict(ok, complete=True)):
            with self.assertRaises(ValueError):
                suite.verify_exit(b, op, outcome)
        for state in (course.outcome("spawn_error"), course.outcome("exited", True),
                      course.outcome("exited", 2), course.outcome("timeout", 1)):
            with self.assertRaises(ValueError):
                suite.verify_exit(b, ok, state)

    def test_resealed_flags_and_substituted_verdict(self):
        plan = course.exact(self.root/"freeze.json")
        b = suite.stage(self.root, plan, 1)
        b.folder.mkdir()
        (self.root/"logs"/"001.flight.log").write_bytes(b"run")
        start = dict(previous=self.pin, job=b.job, command=course.command(b,None,"flight"), started_ns=1)
        course.once(self.root/"receipts"/"01-warm.begin.json", suite.canonical(start))
        ok = dict(start_ok=True, complete=True, builds=b.builds, build_sha=suite.digest(b.builds),
                  started_ns=2, ended_ns=3)
        capture = dict(exit=course.outcome("exited", 0), log={})
        good = dict(capture=capture, admissible=True, passed=True, verified_count=1)
        saved = dict(good, begin=suite.digest(start), ended_ns=4)
        file = self.root/"receipts"/"01-warm.end.json"
        with patch.object(course, "verify_capture"), patch.object(course, "attempt", return_value=ok), \
             patch.object(suite, "results", return_value=good):
            file.write_bytes(suite.canonical(saved))
            self.assertEqual(suite.verify_prefix(self.root, self.pin, 1, replay=True)[1], suite.digest(saved))
            for changes in (dict(admissible=1), dict(passed=False), dict(ended_ns=2),
                            dict(verified_count=3), dict(capture=dict(capture, log=None))):
                file.write_bytes(suite.canonical(dict(saved, **changes)))
                with self.assertRaises(ValueError):
                    suite.verify_prefix(self.root, self.pin, 1, replay=True)


@unittest.skipUnless(os.environ.get("UAV_FAULT_ARCHIVE"), "optional local SITL witnesses")
class ArchivedFaults(unittest.TestCase):
    def run_grid(self, name):
        folder = Path(os.environ["UAV_FAULT_ARCHIVE"])/("fault"+name+"01")
        route, proof = (json.loads((folder/(s+".json")).read_bytes()) for s in ("route","attempt"))
        return suite.replay_grids(folder,route,proof)

    def test_all_six(self):
        for name in ("map","odom","timeout","stall","emergency","cancel"):
            with self.subTest(case=name):
                report = self.run_grid(name)
                self.assertTrue(all(row["embedded"] == 1 for row in report["sessions"]))
                self.assertEqual(len(report["bindings"]), report["commanded_splines"])

    def test_wrong_session_behind_original_filename(self):
        root = Path(os.environ["UAV_FAULT_ARCHIVE"])/"faultemergency01"/"witness"
        alternate, = root.glob("*.ogw")
        witness = suite.evidence.Witness
        with patch.object(suite.evidence, "Witness", side_effect=lambda path: witness(alternate)):
            with self.assertRaisesRegex(ValueError, "wrong OGW session"):
                self.run_grid("cancel")
