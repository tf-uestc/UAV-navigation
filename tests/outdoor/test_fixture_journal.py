"""Synthetic static fixture. No simulator, holdout objects or network access."""
from contextlib import contextmanager
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest import mock

import numpy as np

from adapters.airsim.outdoor import NAME, profile
from adapters.airsim.stream import DRONE
from tools.outdoor import acquire, fixture_journal as j, revisit, stereo_fixture as stereo


def packet(root, key="one", number=1, verified=True):
    files = {}
    for relative, names in j.members(key, False).items():
        folder = root/relative
        folder.mkdir(parents=True)
        for name in names:
            path = folder/name
            path.write_bytes(j.canonical(dict(reference_verified=verified)) if name == "reference.json"
                             else name.encode("ascii"))
            files[path.relative_to(root).as_posix()] = j.digest(path)
    return dict(id=key, attempt=number, hashes=files, stored=True)


class Rig(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.out = self.root/"out"
        self.cfg = dict(PhysicsEngineName="ExternalPhysicsEngine",
                        Vehicles={DRONE: dict(VehicleType="SimpleFlight", Sensors={NAME: profile()})})
        self.live = None
        self.stack = SimpleNamespace(check=lambda: None, px4=False, ego=False)
        self.rpc = SimpleNamespace(getSettingsString=lambda: json.dumps(self.live or self.cfg),
                                   simSetSegmentationObjectID=lambda *_: True)
        self.rows = [dict(id="one", group="D", channel=0)]
        self.role = "ue"
        self.engines = []
        self.shots = []
        self.faults = []
        self.verified = True

    @contextmanager
    def fixture(self, run):
        self.engines.append(run)
        (run/"settings.json").write_bytes(j.canonical(self.cfg))
        proc = dict(role=self.role, pid=42, executable="CabinLake-Linux-Shipping")
        (run/"processes.jsonl").write_bytes(j.canonical(proc)+b"\n")
        yield self.stack

    def expose(self, rpc, row, stage, number):
        self.assertTrue((stage/"start.json").is_file())
        self.shots.append((row["id"], number))
        if self.faults:
            cause = self.faults.pop(0)
            if cause:
                orphan = stage/"sensor"/row["id"]
                orphan.mkdir(parents=True)
                (orphan/"image.png").write_bytes(b"partial")
                raise cause
        return packet(stage, row["id"], number, self.verified)

    def process(self):
        with mock.patch.object(acquire, "fixture", self.fixture), \
             mock.patch.object(acquire, "connect", return_value=self.rpc), \
             mock.patch.object(acquire, "capture", self.expose):
            revisit.process(self.out, self.rows)

    def records(self):
        return [json.loads(line) for line in (self.out/"capture.jsonl").read_bytes().splitlines()]

    def test_third_failure_is_final_other_station_still_captured(self):
        self.rows.append(dict(id="two", group="D", channel=2))
        self.faults = [RuntimeError] * 3
        for _ in range(2):
            with self.assertRaisesRegex(RuntimeError, "incomplete static"):
                self.process()
        self.assertEqual(self.shots, [("one", 1), ("one", 2), ("one", 3), ("two", 1)])
        self.assertEqual(len(self.engines), 1)
        self.assertFalse((self.out/"sensor"/"one").exists())
        self.assertTrue((self.out/"sensor"/"two"/"sensor.json").exists())
        self.assertIn("sensor/one/image.png", self.records()[2]["partial_sha"])
        (self.out/".attempts"/"one"/"2"/"sensor"/"one"/"image.png").write_bytes(b"changed")
        with self.assertRaisesRegex(ValueError, "unpublished"):
            self.process()

    def test_abrupt_exit_spends_one_attempt_and_unknown_reference_is_published(self):
        self.verified = False
        self.faults = [KeyboardInterrupt, ValueError]
        with self.assertRaises(KeyboardInterrupt):
            self.process()
        self.assertFalse((self.out/"sensor"/"one").exists())
        self.process()
        self.process()
        self.assertEqual(self.shots, [("one", 1), ("one", 2), ("one", 3)])
        rows = self.records()
        self.assertTrue(rows[0]["recovery_wall"])
        self.assertTrue(rows[2]["unscorable_reference"])
        self.assertFalse(rows[2]["reference_verified"])
        self.assertTrue(rows[2]["stored"])
        self.assertTrue((self.out/"sensor"/"one"/"sensor.json").is_file())
        self.assertTrue((self.out/"evaluation"/"one"/"reference.json").is_file())
        self.assertNotEqual(rows[0]["engine"], rows[1]["engine"])
        self.assertEqual(len(self.engines), 2)

    def test_resume_between_publications_and_repair_committed_log_only(self):
        rename = Path.rename

        def interrupt(source, dest):
            if dest.parent.name == "sensor":
                raise KeyboardInterrupt
            return rename(source, dest)

        with mock.patch.object(Path, "rename", interrupt), self.assertRaises(KeyboardInterrupt):
            self.process()
        self.assertTrue((self.out/"evaluation"/"one").exists())
        self.assertFalse((self.out/"sensor"/"one").exists())
        self.process()
        log = self.out/"capture.jsonl"
        old = log.read_bytes()
        log.write_bytes(b"")
        self.process()
        self.assertEqual(log.read_bytes(), old)
        self.assertEqual(self.shots, [("one", 1)])
        image = self.out/"sensor"/"one"/"image.png"
        image.write_bytes(b"bad")
        with self.assertRaisesRegex(ValueError, "digest"):
            self.process()

    def test_rpc_settings_and_process_rejected_before_activation(self):
        for i, fault in enumerate(("px4", "ego", "physics", "vehicle", "sensors", "proc", "rpc")):
            self.out = self.root/str(i)
            cfg = json.loads(j.canonical(self.cfg))
            stack = SimpleNamespace(**vars(self.stack))
            if fault in ("px4", "ego"):
                setattr(stack, fault, True)
            elif fault == "physics":
                cfg["PhysicsEngineName"] = "FastPhysicsEngine"
            elif fault == "vehicle":
                cfg["Vehicles"][DRONE]["VehicleType"] = "PX4Multirotor"
            elif fault == "sensors":
                cfg["Vehicles"][DRONE]["Sensors"][NAME]["Range"] -= 1
            role = "px4" if fault == "proc" else "ue"
            with mock.patch.object(self, "stack", stack), mock.patch.object(self, "cfg", cfg), \
                 mock.patch.object(self, "role", role), mock.patch.object(self, "live", {"unexpected": 1}
                                                                         if fault == "rpc" else None):
                with self.assertRaises((RuntimeError, ValueError), msg=fault):
                    self.process()
        self.assertFalse(self.shots)

    def test_legacy_development_and_old_failure_restart(self):
        key = min(j.LEGACY_D)
        self.rows[0]["id"] = key
        self.out.mkdir()
        (self.out/"plan.json").write_bytes(j.canonical(self.rows))
        record = dict(packet(self.out, key), elapsed_s=.1)
        log = self.out/"capture.jsonl"
        log.write_bytes(j.canonical(record)+b"\n")
        self.process()
        self.assertFalse(self.shots)
        log.write_bytes(j.canonical(dict(record, hashes={}))+b"\n")
        with self.assertRaises(ValueError):
            self.process()
        self.out = self.root/"old"
        self.out.mkdir()
        (self.out/"plan.json").write_bytes(j.canonical(self.rows))
        log = self.out/"capture.jsonl"
        log.write_bytes(j.canonical(dict(id=key, stored=False, elapsed_s=.2, attempt=1))+b"\n")
        self.process()
        self.assertEqual(self.shots, [(key, 2)])

    def test_non_development_cannot_downgrade_or_reencode_receipts(self):
        self.rows[0]["group"] = "H"
        self.process()
        log = self.out/"capture.jsonl"
        saved, = self.records()
        log.write_bytes(json.dumps(saved).encode()+b"\n")
        with self.assertRaisesRegex(ValueError, "noncanonical"):
            self.process()
        (self.out/".attempts").rename(self.out/"hidden")
        for success in (False, True):
            log.write_bytes(j.canonical(dict(id="one", attempt=1, stored=success, elapsed_s=.1))+b"\n")
            with self.assertRaisesRegex(ValueError, "legacy"):
                self.process()
        self.assertEqual(self.shots, [("one", 1)])

    def test_ledger_damage_plan_mismatch_and_writer_lock(self):
        with j.exclusive(self.out), self.assertRaises(OSError):
            self.process()
        self.faults = [RuntimeError]
        self.process()
        log = self.out/"capture.jsonl"
        old = log.read_bytes()
        first, second = self.records()
        for rows in ([second], [dict(first, attempt=True)], [dict(first, id="unknown")],
                     [first, dict(second, attempt=1)], [first, second, second], [dict(first, elapsed_s=12), second]):
            log.write_bytes(b"".join(j.canonical(r)+b"\n" for r in rows))
            with self.assertRaises(ValueError):
                self.process()
        log.write_bytes(old)
        for name in ("settings.json", "reported.json", "processes.jsonl"):
            path = self.engines[0]/name
            data = path.read_bytes()
            path.write_bytes(data+b" ")
            with self.assertRaises(ValueError):
                self.process()
            path.write_bytes(data)
        self.rows[0]["channel"] = 3
        with self.assertRaises(ValueError):
            self.process()

    def test_lateral_crash_and_exhaustion(self):
        rows = [{"name": "abc-l"}, {"name": "abc-r"}]
        calls = []

        def capture(rpc, row):
            calls.append(row["name"])
            if row["name"] == "abc-l":
                raise KeyboardInterrupt if len(calls) == 1 else ValueError
            return {"camera": 0}, np.zeros((8, 8, 3), np.uint8), {"error_m": 0.}

        with mock.patch.object(stereo, "fixture", self.fixture), \
             mock.patch.object(stereo, "connect", return_value=self.rpc), \
             mock.patch.object(stereo, "rig_plan", return_value=rows), \
             mock.patch.object(stereo, "capture", capture):
            with self.assertRaises(KeyboardInterrupt):
                stereo.collect(self.root, self.out)
            for _ in range(2):
                with self.assertRaisesRegex(RuntimeError, "incomplete static"):
                    stereo.collect(self.root, self.out)
            self.assertEqual(calls, ["abc-l"]*3+["abc-r"])
            self.assertEqual([row["attempt"] for row in self.records()], [1, 2, 3, 1])
            self.assertTrue((self.out/"sensor"/"abc-r"/"side.json").exists())
            self.assertFalse((self.out/"sensor"/"abc-l").exists())
            (self.out/"check"/"abc-r.json").write_bytes(b"{}")
            with self.assertRaisesRegex(ValueError, "digest"):
                stereo.collect(self.root, self.out)


if __name__ == "__main__":
    unittest.main()
