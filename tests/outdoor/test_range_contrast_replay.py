"""Offline F13 and F4A regressions on four local synthetic sensor folders."""
from contextlib import redirect_stdout
from hashlib import sha256
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import cv2

from navigation_core.outdoor import dense
from navigation_core.outdoor.contracts import Estimate
from navigation_core.storage import write_json
from tests.outdoor import test_beam_replay
from tests.outdoor.test_single_replay import _make
from tools.outdoor import range_contrast_replay as replay, infer, sensors


class Runs(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        root = Path(temp.name)
        self.sensor = root/"sensor"
        self.out = root/"single"
        self.f4 = root/"four"
        self.combined = root/"combined"
        listing = []
        for i, kind in enumerate(("laser", "near", "missing", "no_packet"), 1):
            folder = self.sensor/str(i)
            _make(folder, kind)
            listing.append(sha256((folder/"consensus.json").read_bytes()).hexdigest()+
                           "  sensor/"+folder.name+"/consensus.json\n")
        self.key = sha256("".join(listing).encode()).hexdigest()

    def single(self):
        with redirect_stdout(io.StringIO()), \
             patch.object(sensors, "stereo_observations", side_effect=AssertionError("read sides")), \
             patch.object(cv2, "imread", side_effect=AssertionError("read color")):
            infer.run(self.sensor, self.out, ["F13L", "F13"], negative=True, receipt="consensus.json")

    def verify(self, **kw):
        return replay.verify(self.sensor, self.out, self.key, count=4, **kw)

    def test_original_endpoints_controls_and_failure_records(self):
        with patch.object(infer, "native_depth", wraps=sensors.native_depth) as loader:
            self.single()
            self.assertEqual([c.args[0].name for c in loader.call_args_list], ["2", "4"])
        totals = self.verify()
        self.assertEqual(totals["counts"]["F13L_hits"], 1)
        self.assertEqual(totals["counts"]["F13_hits"], 2)
        self.assertEqual(totals["counts"]["boxes"], 3)
        self.assertEqual(totals["counts"]["stations"], 4)
        self.single()
        self.assertEqual(self.verify(), totals)
        for idx in range(1, 5):
            a, b = replay._read(self.out/f"{idx}.json")["estimates"]
            self.assertNotIn("depth.npz", a["single_inputs"])
            self.assertNotIn("side_inputs", b)
            self.assertEqual(a["laser_proof"], b["laser_proof"])
            for name in replay._CONTROLS[:5]:
                self.assertEqual(b["controls"][name]["estimate"], a["bare_estimate"])
            self.assertEqual(b["controls"]["keep_near"]["estimate"], replay._estimate(b))
        with self.assertRaises(ValueError):
            replay.verify(self.sensor, self.out, self.key)
        with self.assertRaises(ValueError):
            replay.verify(self.sensor, self.out, "0"*64, count=4)

    def test_no_lateral_root_or_real_depth_for_F13L(self):
        for mode, receipt, side in ((["F13L", "F4"], "consensus.json", None),
                                    (["F13"], "consensus.json", self.sensor),
                                    (["F13L"], "detector.json", None)):
            with self.assertRaises(ValueError):
                infer.run(self.sensor, self.out, mode, receipt=receipt, lateral=side)
        with patch.object(infer, "native_depth", side_effect=AssertionError("depth")), \
             patch.object(cv2, "imread", side_effect=AssertionError("image")):
            row, = infer.infer(self.sensor/"2", ["F13L"], negative=True, receipt="consensus.json")
            self.assertIsNone(row["surface_enu"])

    def test_optional_five_file_seal_and_total_sweeps(self):
        pin = test_beam_replay.BeamRun._seal(self)
        self.single()
        summary = self.verify(sensor_sha=pin, sweeps=3)
        self.assertEqual(summary["counts"]["no_scans"], 3)
        self.assertEqual(summary["counts"]["F13_hits"], 2)
        for params in ({}, {"sensor_sha": pin}, {"sweeps": 3}, {"sensor_sha": pin, "sweeps": 4}):
            with self.assertRaises(ValueError):
                self.verify(**params)
        for item in ("depth.npz", "image.png", "lidar.npz", "rgb.jpg", "sensor.json"):
            path = self.sensor/"1"/item
            original = path.read_bytes()
            path.write_bytes(original+b" ")
            with self.assertRaisesRegex(ValueError, "sensor manifest"):
                self.verify(sensor_sha=pin, sweeps=3)
            path.write_bytes(original)

    def test_reject_changed_receipts_and_proofs(self):
        self.single()
        doc = replay._read(self.out/"1.json")
        row = doc["estimates"][0]
        cam, scans = sensors.read_observation(self.sensor/"1")
        view = sensors.view_for(cam, scans, row["box"])
        replay._verify_laser(view, row)
        row["laser_proof"]["shortlist"].pop()
        with self.assertRaisesRegex(ValueError, "shortlist"):
            replay._verify_laser(view, row)
        near = replay._read(self.out/"2.json")
        full = near["estimates"][1]
        cam, scans = sensors.read_observation(self.sensor/"2")
        replay._verify_native(self.sensor/"2", full, cam, scans)
        full["near_proof"]["banks"][0]["pixels"][1] = full["near_proof"]["banks"][0]["pixels"][0]
        with self.assertRaisesRegex(ValueError, "bank"):
            replay._verify_native(self.sensor/"2", full, cam, scans)
        write_json(self.out/"2.json", near)
        with self.assertRaisesRegex(ValueError, "replay mismatch"):
            self.verify()
        record = self.sensor/"1"/"tile2.json"
        record.write_bytes(record.read_bytes()+b" ")
        with self.assertRaisesRegex(ValueError, "Q2 replay"):
            self.verify()

    def _synthetic_f4(self):
        lateral = self.sensor.parent/"aux"/"sensor"
        for v in range(1, 5):
            for suffix in ("-l", "-r"):
                path = lateral/(str(v)+suffix)
                path.mkdir(parents=True)
                write_json(path/"side.json", dict(synthetic=True, suffix=suffix))

        def base(view, color, others):
            if len(view.scans[-1].points_enu):
                xyz = tuple(view.camera.origin+view.camera.rays([252, 252])*2.9)
                return Estimate(xyz, xyz, "rgb_sgbm", .73, 9, "synthetic")
            return Estimate(None, None, "rgb_sgbm", 0., 0, "abstain")

        sides = ([], [{"side": -1}, {"side": 1}])
        with redirect_stdout(io.StringIO()), patch.object(sensors, "stereo_observations", return_value=sides), \
             patch.object(dense, "estimate", side_effect=base):
            infer.run(self.sensor, self.f4, ["F4", "F4N"], negative=True, receipt="consensus.json",
                      lateral=lateral)
        other = replay._read(self.f4/"settings.json")["secondary_sha"]
        digest = sha256(b"".join((self.f4/f"{i}.json").read_bytes() for i in range(1, 5))).hexdigest()
        return digest, other

    def test_frozen_augmentation_preserves_values_failures_and_prior_controls(self):
        self.single()
        digest, other = self._synthetic_f4()
        args = dict(f4=self.f4, out=self.combined, f4_sha=digest)
        with self.assertRaisesRegex(ValueError, "pre-registered"):
            self.verify(**args)
        self.assertFalse(self.combined.exists())
        with patch.object(replay, "_F4_STREAM", digest), patch.object(replay, "_SIDE_STREAM", other), \
             patch.object(sensors, "stereo_observations", side_effect=AssertionError("read sides")):
            summary = self.verify(**args)
            self.assertEqual(summary["counts"]["F4_hits"], 1)
            self.assertEqual(summary["counts"]["F4A_hits"], 2)
            self.assertEqual(summary["counts"]["F4A_attempts"], 2)
            self.assertEqual(summary["counts"]["added_near_depth"], 1)
            self.assertEqual(self.verify(**args), summary)
            for i in range(1, 5):
                combined, = replay._read(self.combined/f"{i}.json")["estimates"]
                base, backup = replay._read(self.f4/f"{i}.json")["estimates"]
                _, full = replay._read(self.out/f"{i}.json")["estimates"]
                chosen = full if i == 2 else base
                self.assertEqual(combined["mode"], "F4A")
                self.assertEqual(replay._estimate(combined), replay._estimate(chosen))
                self.assertEqual(combined["range_m"], chosen["range_m"])
                self.assertEqual(combined["base_estimate"], replay._estimate(base))
                self.assertEqual(combined["f4n_controls"], backup.get("controls"))
                self.assertEqual(combined["ms"], base["ms"]+(full["ms"] if i in (2, 4) else 0.))
                for name in replay._CONTROLS[:5]:
                    self.assertEqual(combined["controls"][name]["estimate"], replay._estimate(base))
            changed = self.f4/"1.json"
            original = changed.read_bytes()
            changed.write_bytes(original+b" ")
            with self.assertRaisesRegex(ValueError, "byte stream"):
                self.verify(**args)
            changed.write_bytes(original)
            altered = self.combined/"2.json"
            doc = json.loads(altered.read_bytes())
            doc["estimates"][0]["range_m"] += .01
            write_json(altered, doc)
            with self.assertRaisesRegex(ValueError, "inconsistent F4A"):
                self.verify(**args)


if __name__ == "__main__":
    unittest.main()
