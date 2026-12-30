"""F12 offline replay on locally generated receipts and five-sweep packets."""
from contextlib import redirect_stdout
from hashlib import sha256
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from navigation_core.storage import write_json
from tests.outdoor.test_single_replay import _make
from tools.outdoor import beam_replay, infer, sensors


class BeamRun(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.sensor = Path(temp.name)/"sensor"
        self.out = self.sensor.parent/"beam"
        listing = []
        for i, name in enumerate(("laser", "near", "missing", "no_packet"), 1):
            folder = self.sensor/str(i)
            _make(folder, name)
            listing.append(sha256((folder/"consensus.json").read_bytes()).hexdigest()+
                           "  sensor/"+folder.name+"/consensus.json\n")
        self.key = sha256("".join(listing).encode()).hexdigest()

    def run_packets(self):
        with redirect_stdout(io.StringIO()), \
             patch.object(sensors, "stereo_observations", side_effect=AssertionError("read other camera")):
            infer.run(self.sensor, self.out, ["F12L", "F12"], negative=True, receipt="consensus.json")

    def check(self):
        return beam_replay.verify(self.sensor, self.out, self.key, count=4)

    def _seal(self, keep_empty=False):
        manifest = []
        for folder in sorted(self.sensor.iterdir()):
            data = json.loads((folder/"sensor.json").read_bytes())
            k = 3 if folder.name == "1" else 0
            if keep_empty and folder.name == "2":
                k = 1
            for key in ("scans_ns", "point_counts"):
                data[key] = data[key][-k:] if k else []
            write_json(folder/"sensor.json", data)
            with np.load(folder/"lidar.npz", allow_pickle=False) as raw:
                records = {f"s{j}": raw[f"s{5-k+j}"] for j in range(k)}
            np.savez(folder/"lidar.npz", **records)
            frame = cv2.imdecode(np.frombuffer((folder/"image.png").read_bytes(), np.uint8), 1)
            (folder/"rgb.jpg").write_bytes(cv2.imencode(".jpg", frame)[1].tobytes())
            if not (folder/"depth.npz").exists():
                np.savez(folder/"depth.npz", perspective=np.full((256, 256), 47., np.float32))
            for item in ("depth.npz", "image.png", "lidar.npz", "rgb.jpg", "sensor.json"):
                digest = sha256((folder/item).read_bytes()).hexdigest()
                manifest.append(f"{digest}  sensor/{folder.name}/{item}\n")
        pin = sha256("".join(manifest).encode()).hexdigest()
        self.assertEqual(pin, beam_replay.sensor_manifest(sorted(self.sensor.iterdir())))
        return pin

    def test_five_file_manifest_including_unused_depth_and_jpeg(self):
        pin = self._seal()
        self.run_packets()
        def check(**kw):
            return beam_replay.verify(self.sensor, self.out, self.key, count=4, **kw)
        summary = check(sensor_sha=pin, sweeps=3)
        self.assertEqual(summary["sensor_sha"], pin)
        self.assertEqual(summary["counts"]["sweeps"], 3)
        self.assertEqual(summary["counts"]["no_scans"], 3)
        self.assertEqual(summary["counts"]["F12_hits"], 2)
        for wrong in ({}, {"sensor_sha": pin}, {"sweeps": 3}, {"sensor_sha": pin, "sweeps": 4},
                      {"sensor_sha": pin, "sweeps": 3.}, {"sensor_sha": "0"*64, "sweeps": 3}):
            with self.assertRaises(ValueError):
                check(**wrong)
        for item in ("depth.npz", "image.png", "lidar.npz", "rgb.jpg", "sensor.json"):
            path = self.sensor/"1"/item
            original = path.read_bytes()
            path.write_bytes(original+b" ")
            with self.assertRaisesRegex(ValueError, "sensor manifest"):
                check(sensor_sha=pin, sweeps=3)
            path.write_bytes(original)
        with patch.object(beam_replay, "sensor_manifest", side_effect=[pin, "0"*64]):
            with self.assertRaisesRegex(ValueError, "changed sensor"):
                check(sensor_sha=pin, sweeps=3)

    def test_seal_rejects_placeholder_sweeps(self):
        pin = self._seal(keep_empty=True)
        self.run_packets()
        with self.assertRaisesRegex(ValueError, "sweep inventory"):
            beam_replay.verify(self.sensor, self.out, self.key, count=4, sensor_sha=pin, sweeps=4)

    def test_empty_and_missing_packets_full_negative_controls_and_restart(self):
        with patch.object(infer, "native_depth", wraps=sensors.native_depth) as loader:
            self.run_packets()
            self.assertEqual([c.args[0].name for c in loader.call_args_list], ["2", "4"])
        summary = self.check()
        self.assertEqual(summary["counts"]["F12L_hits"], 1)
        self.assertEqual(summary["counts"]["F12_hits"], 2)
        self.assertEqual(summary["counts"]["stations"], 4)
        self.assertEqual(summary["counts"]["changed_keep_near"], 0)
        self.run_packets()
        self.assertEqual(self.check(), summary)
        with self.assertRaises(ValueError):
            beam_replay.verify(self.sensor, self.out, self.key)
        with self.assertRaises(ValueError):
            beam_replay.verify(self.sensor, self.out, "0"*64, count=4)
        for path in self.out.glob("[1-4].json"):
            bare, full = json.loads(path.read_bytes())["estimates"]
            self.assertNotIn("depth.npz", bare["single_inputs"])
            self.assertNotIn("side_inputs", full)
            self.assertEqual(len(full["controls"]), 11)
            for name in ("none", "far_false", "nan", "near_false", "jitter"):
                self.assertEqual(full["controls"][name]["estimate"], bare["bare_estimate"])

    def test_manifest_and_winner_eligibility_tampering(self):
        self.run_packets()
        record = self.out/"1.json"
        original = record.read_bytes()
        doc = json.loads(original)
        a, b = doc["estimates"]
        cam, scans = sensors.read_observation(self.sensor/"1")
        view = sensors.view_for(cam, scans, a["box"])
        beam_replay._verify_group(view, a)
        for row in (a, b):
            proof = row["laser_proof"]
            proof["shortlist"] = proof["shortlist"][1:]
            proof["faces"][proof["winner"]]["shortlist"] = proof["shortlist"]
        with self.assertRaises(ValueError):
            beam_replay._verify_group(view, a)
        write_json(record, doc)
        with self.assertRaises(ValueError):
            self.check()
        record.write_bytes(original)
        packet = self.sensor/"1"/"tile0.json"
        packet.write_bytes(packet.read_bytes()+b" ")
        with self.assertRaises(ValueError):
            self.check()

    def test_reject_side_image_or_mixed_receipt_before_opening_inputs(self):
        for mode, receipt, side in ((["F12L", "F4"], "consensus.json", None),
                                    (["F12"], "consensus.json", self.sensor),
                                    (["F12L"], "detector.json", None)):
            with self.assertRaises(ValueError):
                infer.run(self.sensor, self.out, mode, receipt=receipt, lateral=side)
        with patch.object(infer, "native_depth", side_effect=AssertionError("depth")):
            bare = infer.infer(self.sensor/"2", ["F12L"], negative=True, receipt="consensus.json")
            self.assertIsNone(bare[0]["surface_enu"])
