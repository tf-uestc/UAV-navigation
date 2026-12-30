"""Local, generated packets. No service, account, credentials or scoring inputs."""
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

from adapters.airsim.geometry import optical
from adapters.airsim.outdoor import OFFSET_FRD
from navigation_core.storage import write_json
from tests.outdoor.test_frustum import _grid, _rig
from tests.outdoor.test_relief import BOX, plane
from tools.outdoor import consensus, infer, sensors, single_replay


def _make(folder, case):
    folder.mkdir(parents=True)
    when = 2_000_000_000
    times = [when-450_000_000+i*100_000_000 for i in range(5)]
    points = np.empty((0, 3), np.float32)
    box = list(BOX) if case != "missing" else None
    if case == "laser":
        measured = _rig(_grid(2.5, 10., 6))
        eye, axes = optical(np.zeros(3), np.eye(3), 0)
        origin = OFFSET_FRD*[1., -1., -1.]
        points = (eye+measured.scans[0].points_enu@axes.T-origin).astype(np.float32)
        box = list(measured.box)
    meta = dict(query="Synthetic target", camera=0, first_ns=when-500_000_000,
                last_ns=when, time_ns=when, depth_ns=when, scans_ns=times,
                point_counts=[len(points)]*5, first_body_enu=[0.]*3, last_body_enu=[0.]*3,
                first_flu_to_enu=np.eye(3).tolist(), last_flu_to_enu=np.eye(3).tolist())
    write_json(folder/"sensor.json", meta)
    np.savez(folder/"lidar.npz", **{"s%d"%i: points for i in range(5)})
    image = np.full((512, 512, 3), 33, np.uint8)
    if case == "near":
        image[198:314, 184:332] = 210
        np.savez(folder/"depth.npz", perspective=plane().astype(np.float32))
    (folder/"image.png").write_bytes(cv2.imencode(".png", image)[1].tobytes())
    # Six fake local receipt records exercise the frozen selector only.
    for i, name in enumerate(consensus.ORDER):
        detected = box if i < 2 else None
        key = int(folder.name)*6+i
        record = dict(query=meta["query"], ledger_id=key, digest=str(key),
                      status="ok" if detected else "none", box=detected, model="fixture",
                      cost_cny=0., elapsed_s=0., prompt_sha256="synthetic")
        write_json(folder/name, record)
    write_json(folder/"consensus.json", consensus.aggregate(folder))


class Replay(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.sensor = Path(temp.name)/"sensor"
        self.out = self.sensor.parent/"predictions"
        self.modes = ["F1", "F11L", "F11"]
        keys = []
        for i, name in enumerate(("missing", "laser", "near", "no_packet"), 1):
            folder = self.sensor/str(i)
            _make(folder, name)
            keys.append(sha256((folder/"consensus.json").read_bytes()).hexdigest()+
                        "  sensor/"+folder.name+"/consensus.json\n")
        self.q2_sha = sha256("".join(keys).encode()).hexdigest()

    def _run(self):
        with redirect_stdout(io.StringIO()), \
             patch.object(sensors, "stereo_observations", side_effect=AssertionError("read side image")):
            infer.run(self.sensor, self.out, self.modes, negative=True, receipt="consensus.json")

    def _check(self):
        return single_replay.verify(self.sensor, self.out, self.q2_sha, count=4)

    def test_real_packet_contract_raw_endpoint_and_depth_gate(self):
        with patch.object(infer, "native_depth", wraps=sensors.native_depth) as loader:
            self._run()
            self.assertEqual([c.args[0].name for c in loader.call_args_list], ["3", "4"])
        result = self._check()
        self.assertEqual(result["counts"]["stations"], 4)
        self.assertEqual(result["counts"]["boxes"], 3)
        self.assertEqual(result["counts"]["F1_kept"], 1)
        self.assertEqual(result["counts"]["F11L_hits"], 1)
        self.assertEqual(result["counts"]["F11_hits"], 2)
        self.assertEqual(result["counts"]["F11_native_uncovered"], 1)
        self.assertNotIn("Synthetic target", json.dumps(result))
        self._run()
        self.assertEqual(result, self._check())
        for path in ("1", "2", "3", "4"):
            packet = json.loads((self.out/(path+".json")).read_bytes())
            _, bare, full = packet["estimates"]
            self.assertNotIn("side_inputs", full)
            self.assertEqual("depth.npz" in full["single_inputs"], path == "3")
            self.assertEqual(len(full["controls"]), 11)
            for key in ("none", "far_false", "nan", "near_false", "jitter"):
                self.assertEqual(full["controls"][key]["estimate"], bare["bare_estimate"])
            self.assertEqual(full["controls"]["keep_near"]["estimate"], full["bare_estimate"]
                             if path != "3" else single_replay._estimate(full))

    def test_wrong_stream_injected_row_and_invisible_file_change(self):
        self._run()
        with self.assertRaises(ValueError):
            single_replay.verify(self.sensor, self.out, "a"*64, count=4)
        with self.assertRaises(ValueError):
            single_replay.verify(self.sensor, self.out, self.q2_sha)
        record = self.out/"2.json"
        original = record.read_bytes()
        data = json.loads(original)
        data["estimates"][2]["laser_proof"]["selected_row"] += 1
        write_json(record, data)
        with self.assertRaises(ValueError):
            self._check()
        record.write_bytes(original)
        # Same decoded RGB, altered physical file.
        png = self.sensor/"2"/"image.png"
        raw = png.read_bytes()
        png.write_bytes(raw+b"extra")
        with self.assertRaises(ValueError):
            self._check()
        png.write_bytes(raw)
        tiles = self.sensor/"2"/"tile1.json"
        tiles.write_bytes(tiles.read_bytes()+b" ")
        with self.assertRaises(ValueError):
            self._check()

    def test_prebound_zero_and_partial_scan_ledger(self):
        folders = sorted(self.sensor.iterdir())
        for d, n in zip(folders, (0, 3, 0, 0)):
            info = json.loads((d/"sensor.json").read_bytes())
            with np.load(d/"lidar.npz", allow_pickle=False) as old:
                keep = {"s%d"%k:old["s%d"%k] for k in range(n)}
            info.update(scans_ns=info["scans_ns"][:n], point_counts=info["point_counts"][:n])
            write_json(d/"sensor.json", info)
            np.savez(d/"lidar.npz", **keep)
            (d/"rgb.jpg").write_bytes(cv2.imencode(".jpg", cv2.imread(str(d/"image.png")))[1].tobytes())
            if not (d/"depth.npz").exists():
                np.savez(d/"depth.npz", perspective=np.full((256,256), np.nan, np.float32))
        pin = single_replay.sensor_manifest(folders)
        self._run()
        def check(**opts):
            return single_replay.verify(self.sensor, self.out, self.q2_sha, count=4, **opts)
        with self.assertRaises(ValueError):
            self._check()
        for opts in (dict(sensor_sha=pin), dict(sweeps=3),
                     dict(sensor_sha=pin, sweeps=4), dict(sensor_sha="0"*64, sweeps=3)):
            with self.assertRaises(ValueError):
                check(**opts)
        summary = check(sensor_sha=pin, sweeps=3)
        self.assertEqual(summary["counts"]["no_scans"], 3)
        self.assertEqual(summary["counts"]["stations"], 4)
        self.assertEqual(summary["counts"]["sweeps"], 3)
        self.assertEqual(summary["sensor_sha"], pin)
        for name in ("1","3","4"):
            rows = json.loads((self.out/(name+".json")).read_bytes())["estimates"]
            self.assertTrue(all(r["surface_enu"] is None for r in rows[:2]))
            if rows[2]["surface_enu"] is not None:
                self.assertEqual((name, rows[2]["source"]), ("3","near_depth"))
        packet = folders[-1]/"lidar.npz"
        packet.write_bytes(packet.read_bytes()+b"trailing")
        with self.assertRaisesRegex(ValueError, "sensor manifest"):
            check(sensor_sha=pin, sweeps=3)

    def test_central_only_and_q2_locked_before_io(self):
        for mode, receipt, lateral in ((["F11", "F4"], "consensus.json", None),
                                      (["F11L"], "consensus.json", self.sensor),
                                      (["F11"], "detector.json", None)):
            with self.assertRaises(ValueError):
                infer.infer(self.sensor, mode, receipt=receipt, lateral=lateral)
            with self.assertRaises(ValueError):
                infer.run(self.sensor, self.out, mode, receipt=receipt, lateral=lateral)
        with patch.object(infer, "native_depth", side_effect=AssertionError("F11L read depth")):
            rows = infer.infer(self.sensor/"3", ["F11L"], negative=True, receipt="consensus.json")
            self.assertIsNone(rows[0]["surface_enu"])


if __name__ == "__main__":
    unittest.main()
