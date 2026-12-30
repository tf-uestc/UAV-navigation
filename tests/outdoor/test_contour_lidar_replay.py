"""Development archive checks using synthetic packets and fake receipt bytes."""
from contextlib import redirect_stderr, redirect_stdout
from copy import deepcopy
from hashlib import sha256
import io
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from navigation_core.outdoor import dense
from navigation_core.outdoor.contracts import Estimate
from navigation_core.storage import write_json
from tests.outdoor.test_contour_lidar import EMPTY, _measure, _scene
from tests.outdoor.test_triview_replay import _fixture, _rgb, _stream
from tools.outdoor import consensus, contour_lidar_replay as replay, infer, sensors
from tools.outdoor.single_replay import _estimate, _read, _sha


def _fixture_laser(folder, lateral):
    # A calibrated 512 image and matching non-concentric physical scan.
    camera, scans = sensors.read_observation(folder)
    small, texture = _scene(stride=8)
    offset = np.array([158, 137])
    image = np.full((512, 512, 3), 99, np.uint8)
    image[137:309, 158:330] = texture
    exposure = _rgb(folder/"image.png", image)
    _rgb(folder/"rgb.jpg", image)
    uv, z = small.camera.project(small.scans[-1].points_enu)
    uv += offset
    xyz = np.column_stack(((uv-255.5)/256.*z[:, None], z))
    local = camera.origin+xyz @ camera.optical_to_enu.T-scans[-1].origin
    np.savez(folder/"lidar.npz", **{f"s{k}": local.astype(np.float32) for k in range(5)})
    meta = _read(folder/"sensor.json")
    meta["point_counts"] = [len(local)]*5
    write_json(folder/"sensor.json", meta)
    sensor_sha = _sha((folder/"sensor.json").read_bytes())
    for suffix in ("-l", "-r"):
        path = lateral/(folder.name+suffix)/"side.json"
        write_json(path, dict(_read(path), exposure_sha=exposure, central_sha=sensor_sha))
    box = (np.asarray(small.box).reshape(2, 2)*.172+offset).ravel()/.512
    for name in consensus.ORDER[:2]:
        write_json(folder/name, dict(_read(folder/name), box=box.tolist()))
    write_json(folder/"consensus.json", consensus.aggregate(folder))


class Blind(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        temp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(temp.cleanup)
        home = Path(temp.name)
        cls.sensor = home/"central"/"sensor"
        cls.lateral = home/"sides"/"sensor"
        cls.old, cls.out = home/"old", home/"contour"
        for key, kind in (("39", "empty"), ("21", "hit"), ("10", "try")):
            _fixture(cls.sensor/key, cls.lateral, kind)
        _fixture_laser(cls.sensor/"10", cls.lateral)
        cam, _ = sensors.read_observation(cls.sensor/"21")
        base = Estimate(cam.origin+cam.optical_to_enu[:, 2]*5.1, None, "lidar", .85, 14)
        with redirect_stdout(io.StringIO()), patch.object(dense, "estimate", side_effect=[EMPTY, EMPTY, base, base]):
            infer.run(cls.sensor, cls.old, ["F4", "F4N"], negative=True, receipt="consensus.json",
                      lateral=cls.lateral)
        folders = sorted(cls.sensor.iterdir())
        q2, side = sha256(), sha256()
        for folder in folders:
            q2.update(f"{_sha((folder/'consensus.json').read_bytes())}  sensor/{folder.name}/consensus.json\n".encode())
        for path in sorted(cls.lateral.glob("*/side.json")):
            side.update(path.read_bytes())
        cls.pins = dict(_COUNT=3, _SENSOR=replay.frozen.sensor_manifest(folders), _Q2=q2.hexdigest(),
                        _SIDE_STREAM=side.hexdigest(), _F4_STREAM=_stream(cls.old))
        with patch.multiple(replay.frozen, **cls.pins), \
             patch.object(sensors, "native_depth", side_effect=AssertionError("no depth")):
            cls.result = replay.run(cls.sensor, cls.lateral, cls.old, cls.out)

    def check(self, **options):
        with patch.multiple(replay.frozen, **self.pins), \
             patch.object(infer, "infer", side_effect=AssertionError("no new F4")), \
             patch.object(sensors, "native_depth", side_effect=AssertionError("no depth")):
            return replay.run(self.sensor, self.lateral, self.old, self.out, **options)

    def test_original_no_box_accepted_no_depth_and_full_replay(self):
        self.assertEqual(replay.frozen._COUNT, 228)
        self.assertEqual(self.result["modes"], ["F17C"])
        self.assertEqual(self.result["raw_sha"], _stream(self.out))
        self.assertEqual(set(self.result), set(_read(self.out/"settings.json")) | {"raw_sha"})
        self.assertEqual(self.result, self.check(verify=True, sealed_sha=self.result["raw_sha"]))
        self.assertEqual(self.result, self.check())
        for key in ("10", "21", "39"):
            prior = _read(self.old/(key+".json"))
            doc = _read(self.out/(key+".json"))
            self.assertEqual(prior["identity"], doc["identity"])
            f4 = prior["estimates"][0]
            row, = doc["estimates"]
            self.assertEqual(row["base_estimate"], _estimate(f4))
            self.assertEqual(row["side_inputs"], f4["side_inputs"])
            self.assertNotIn("depth.npz", row["pins"])
            self.assertEqual(row["model_cny"], f4["model_cny"])
            self.assertEqual(row["f4_ms"], f4["ms"])
            self.assertEqual(row["ms"], row["f4_ms"]+row["additional_ms"])
            self.assertEqual(row["load_ms"], f4["load_ms"])
            self.assertEqual(row["attempted"], key == "10")
            self.assertEqual(set(row["controls"]), set(replay._CHECKS))
            for c in row["controls"].values():
                self.assertEqual(c["estimate"], _estimate(f4))
                self.assertFalse(c["changed_vs_base"])
            if key != "10":
                self.assertEqual(_estimate(row), _estimate(f4))
                self.assertEqual(row["selected"], "F4")
            else:
                self.assertEqual(row["selected"], "F17C", row["contour_proof"]["decision"])
                self.assertEqual(row["source"], "lidar")
                self.assertGreaterEqual(row["support"], 5)
                scan = sensors.read_observation(self.sensor/key)[1][-1]
                point = scan.points_enu[row["contour_proof"]["selected_row"]]
                np.testing.assert_array_equal(point, row["surface_enu"])

    def test_frozen_inventory_and_resealed_output_manipulation(self):
        raw_sha = self.result["raw_sha"]
        for opts in (dict(verify=True), dict(sealed_sha=raw_sha), dict(verify=True, sealed_sha="0"*64)):
            with self.assertRaises(ValueError):
                self.check(**opts)
        for path in (self.old/"21.json", self.sensor/"10"/"image.png", self.sensor/"10"/"lidar.npz",
                     self.sensor/"39"/"tile1.json", self.sensor/"21"/"depth.npz",
                     self.lateral/"10-r"/"image.png"):
            old = path.read_bytes()
            try:
                path.write_bytes(old+b" ")
                with self.assertRaises(ValueError):
                    self.check(verify=True, sealed_sha=raw_sha)
            finally:
                path.write_bytes(old)
        path = self.out/"10.json"
        original = path.read_bytes()
        try:
            doc = _read(path)
            row = doc["estimates"][0]
            row["contour_proof"]["edges"][0]["sector"] += 1
            row["proof_sha"] = _sha(replay._encode(row["contour_proof"]))
            write_json(path, doc)
            with self.assertRaisesRegex(ValueError, "changed output"):
                self.check(verify=True, sealed_sha=_stream(self.out))
        finally:
            path.write_bytes(original)

    def test_timer_controls_and_cli_fail_closed(self):
        doc = _read(self.out/"10.json")
        for mutate in (lambda r: r.update(additional_ms=-1.), lambda r: r.update(ms=0.),
                       lambda r: r["controls"].pop("stale_scan"), lambda r: r["contour_proof"].clear()):
            changed = deepcopy(doc)
            mutate(changed["estimates"][0])
            with self.assertRaises(ValueError):
                replay._stable(changed)
        out, err = io.StringIO(), io.StringIO()
        with redirect_stdout(out), redirect_stderr(err), self.assertRaises(SystemExit):
            replay.main([str(p) for p in (self.sensor, self.lateral, self.old, self.out)])
        self.assertFalse(out.getvalue())
        self.assertEqual(err.getvalue(), "blind F17C stream verification failed\n")

    def test_colour_laser_and_sweep_proofs_are_independently_checked(self):
        v, im = _scene(origin=(.14, -.05, -.5))
        value, proof = _measure(v, im)
        replay._physical(v, im, value, proof)
        for mutate in (lambda p: p.update(scan_ns=1234), lambda p: p.update(selected_row=0),
                       lambda p: p.update(laser_origin=[0., 0., 0.]),
                       lambda p: p["endpoint_check"].update(residual_m=9.),
                       lambda p: p["withheld"]["near"].append(p["selected_row"]),
                       lambda p: p["outline"]["masks"][0].update(packed_sha="0"*64),
                       lambda p: p["edges"].append(p["edges"][0]),
                       lambda p: p["edges"][0].update(rim=[2, 4]),
                       lambda p: p["edges"][0].update(beam_m=[.5, .9]),
                       lambda p: p["edges"][0].update(rows=[0, 1]),
                       lambda p: p["representatives"].pop(), lambda p: p["visible"].pop()):
            changed = deepcopy(proof)
            mutate(changed)
            with self.assertRaises(ValueError):
                replay._physical(v, im, value, changed)


if __name__ == "__main__":
    unittest.main()
