"""Offline development seal, paired provenance, and replay using generated packets."""
from contextlib import redirect_stdout
from hashlib import sha256
import io
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from navigation_core.outdoor import dense
from navigation_core.outdoor.contracts import Estimate
from navigation_core.storage import write_json
from tests.outdoor.test_range_contrast_blind import _sides, _stream
from tests.outdoor.test_single_replay import _make
from tests.outdoor.test_triview import EMPTY, _synthetic
from tools.outdoor import consensus, infer, sensors, triview_replay as replay


def _rgb(path, image):
    data = cv2.imencode(path.suffix, image)[1].tobytes()
    path.write_bytes(data)
    return sha256(data).hexdigest()


def _fixture(folder, lateral, kind):
    _make(folder, "missing")
    meta = replay._read(folder/"sensor.json")
    meta["point_counts"] = [1]*5
    write_json(folder/"sensor.json", meta)
    np.savez(folder/"lidar.npz", **{"s%d"%j: np.array([[-1., 0., 0.]], np.float32) for j in range(5)})
    np.savez(folder/"depth.npz", perspective=np.full((256, 256), 47., np.float32))
    v, im, sides = _synthetic(40., size=512, half=15., background=8.)
    _rgb(folder/"image.png", im)
    _rgb(folder/"rgb.jpg", im)
    _sides(folder, lateral)
    for suffix, (side, bgr) in zip(("-l", "-r"), sides):
        d = lateral/(folder.name+suffix)
        info = replay._read(d/"side.json")
        info["png_sha"] = _rgb(d/"image.png", bgr)
        write_json(d/"side.json", info)
    for i, name in enumerate(consensus.ORDER):
        path = folder/name
        box = v.box if i < 2 and kind != "empty" else None
        row = replay._read(path)
        row.update(box=box, status="ok" if box is not None else "not_found")
        write_json(path, row)
    write_json(folder/"consensus.json", consensus.aggregate(folder))


class Replay(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        home = Path(temp.name)
        self.central, self.lateral = home/"primary"/"sensor", home/"side"/"sensor"
        self.old, self.out = home/"before", home/"trio"
        for name, kind in (("39", "empty"), ("21", "hit"), ("10", "try")):
            _fixture(self.central/name, self.lateral, kind)
        def prior(view, _image, _others):
            # Test-only stand-in for frozen historical rows, independent of the
            # geometry under test. Each mode is evaluated once on the same input.
            prior.calls += 1
            if prior.calls <= 2:
                return EMPTY
            pos = view.camera.origin+view.camera.optical_to_enu[:, 2]*4.1
            return Estimate(pos, None, "lidar", .75, 17)
        prior.calls = 0
        with redirect_stdout(io.StringIO()), patch.object(dense, "estimate", side_effect=prior):
            infer.run(self.central, self.old, ["F4", "F4N"], negative=True,
                      receipt="consensus.json", lateral=self.lateral)
        folders = sorted(self.central.iterdir())
        listing, sides = sha256(), sha256()
        for folder in folders:
            listing.update(f"{replay._sha((folder/'consensus.json').read_bytes())}  sensor/{folder.name}/consensus.json\n".encode())
        for path in sorted(self.lateral.glob("*/side.json")):
            sides.update(path.read_bytes())
        self.pins = dict(_COUNT=3, _SENSOR=replay.sensor_manifest(folders), _Q2=listing.hexdigest(),
                         _SIDE_STREAM=sides.hexdigest(), _F4_STREAM=_stream(self.old))

    def check(self, **kwargs):
        with patch.multiple(replay, **self.pins), \
             patch.object(sensors, "native_depth", side_effect=AssertionError("no depth decoder")), \
             patch.object(infer, "infer", side_effect=AssertionError("no new F4")):
            return replay.run(self.central, self.lateral, self.old, self.out, **kwargs)

    def test_production_and_verify(self):
        self.assertEqual(replay._COUNT, 228)
        self.assertEqual(replay._F4_STREAM, "533d79cfe85f930e6d4b6d34bd8bfa70a7a0ead2b7abdae7bf72172e606daf46")
        self.assertTrue(all(len(v) == 64 for v in (replay._SIDE_STREAM, replay._Q2, replay._SENSOR)))
        with self.assertRaises(ValueError):
            replay.run(self.central, self.lateral, self.old, self.out)
        result = self.check()
        self.assertEqual(result["count"], 3)
        self.assertEqual(result["totals"]["F4"], 1)
        self.assertEqual(result["totals"]["box"], 2)
        self.assertEqual(result["totals"]["F15T_added"], 1)
        self.assertEqual(result["totals"]["F15"], 2)
        self.assertEqual(result["modes"], ["F15T", "F15C", "F15"])
        self.assertEqual(self.check(verify=True, sealed_sha=result["raw_sha"]), result)
        self.assertEqual(result, self.check())
        for name in ("21", "39", "10"):
            before = replay._read(self.old/(name+".json"))
            after = replay._read(self.out/(name+".json"))
            self.assertEqual(after["identity"], before["identity"])
            base = before["estimates"][0]
            for row in after["estimates"]:
                self.assertEqual(row["box"], base["box"])
                self.assertEqual(row["side_inputs"], base["side_inputs"])
                self.assertEqual(row["base_estimate"], replay._estimate(base))
                self.assertEqual(row["model_cny"], base["model_cny"])
                if name != "10":
                    self.assertEqual(replay._estimate(row), replay._estimate(base))
                    self.assertEqual(row["range_m"], base["range_m"])
                else:
                    self.assertAlmostEqual(row["range_m"], .64*256./40., delta=.05)
                    self.assertEqual(row["evidence"]["decision"], "F15T")

    def test_byte_changes_in_each_input_family(self):
        for path in (self.central/"10"/"depth.npz", self.central/"21"/"rgb.jpg",
                     self.central/"10"/"tile3.json", self.central/"39"/"consensus.json",
                     self.lateral/"39-l"/"image.png", self.lateral/"21-r"/"side.json",
                     self.central/"21"/"lidar.npz", self.old/"10.json"):
            old = path.read_bytes()
            path.write_bytes(old+b" ")
            with self.assertRaises(ValueError, msg=path.name):
                self.check()
            path.write_bytes(old)
            self.assertFalse(self.out.exists())

    def test_resealed_exposure_or_base_is_still_checked(self):
        path = self.old/"10.json"
        for mutate in (lambda row: row["side_inputs"][0].update(stamp_ns=45),
                       lambda row: row.update(box=None), lambda row: row.update(ledger_id=[9])):
            old = path.read_bytes()
            record = replay._read(path)
            mutate(record["estimates"][0])
            write_json(path, record)
            self.pins["_F4_STREAM"] = _stream(self.old)
            with self.assertRaises(ValueError):
                self.check()
            path.write_bytes(old)
        self.assertFalse(self.out.exists())

    def test_output_mutation_never_accepted_as_cache(self):
        self.check()
        with self.assertRaisesRegex(ValueError, "seal"):
            self.check(verify=True, sealed_sha="0"*64)
        path = self.out/"10.json"
        for mutate in (lambda row: row.update(range_m=2.),
                       lambda row: row.update(ms=-1.),
                       lambda row: row["evidence"]["F15T"]["selected"].update(pixel=[2, 2])):
            orig = path.read_bytes()
            value = replay._read(path)
            mutate(value["estimates"][0])
            write_json(path, value)
            with self.assertRaises(ValueError):
                self.check(verify=True)
            path.write_bytes(orig)


if __name__ == "__main__":
    unittest.main()
