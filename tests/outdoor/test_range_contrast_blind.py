"""Only generated sensor packets, with synthetic detector and historical F4 receipts."""
from contextlib import redirect_stderr, redirect_stdout
from hashlib import sha256
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from navigation_core.outdoor import dense
from navigation_core.outdoor.contracts import Estimate
from navigation_core.storage import write_json
from tests.outdoor.test_single_replay import _make
from tools.outdoor import infer, judge, range_contrast_replay as replay, sensors


def _sha(path):
    return sha256(path.read_bytes()).hexdigest()


def _stream(root):
    return sha256(b"".join(p.read_bytes() for p in sorted(root.glob("*.json"))
                           if p.name != "settings.json")).hexdigest()


def _sides(folder, lateral):
    when = 3_000_000_000
    cam, _ = sensors.read_observation(folder)
    for side, suffix in ((-1, "-l"), (1, "-r")):
        d = lateral/(folder.name+suffix)
        d.mkdir(parents=True)
        shift = (side*.64*cam.optical_to_enu[:, 0]).tolist()
        start = when+100*side
        image = np.full((512, 512, 3), int(folder.name)+side, np.uint8)
        (d/"image.png").write_bytes(cv2.imencode(".png", image)[1].tobytes())
        info = dict(sensor_id=folder.name, side=side, camera=0, central_sha=_sha(folder/"sensor.json"),
                    exposure_sha=_sha(folder/"image.png"), png_sha=_sha(d/"image.png"),
                    first_body_enu=shift, last_body_enu=shift, first_ns=start, time_ns=start+1,
                    last_ns=start+2, first_flu_to_enu=np.eye(3).tolist(), last_flu_to_enu=np.eye(3).tolist())
        write_json(d/"side.json", info)


class BlindReplay(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        root = Path(temp.name)
        self.sensor = root/"central"/"sensor"
        self.lateral = root/"lateral"/"sensor"
        self.single, self.four, self.out = (root/p for p in ("single", "four", "augmented"))
        for name, mode in (("91", "missing"), ("11", "laser")):
            folder = self.sensor/name
            _make(folder, mode)
            meta = replay._read(folder/"sensor.json")
            if mode == "missing":
                meta.update(scans_ns=[], point_counts=[])
                write_json(folder/"sensor.json", meta)
                np.savez(folder/"lidar.npz")
            np.savez(folder/"depth.npz", perspective=np.full((256, 256), 47., np.float32))
            frame = np.full((512, 512, 3), 33, np.uint8)
            (folder/"rgb.jpg").write_bytes(cv2.imencode(".jpg", frame)[1].tobytes())
            _sides(folder, self.lateral)
        self.options = dict(holdout="H", count=2, sweeps=5)
        listing, q2 = sha256(), sha256()
        for folder in sorted(self.sensor.iterdir()):
            for name in ("depth.npz", "image.png", "lidar.npz", "rgb.jpg", "sensor.json"):
                listing.update(f"{_sha(folder/name)}  sensor/{folder.name}/{name}\n".encode())
            q2.update(f"{_sha(folder/'consensus.json')}  sensor/{folder.name}/consensus.json\n".encode())
        self.options.update(sensor_sha=listing.hexdigest(), q2_sha=q2.hexdigest())
        with redirect_stdout(io.StringIO()):
            infer.run(self.sensor, self.single, ["F13L", "F13"], negative=True, receipt="consensus.json")
            # Frozen no-hit baseline. Side reads here use the actual calibrated packet reader.
            old = Estimate(None, None, "rgb_sgbm", 0., 0, "generated_absence")
            with patch.object(dense, "estimate", return_value=old):
                infer.run(self.sensor, self.four, ["F4", "F4N"], negative=True,
                          receipt="consensus.json", lateral=self.lateral)
        self.extra = dict(single_sha=_stream(self.single), f4=self.four, f4_sha=_stream(self.four),
                          lateral=self.lateral, secondary_sha=self.side_digest(), out=self.out)

    def side_digest(self):
        return sha256(b"".join(p.read_bytes() for p in sorted(self.lateral.glob("*/side.json")))).hexdigest()

    def check(self, options, group="H"):
        # Shrink only the inventory in these generated packets. No actual cohort is touched.
        with patch.dict(replay._BLIND_COUNTS, {group: 2}), \
             patch.object(judge, "reference", side_effect=AssertionError("labels")), \
             patch.object(judge, "score", side_effect=AssertionError("scoring")), \
             patch.object(judge, "read", side_effect=AssertionError("plan")):
            return replay.verify(self.sensor, self.single, **options)

    def test_two_pass_opaque_replay_and_fixed_d_anchors(self):
        self.assertEqual(replay._BLIND_COUNTS, {"H": 266, "J": 304})
        self.assertEqual(replay._F4_STREAM, "533d79cfe85f930e6d4b6d34bd8bfa70a7a0ead2b7abdae7bf72172e606daf46")
        self.assertEqual(replay._SIDE_STREAM, "cbec390a98b83904578dc2dae2cf63ed504a7c456ae5bdf52312e44bfc750a91")
        with self.assertRaisesRegex(ValueError, "cohort size"):
            replay.verify(self.sensor, self.single, **self.options)
        with patch.object(sensors, "stereo_observations", side_effect=AssertionError("early side input")):
            first = self.check(self.options)
            self.assertEqual(first, dict(self.options, raw_sha=_stream(self.single), plan_sha=judge.FROZEN["H"]))
            self.assertFalse(self.out.exists())
        params = dict(self.options, **self.extra)
        merged = self.check(params)
        self.assertEqual(merged, dict(first, single_sha=first["raw_sha"], f4_sha=_stream(self.four),
                                      secondary_sha=self.side_digest(), secondary_count=4,
                                      augmented_sha=_stream(self.out)))
        self.assertEqual(self.check(params), merged)
        settings = replay._read(self.out/"settings.json")
        self.assertEqual(settings["holdout"], "H")
        self.assertEqual(settings["plan_sha"], judge.FROZEN["H"])
        self.assertEqual(settings["sensor_sha"], self.options["sensor_sha"])
        self.assertEqual(settings["secondary_sha"], self.extra["secondary_sha"])
        self.assertEqual(settings["sweeps"], 5)
        for name in ("11.json", "91.json"):
            full = replay._read(self.single/name)["estimates"][1]
            row, = replay._read(self.out/name)["estimates"]
            self.assertEqual(row["selected"], "F13" if name == "11.json" else "F4")
            self.assertEqual(row["single_estimate"], replay._estimate(full))
            self.assertEqual(row["pins"], {"F13": _sha(self.single/name), "F4": _sha(self.four/name)})
        other = dict(params, holdout="J", out=self.out.parent/"separate")
        self.assertEqual(self.check(other, "J")["plan_sha"], judge.FROZEN["J"])
        with self.assertRaisesRegex(ValueError, "inconsistent"):
            self.check(dict(other, out=self.out), "J")

    def test_strict_group_pins_and_no_override_of_d(self):
        options = dict(self.options, **self.extra)
        for name in options:
            partial = {k: v for k, v in options.items() if k != name}
            if name == "q2_sha":
                partial[name] = None
            with self.assertRaises(ValueError, msg=name):
                self.check(partial)
        for k, wrong in (("count", True), ("count", 2.), ("sweeps", 5.), ("sweeps", 4),
                         ("holdout", "D"), ("holdout", "J"), ("holdout", None),
                         ("f4_sha", replay._F4_STREAM), ("secondary_sha", replay._SIDE_STREAM),
                         ("q2_sha", "00"*32), ("sensor_sha", "11"*32), ("single_sha", "22"*32),
                         ("secondary_sha", "33"*32), ("f4_sha", "44"*32)):
            with self.assertRaises(ValueError, msg=k):
                self.check(dict(options, **{k: wrong}))
        self.assertFalse(self.out.exists())

    def test_pixel_side_metadata_and_byte_level_changes(self):
        options = dict(self.options, **self.extra)
        for path in (self.single/"11.json", self.four/"91.json", self.lateral/"91-l"/"image.png",
                     self.lateral/"11-r"/"side.json", self.sensor/"91"/"depth.npz",
                     self.sensor/"91"/"rgb.jpg", self.sensor/"11"/"consensus.json",
                     self.sensor/"11"/"tile2.json", self.sensor/"11"/"lidar.npz"):
            before = path.read_bytes()
            path.write_bytes(before+b" ")
            with self.assertRaises(ValueError, msg=path.name):
                self.check(options)
            path.write_bytes(before)
        (self.lateral/"extra").mkdir()
        with self.assertRaisesRegex(ValueError, "roster"):
            self.check(options)
        self.assertFalse(self.out.exists())

    def test_internally_inconsistent_resealed_side_and_f4(self):
        options = dict(self.options, **self.extra)
        doc = self.four/"11.json"
        data = replay._read(doc)
        for row in data["estimates"]:
            row["side_inputs"][1]["stamp_ns"] += 1
        write_json(doc, data)
        with self.assertRaisesRegex(ValueError, "exposure proof"):
            self.check(dict(options, f4_sha=_stream(self.four)))
        lateral = self.lateral/"11-l"/"side.json"
        info = replay._read(lateral)
        info["exposure_sha"] = "8"*64
        write_json(lateral, info)
        settings = self.four/"settings.json"
        write_json(settings, dict(replay._read(settings), secondary_sha=self.side_digest()))
        with self.assertRaisesRegex(ValueError, "secondary observations"):
            self.check(dict(options, f4_sha=_stream(self.four), secondary_sha=self.side_digest()))
        self.assertFalse(self.out.exists())

    def test_mutation_during_merge_stops_publication_and_cli_is_blind(self):
        options = dict(self.options, **self.extra)
        original = replay._merge
        path = self.single/"11.json"
        def mutate(*args):
            result = original(*args)
            path.write_bytes(path.read_bytes()+b" ")
            return result
        with patch.object(replay, "_merge", side_effect=mutate), self.assertRaises(ValueError):
            self.check(options)
        self.assertFalse(self.out.exists())
        argv = [str(self.sensor), str(self.single)]
        for key, value in self.options.items():
            argv.extend(["--"+key.replace("_", "-"), str(value)])
        stdout, stderr = io.StringIO(), io.StringIO()
        with patch.dict(replay._BLIND_COUNTS, {"H": 2}), redirect_stdout(stdout), redirect_stderr(stderr):
            replay.main(argv)
            with self.assertRaises(SystemExit):
                replay.main(argv+["--q2-sha", "1"*64])
        self.assertEqual(set(json.loads(stdout.getvalue())), set(self.options) | {"plan_sha", "raw_sha"})
        self.assertEqual(stderr.getvalue(), "blind verification failed\n")


if __name__ == "__main__":
    unittest.main()
