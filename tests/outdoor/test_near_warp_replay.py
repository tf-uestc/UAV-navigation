"""F16 blind archival tests on generated image, scan and receipt bytes only."""
from contextlib import redirect_stderr, redirect_stdout
from copy import deepcopy
from dataclasses import replace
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
from tests.outdoor.test_near_warp import _capture, _measure, _returns
from tests.outdoor.test_triview import EMPTY
from tests.outdoor.test_triview_replay import _fixture, _rgb, _stream
from tools.outdoor import consensus, infer, near_warp_replay as replay, sensors
from tools.outdoor.single_replay import _CONTROLS, _estimate, _read, _sha


def _prepare(folder, lateral):
    view, image, sides, native = _capture(half=28., shift=52.)
    _rgb(folder/"rgb.jpg", image)
    exposure = _rgb(folder/"image.png", image)
    np.savez(folder/"depth.npz", perspective=native.depth_m)
    for suffix, (_, im) in zip(("-l", "-r"), sides):
        side = lateral/(folder.name+suffix)
        data = _read(side/"side.json")
        data.update(exposure_sha=exposure, png_sha=_rgb(side/"image.png", im))
        write_json(side/"side.json", data)
    for name in consensus.ORDER[:2]:
        record = _read(folder/name)
        write_json(folder/name, dict(record, box=view.box))
    write_json(folder/"consensus.json", consensus.aggregate(folder))


class Archive(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        temp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(temp.cleanup)
        home = Path(temp.name)
        cls.central, cls.lateral = home/"central"/"sensor", home/"lateral"/"sensor"
        cls.old, cls.out = home/"previous", home/"result"
        for k, case in (("39", "empty"), ("21", "hit"), ("10", "try")):
            _fixture(cls.central/k, cls.lateral, case)
        _prepare(cls.central/"10", cls.lateral)
        cam, _ = sensors.read_observation(cls.central/"21")
        hit = Estimate(cam.origin+cam.optical_to_enu[:, 2]*4.1, None, "lidar", .8, 15)
        with redirect_stdout(io.StringIO()), patch.object(dense, "estimate", side_effect=[EMPTY, EMPTY, hit, hit]):
            infer.run(cls.central, cls.old, ["F4", "F4N"], negative=True, receipt="consensus.json",
                      lateral=cls.lateral)
        q2, side = sha256(), sha256()
        folders = sorted(cls.central.iterdir())
        for folder in folders:
            q2.update(f"{_sha((folder/'consensus.json').read_bytes())}  sensor/{folder.name}/consensus.json\n".encode())
        for file in sorted(cls.lateral.glob("*/side.json")):
            side.update(file.read_bytes())
        cls.pins = dict(_COUNT=3, _SENSOR=replay.frozen.sensor_manifest(folders), _Q2=q2.hexdigest(),
                        _SIDE_STREAM=side.hexdigest(), _F4_STREAM=_stream(cls.old))
        with patch.multiple(replay.frozen, **cls.pins), \
             patch.object(sensors, "native_depth", wraps=sensors.native_depth) as load:
            cls.result = replay.run(cls.central, cls.lateral, cls.old, cls.out)
            cls.originals = [call.args[0].name for call in load.call_args_list]

    def check(self, **kwargs):
        with patch.multiple(replay.frozen, **self.pins), \
             patch.object(infer, "infer", side_effect=AssertionError("must reuse F4")):
            return replay.run(self.central, self.lateral, self.old, self.out, **kwargs)

    def test_full_replay_protected_paths_and_no_early_statistics(self):
        self.assertEqual(replay.frozen._COUNT, 228)
        self.assertEqual(self.originals, ["10"])
        self.assertEqual(self.result["raw_sha"], _stream(self.out))
        self.assertEqual(set(self.result), set(_read(self.out/"settings.json")) | {"raw_sha"})
        self.assertEqual(self.result["modes"], ["F16"])
        self.assertEqual(self.check(verify=True, sealed_sha=self.result["raw_sha"]), self.result)
        for key in ("10", "21", "39"):
            old = _read(self.old/(key+".json"))
            new = _read(self.out/(key+".json"))
            self.assertEqual(old["identity"], new["identity"])
            base = old["estimates"][0]
            row, = new["estimates"]
            self.assertEqual(row["base_estimate"], _estimate(base))
            self.assertEqual(set(row["controls"]), set(_CONTROLS))
            self.assertEqual(row["f4_ms"], base["ms"])
            self.assertEqual(row["f4_load_ms"], base["load_ms"])
            self.assertEqual(row["ms"], base["ms"]+row["additional_ms"])
            self.assertEqual("depth.npz" in row["pins"], key == "10")
            for name in _CONTROLS[:5]:
                self.assertEqual(row["controls"][name]["estimate"], _estimate(base))
            self.assertEqual(row["controls"]["keep_near"]["estimate"], _estimate(row))
            self.assertEqual(row["controls"]["keep_near"]["proof_sha"], row["proof_sha"])
            if key == "10":
                self.assertEqual(row["selected"], "F16")
                self.assertEqual(row["source"], "near_depth")
                self.assertTrue(row["attempted"])
                self.assertIn(row["near_proof"]["native_pixel"][0]+256*row["near_proof"]["native_pixel"][1],
                              row["near_proof"]["joint"])
            else:
                self.assertEqual(_estimate(row), _estimate(base))
                self.assertFalse(row["attempted"])
                self.assertTrue(all(c["estimate"] == _estimate(base) for c in row["controls"].values()))

    def test_changed_seal_inputs_or_timer_fail_closed(self):
        for opts in (dict(verify=True), dict(sealed_sha=self.result["raw_sha"]),
                     dict(verify=True, sealed_sha="0"*64)):
            with self.assertRaises(ValueError):
                self.check(**opts)
        for path in (self.old/"10.json", self.central/"10"/"depth.npz", self.central/"39"/"consensus.json",
                     self.central/"21"/"lidar.npz", self.lateral/"10-r"/"image.png"):
            before = path.read_bytes()
            try:
                path.write_bytes(before+b" ")
                with self.assertRaises(ValueError):
                    self.check(verify=True, sealed_sha=self.result["raw_sha"])
            finally:
                path.write_bytes(before)
        row = _read(self.out/"10.json")
        for mutate in (lambda r: r.update(additional_ms=-1.), lambda r: r.update(ms=0.),
                       lambda r: r["near_proof"].update(native_pixel=[2, 3]),
                       lambda r: r["controls"].pop("shift_local")):
            changed = deepcopy(row)
            mutate(changed["estimates"][0])
            with self.assertRaises(ValueError):
                replay._stable(changed)

    def test_resealed_invented_pixel_fails_even_with_updated_hash(self):
        path = self.out/"10.json"
        raw = path.read_bytes()
        try:
            doc = _read(path)
            row = doc["estimates"][0]
            row["near_proof"]["native_pixel"] = [80, 80]
            row["proof_sha"] = _sha(replay._encode(row["near_proof"]))
            row["controls"]["keep_near"]["proof_sha"] = row["proof_sha"]
            write_json(path, doc)
            with self.assertRaisesRegex(ValueError, "changed output"):
                self.check(verify=True, sealed_sha=_stream(self.out))
        finally:
            path.write_bytes(raw)

    def test_cli_hides_rejected_packet_details(self):
        stdout, stderr = io.StringIO(), io.StringIO()
        with redirect_stdout(stdout), redirect_stderr(stderr), self.assertRaises(SystemExit):
            replay.main([str(p) for p in (self.central, self.lateral, self.old, self.out)])
        self.assertFalse(stdout.getvalue())
        self.assertEqual(stderr.getvalue(), "blind F16 stream verification failed\n")


class IndependentWitness(unittest.TestCase):
    def test_controls_cannot_encode_far_input_or_select_by_it(self):
        v, _, _, packet = _capture()
        far = ~replay._mask(packet.depth_m)
        self.assertTrue(far.any())
        data = packet.depth_m.copy()
        data[far] = np.nan
        altered = replace(packet, depth_m=data)
        for name in _CONTROLS:
            p, count, shifted = replay._probe(name, v, packet)
            a, n, s = replay._probe(name, v, altered)
            self.assertEqual((count, shifted), (n, s))
            if p is not None:
                np.testing.assert_array_equal(p.depth_m, a.depth_m)

    def test_physical_verified_warp_and_real_beam_tampering(self):
        v, im, others, packet = _capture(d=225., shift=-110., half=64.)
        uv = [(x, y) for x in (117, 145, 173) for y in (210, 256, 301)]
        current = _returns(v, uv, 256.*.64/225., origin=(0., -.08, 0.))
        args = current, im, others, packet
        value, proof = _measure(args)
        replay._physical(*args, value, proof)
        for mutate in (lambda p: p["laser"]["support"][0].__setitem__(2, 999),
                       lambda p: p.update(native_pixel=[55, 84]), lambda p: p["support"].pop(),
                       lambda p: p.update(origin=[0., 0., 1.]), lambda p: p.update(direction=[0., 0., 1.]),
                       lambda p: p.update(joint_area=200.),
                       lambda p: p["windows"].__setitem__(0, p["windows"][1]),
                       lambda p: p["sides"][0]["confirmed"][0].update(at_zero=.01),
                       lambda p: p["sides"][0]["confirmed"][0].update(centre=[0., 0.]),
                       lambda p: p["sides"][0]["confirmed"][0]["forward"].update(rival=.99)):
            altered = deepcopy(proof)
            mutate(altered)
            with self.assertRaises(ValueError):
                replay._physical(*args, value, altered)


if __name__ == "__main__":
    unittest.main()
