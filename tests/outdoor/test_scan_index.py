"""Synthetic static packets through the real exposure writer. No RPC, models or study data."""
from contextlib import redirect_stdout
import io
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace as Record
import unittest
from unittest.mock import Mock, patch
from zipfile import ZipFile

import numpy as np

from navigation_core.storage import write_json
from tools.outdoor import acquire, active, f6, f6_score, infer, revisit, sensors


T = 5_000_000_000
KEY = "1234567890abcdef"


def exposure(root, stamps):
    """Stub only the AirSim endpoints. Keep capture filtering, transforms, serialization and hashes."""
    origin = Record(x_val=0., y_val=0., z_val=0.)
    rotation = Record(x_val=0., y_val=0., z_val=0., w_val=1.)
    pose = Record(position=origin, orientation=rotation)
    state = Record(timestamp=T-2_000_000_000, kinematics_estimated=pose)
    row = dict(id=KEY, channel=0, actor="synthetic", query="sample", ned=[0., 0., 0.],
               yaw=0., anchor=[0., 0., 0.])
    rpc = Mock()
    rpc.simGetVehiclePose.return_value = rpc.simGetObjectPose.return_value = pose
    rpc.simSetSegmentationObjectID.return_value = True
    rpc.getMultirotorState.return_value = Record(timestamp=T+100, kinematics_estimated=pose)
    raw = np.zeros((512, 512, 3), np.uint8).tobytes()

    def views(client, channel, kinds=(0, 2, 1, 5)):
        def frame(k):
            size = 256 if k == 2 else 512
            return Record(width=size, height=size, time_stamp=T, pixels_as_float=k in (1, 2),
                          camera_position=origin, camera_orientation=rotation, image_data_uint8=raw,
                          image_data_float=np.full((size, size), 5., np.float32))
        return [frame(k) for k in kinds]

    scans = [(t, acquire.points_flu([3.+i, 0., 0., 4., 1., .5]), acquire.show(pose))
             for i, t in enumerate(stamps)]
    with patch.object(acquire, "views", views):
        stored = acquire.exposure(rpc, row, root, 1, state, *acquire.estimated(state), scans,
                                  dict(repeated=3, out_of_order_or_before_fixture=1))
    write_json(root/"plan.json", [row])
    # Production logs are written on Linux, including the relative hash keys.
    stored["hashes"] = {Path(k).as_posix(): v for k, v in stored["hashes"].items()}
    (root/"capture.jsonl").write_text(json.dumps(dict(stored, elapsed_s=.74))+"\n")
    return root/"sensor"/KEY


class ScanIndex(unittest.TestCase):
    def setUp(self):
        scratch = tempfile.TemporaryDirectory()
        self.addCleanup(scratch.cleanup)
        self.root = Path(scratch.name)

    def test_filter_and_bind_zero_through_five_real_members(self):
        for n in range(6):
            with self.subTest(n=n):
                root = self.root/str(n)
                stamps = [T-1_000_000_000+i*180_000_000 for i in range(n)]
                # Earlier and future stamps are retained only in the capture diagnostics.
                folder = exposure(root, ([T-1_000_000_001] if n<4 else [])+stamps+([T+1] if n<5 else []))
                meta, cam, scans, proof = f6._observation(folder)
                self.assertEqual(cam.stamp_ns, T)
                self.assertEqual([s.stamp_ns for s in scans], stamps)
                self.assertEqual(meta["point_counts"], [2]*n)
                self.assertEqual(meta["after_exposure"], int(n<5))
                self.assertEqual(meta["drops"]["repeated"], 3)
                self.assertEqual(proof["latest_ns"], stamps[-1] if stamps else None)
                self.assertTrue(all(s.points_enu.shape == (2, 3) for s in scans))
                with np.load(folder/"lidar.npz", allow_pickle=False) as data:
                    self.assertEqual(data.files, ["s%d"%k for k in range(n)])
                hashes, _ = f6_score._captures(root, {KEY})
                self.assertEqual(proof["lidar_sha"], hashes[KEY]["sensor/"+KEY+"/lidar.npz"])

    def test_admissible_empty_scan_keeps_r3_request_and_its_one_opportunity(self):
        folder = exposure(self.root, [])
        write_json(folder/"detector.json", dict(query="sample", box=[430., 430., 570., 570.],
                   status="ok", ledger_id="mock", digest="f"*64, elapsed_s=.1, cost_cny=.001))
        base, asks, results = self.root/"r3", self.root/"asks", self.root/"decisions"
        with redirect_stdout(io.StringIO()):
            infer.run(folder.parent, base, ["R3"])
            active.process(folder.parent, base, "R3", asks)
            active.process(folder.parent, base, "R3", asks, self.root/"missing", results)
        prediction, sha = f6._prediction(base, folder, sensors.read_observation(folder)[0], "detector.json", "R3")
        self.assertEqual(prediction["nscans"], 0)
        for field in ("age_ms", "surface_enu", "range_m"):
            self.assertIsNone(prediction[field])
        meta, cam, scans, _ = f6._observation(folder)
        action, proof = f6._ask(Record(asks=asks), KEY, meta, cam, scans, prediction, sha)
        self.assertEqual((action["why"], proof["trigger"]), ("range_rejected", True))
        self.assertEqual([r["id"] for r in revisit.itinerary(self.root, asks)], [KEY])
        chosen = f6._load(results/(KEY+".json"))
        self.assertTrue(chosen["second_look"])
        self.assertFalse(chosen["use_second"])
        self.assertIsNone(chosen["range_m"])
        self.assertEqual(chosen["nscans"], 0)

    def test_empty_archive_does_not_excuse_a_changed_or_missing_packet(self):
        folder = exposure(self.root, [T])
        asset = folder/"lidar.npz"
        np.savez_compressed(asset)
        with self.assertRaisesRegex(ValueError, "scan index mismatch"):
            sensors.read_observation(folder)
        meta = f6._load(folder/"sensor.json")
        write_json(folder/"sensor.json", dict(meta, scans_ns=[], point_counts=[]))
        self.assertEqual(sensors.read_observation(folder)[1], ())
        with self.assertRaisesRegex(ValueError, "capture evidence changed"):
            f6_score._captures(self.root, {KEY})
        asset.unlink()
        with self.assertRaises(FileNotFoundError):
            sensors.read_observation(folder)

    def test_bad_indices_types_and_shapes_do_not_become_empty_observations(self):
        folder = exposure(self.root, [])
        index, asset = folder/"sensor.json", folder/"lidar.npz"
        meta = f6._load(index)
        for attr in ("point_counts", "scans_ns"):
            write_json(index, {k: v for k, v in meta.items() if k != attr})
            with self.assertRaises(ValueError):
                sensors.read_observation(folder)
        for stamps, counts in (([], [0]), ([T], []), ([], ""), ({}, []), ([T], [True]),
                               ([T], [1.]), ([float(T)], [1]), ([T], [-1]), ([T+1], [1]),
                               ([meta["first_ns"]], [1]), ([T, T], [1, 1])):
            with self.subTest(stamps=stamps, counts=counts):
                write_json(index, dict(meta, scans_ns=stamps, point_counts=counts))
                np.savez_compressed(asset, **{"s%d"%k: np.ones((1, 3)) for k in range(len(stamps))})
                with self.assertRaises(ValueError):
                    sensors.read_observation(folder)
        write_json(index, dict(meta, scans_ns=[T], point_counts=[1]))
        for payload in (dict(s1=np.ones((1, 3))), dict(s0=np.ones((1, 1))),
                        dict(s0=np.ones((1, 3), bool)), dict(s0=np.ones((2, 3))),
                        dict(s0=np.full((1, 3), np.nan)), dict(s0=np.ones((1, 3)), extra=[])):
            np.savez_compressed(asset, **payload)
            with self.assertRaises(ValueError):
                sensors.read_observation(folder)
        # Legacy generated fixtures may contain a dated zero-row member. Do not recode it as no scan.
        write_json(index, dict(meta, scans_ns=[T], point_counts=[0]))
        np.savez_compressed(asset, s0=np.empty((0, 3), np.float32))
        _, scans = sensors.read_observation(folder)
        self.assertEqual([(s.stamp_ns, s.points_enu.shape) for s in scans], [(T, (0, 3))])


def no_scans(folder, meta):
    meta.update(scans_ns=[], point_counts=[])
    write_json(folder/"sensor.json", meta)
    np.savez_compressed(folder/"lidar.npz")
    return meta


class FrozenScans(unittest.TestCase):
    def test_second_calls_and_f6_bind_an_empty_followup(self):
        from tests.outdoor import test_f6
        from tools.outdoor import second_calls

        fx = test_f6.Integration()
        fx.setUp()
        self.addCleanup(fx.doCleanups)
        no_scans(fx.second, f6._load(fx.second/"sensor.json"))
        plan = second_calls.freeze(fx.env, 1, fx.h.roster(), fx.h.wallet)
        self.assertEqual(plan["report"]["stored"], 1)
        self.assertIsNone(plan["rows"][0]["second"]["latest_ns"])
        pin = fx.run_pipeline()["manifest_sha"]
        result = fx.run_pipeline(execute=True, manifest_sha=pin)
        self.assertEqual(result, fx.run_pipeline(verify=True, manifest_sha=pin))
        pair = f6._load(fx.work/"decisions"/(fx.key+".json"))["branches"]
        self.assertEqual(pair["Q2"]["evidence"]["rejection"], "invalid_reobservation")
        self.assertIsNone(pair["Q2"]["final"]["range_m"])
        self.assertEqual(pair["Q6"]["final"]["range_m"], pair["Q6"]["baseline"]["range_m"])
        (fx.second/"sensor.json").unlink()
        with self.assertRaisesRegex(ValueError, "second exposures"):
            second_calls.freeze(fx.env, 1, fx.h.roster(), fx.h.wallet)

    def test_f8_retains_empty_visits_but_refuses_archive_replacement_and_missing_site(self):
        from tests.outdoor import test_f6, test_f8

        original = test_f6._meta

        def empty(folder, *args):
            return no_scans(folder, original(folder, *args))

        fx = test_f8.Replay()
        self.addCleanup(fx.doCleanups)
        with patch.object(test_f6, "_meta", empty):
            fx.setUp()
        result = fx.execute()
        pin = result["manifest_sha"]
        self.assertEqual(result, fx.replay(verify=True, manifest_sha=pin))
        self.assertEqual(fx.score(result)["N"], 1)
        self.assertEqual(result["branches"]["union"]["requested"], 1)
        for tag in test_f8.f8.TAGS:
            self.assertEqual(result["branches"][tag]["used"], 0)
        self.assertEqual(fx.h.wallet.status(), fx.before)
        self.assertFalse(fx.h.calls)
        with ZipFile(fx.later/"lidar.npz", "a") as packet:
            packet.comment = b"same empty index, different bytes"
        self.assertEqual(sensors.read_observation(fx.later)[1], ())
        with self.assertRaisesRegex(ValueError, "frozen record changed"):
            fx.replay(verify=True, manifest_sha=pin)
        (fx.later/"sensor.json").unlink()
        with self.assertRaisesRegex(ValueError, "second station roster"):
            fx.replay(verify=True, manifest_sha=pin)
