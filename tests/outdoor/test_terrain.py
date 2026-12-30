"""Geometry, provenance and isolation of the static survey. No AirSim process is started."""
from contextlib import contextmanager
import json
import math
from pathlib import Path
import tempfile
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

import numpy as np

from tools.outdoor import terrain as t


def vector(x, y, z):
    return NS(x_val=x, y_val=y, z_val=z)


class Fixture:
    def __init__(self):
        self.body = NS(position=vector(0., 0., -8.), orientation=NS(**vars(vector(0.,0.,0.)), w_val=1.))
        self.paused = False
        self.code = 0

    def simGetVehiclePose(self, **kwargs):
        return self.body

    def getSettingsString(self):
        return json.dumps(dict(PhysicsEngineName="ExternalPhysicsEngine",
                              Vehicles={t.DRONE: dict(VehicleType="SimpleFlight", Sensors={t.NAME: t.profile()})}))

    def getMultirotorState(self, **kwargs):
        return NS(timestamp=10000)

    def simPause(self, paused):
        self.paused = paused

    def simSetSegmentationObjectID(self, pattern, code, regex):
        assert regex
        self.code = code if pattern == ".*" else 5
        return True


def views(rpc, channel, kinds):
    assert rpc.paused and channel == 3
    frames = []
    for kind in kinds:
        angle = math.sqrt(.5)
        color = rpc.code*12 if kind == 5 else 125
        frames.append(NS(camera_position=rpc.body.position, time_stamp=20_000,
                         camera_orientation=NS(**vars(vector(0., -angle, 0.)), w_val=angle),
                         image_type=kind, pixels_as_float=kind == 1, height=512, width=512,
                         image_data_float=np.full((512, 512), 8., np.float32),
                         image_data_uint8=np.full((512,512,3), color, np.uint8).tobytes()))
    return frames


@contextmanager
def engine(folder, exe=None):
    (folder/"settings.json").write_text("{}")
    (folder/"processes.jsonl").write_text("{}")
    yield NS(px4=False, ego=False, check=lambda: None)


class Terrain(unittest.TestCase):
    def test_plan_extent_and_inputs(self):
        first, full = t.plan(), t.plan("survey")
        self.assertEqual((len(first["stations"]), len(full["stations"])), (9, 80))
        self.assertEqual(first["stations"][0]["enu"], [200., -80., 44.])
        self.assertEqual(full["bounds"], [-80., -260., 320., 60.])
        for case in (dict(enu=[0.,1.,math.nan]), dict(yaw_enu="west"), dict(actor="object"),
                     dict(channels=[0,0]), dict(channels=[True])):
            row = dict(enu=[0.,0.,7.], yaw_enu=1., channels=[3])
            row.update(case)
            with self.assertRaises(ValueError):
                t.plan(stations=[row])

    def test_planar_depth_uses_ray_and_measured_optical_origin(self):
        meta = dict(camera_enu=[1.,4.,5.], axes_enu=[[0.,0.,1.],[-1.,0.,0.],[0.,-1.,0.]])
        result = t.project([2.,4.], meta, [255.5,383.5], [255.5,319.5])
        np.testing.assert_allclose(result, [[3.,4.,5.],[5.,2.,4.]])
        valid = t.stable_pixels(np.array([2.,np.nan,.1,2046.,5.]), np.array([2.,0.,.1,2046.,6.]))
        np.testing.assert_array_equal(valid, [True,False,False,False,False])

    def test_fixture_provenance_coverage_and_replay(self):
        rpc = Fixture()
        def scans(*args, **kwargs):
            pose = [[0.,0.,-7.92],[0.,0.,0.,1.]]
            return [(15_000, np.asarray([[1.,0.,-2.],[0.,-2.,-1.]], np.float32), pose)], {}
        def palette(rpc, ch, path):
            (path/"palette.npz").write_bytes(b"measured palette")
            rpc.code = 5
            return {"5": [60,60,60]}
        with tempfile.TemporaryDirectory() as name, patch.object(t, "fixture", engine), \
                patch.object(t, "connect", return_value=rpc), patch.object(t, "views", views), \
                patch.object(t, "scan_window", scans), patch.object(t, "palette", palette), \
                patch.object(t, "place", return_value=([0.,0.,-8.],0.)):
            root = Path(name)
            spec = t.plan(stations=[dict(enu=[0.,0.,8.], yaw_enu=math.pi/2, channels=[3])])
            t.collect(root, spec)
            self.assertFalse(rpc.paused)
            t.collect(root, spec)
            self.assertEqual(len((root/"capture.jsonl").read_bytes().splitlines()), 1)
            report = t.rebuild(root)
            self.assertEqual(report["captured"], 1)
            self.assertEqual(report["aligned_scans"], 1)
            self.assertEqual(report["surface_z_p05_50_95"], [0.,0.,0.])
            self.assertGreater(report["classes"]["tree"], 500)
            with np.load(root/"atlas.npz") as atlas:
                self.assertEqual(atlas["surface_z"][50,50], 0.)
                self.assertTrue(np.isnan(atlas["surface_z"][0,0]))
                self.assertAlmostEqual(atlas["laser_top_z"][52,50], 5.92, places=5)
                self.assertAlmostEqual(atlas["laser_top_z"][50,54], 6.92, places=5)
                self.assertTrue(np.isnan(atlas["laser_top_z"][50,50]))
            changed = dict(spec, resolution=.25)
            with self.assertRaisesRegex(ValueError, "plan changed"):
                t.collect(root, changed)
            indexed, _ = t.verified(root, spec)
            (indexed["0000"][0]/"c3.npz").write_bytes(b"changed")
            with self.assertRaisesRegex(ValueError, "digest mismatch"):
                t.verified(root, spec)

    def test_pose_write_only_on_an_isolated_stationary_fixture(self):
        rpc = Fixture()
        rpc.getSettingsString = lambda: json.dumps(dict(PhysicsEngineName="ExternalPhysicsEngine",
            Vehicles={t.DRONE: dict(VehicleType="PX4Multirotor", Sensors={t.NAME: t.profile()})}))
        with tempfile.TemporaryDirectory() as name, patch.object(t, "fixture", engine), \
                patch.object(t, "connect", return_value=rpc), patch.object(t, "place") as place:
            with self.assertRaisesRegex(RuntimeError, "isolated stationary"):
                t.collect(Path(name), t.plan())
            place.assert_not_called()

    def test_exposure_release_on_error(self):
        rpc = Fixture()
        with patch.object(t, "views", side_effect=RuntimeError("render")):
            with self.assertRaisesRegex(RuntimeError, "render"):
                t.palette(rpc, 3, None)
        self.assertFalse(rpc.paused)


if __name__ == "__main__":
    unittest.main()
