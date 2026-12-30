"""Analytic terrain and occlusion fixtures. No captured scene or task identities."""
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np

from tools.outdoor import corridors as c, terrain


def surface(z=-.6):
    data = {k: np.full((200,200), z, np.float32) for k in ("surface_z", "lower_z", "laser_top_z")}
    data.update(origin_xy=np.array([-10.,-10.]), resolution=np.array(.1), classes=np.zeros((200,200),np.uint8),
                down_views=np.ones((200,200),np.uint8)*2, laser_views=np.ones((200,200),np.uint8))
    return data


class Geometry(unittest.TestCase):
    def test_tiles_and_stations(self):
        coarse = surface()
        rows = c.tiles(coarse, 10., 10.)
        self.assertEqual(len(rows), 4)
        self.assertAlmostEqual(rows[0]["coverage"], 1.)
        spec = terrain.plan(stations=c.stations([-7.,-7.,7.,7.], 3., 5., coarse))
        self.assertEqual(len(spec["stations"]), 16)
        self.assertEqual(spec["stations"][0]["enu"][2], 4.25)
        coarse["surface_z"][:] = 14.
        with self.assertRaises(ValueError):
            c.stations([-7.,-7.,7.,7.], 3., coarse=coarse)
        self.assertTrue(c.stations([-7.,-7.,7.,7.], 3., coarse=coarse, canopy=True))

    def test_spawn_rejects_water_roof_tilt_unknown_and_missing_laser(self):
        for key in ("water", "water_depth", "roof", "slope", "gap", "laser", "occlusion"):
            data = surface()
            self.assertAlmostEqual(c.plane_fit(data, [0.,0.], 3.)["agl_m"], 3.6, places=6)
            if key == "water":
                data["classes"][100,100] = c.WATER
            if key == "water_depth":
                data = surface(-3.44)
            if key == "roof":
                data = surface(1.)
            if key == "slope":
                data["surface_z"] += .3*(np.arange(200)-100)*.1
                data["lower_z"] = data["laser_top_z"] = data["surface_z"]
            if key == "gap":
                data["surface_z"][100,100] = np.nan
            if key == "laser":
                data["laser_top_z"][:] = np.nan
            if key == "occlusion":
                data["laser_top_z"][100,100] = 2.
            self.assertIsNone(c.plane_fit(data, [0.,0.], 3.), key)

    def test_missing_and_occluded_depth_do_not_clear_space(self):
        s = c.Slice([-2.,-2.,8.,2.], 3.)
        depth = np.full((512,512), 3., np.float32)
        ok = np.ones_like(depth, bool)
        meta = dict(camera_enu=[0.,0.,3.], axes_enu=[[0.,0.,1.],[-1.,0.,0.],[0.,-1.,0.]])
        free = np.zeros_like(s.all_depth)
        s.observe(depth, ok, meta, free)
        self.assertTrue(free[c.MID,20,40])
        self.assertFalse(free[c.MID,20,55])
        self.assertFalse(free[c.MID,20,15])
        free[:] = False
        ok[:,200:300] = False
        s.observe(depth, ok, meta, free)
        self.assertFalse(free[c.MID,20,40])

    def test_witness_requires_actual_depth_stereo_laser_and_same_height(self):
        s = c.Slice([0.,0.,4.,4.], 3.)
        s.seen[:] = 2
        s.hits[:,20,20] = 2
        s.trees[20,20] = 2
        s.laser[:,20,20] = 1
        self.assertFalse(s.materialize()["center"].any())
        s.all_depth[:,20,20] = True
        s.laser[c.MID,20,20] = 0
        self.assertFalse(s.materialize()["trunk"].any())
        s.laser[c.MID,20,20] = 1
        s.hits[c.MID,20,20] = 1
        self.assertFalse(s.materialize()["center"].any())
        s.hits[c.MID,20,20] = 2
        layers = s.materialize()
        self.assertTrue(layers["trunk"][20,20])
        self.assertFalse(layers["clear"][20,20])
        self.assertLess(layers["clearance"][20,24], .4)
        self.assertLess(layers["clearance"][1,30], .2)

    def test_real_projection_conventions_and_single_baseline(self):
        s = c.Slice([-3,-3,3,3], 3.)
        with TemporaryDirectory() as name:
            root = Path(name)
            rec = dict(station=dict(enu=[0.,0.,4.25]), cameras=[], laser=[])
            np.savez_compressed(root/"laser.npz")
            s.station(root, rec)
            with self.assertRaisesRegex(ValueError, "baseline"):
                s.station(root, rec)
        volume = np.zeros_like(s.all_depth)
        s.bin(np.array([[0.,.1,3.],[-10.,2.,3.],[0.,0.,4.]]), volume)
        self.assertEqual(volume.sum(), 1)
        self.assertTrue(volume[c.MID,31,30])


if __name__ == "__main__":
    unittest.main()
