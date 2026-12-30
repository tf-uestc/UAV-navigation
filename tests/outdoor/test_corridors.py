"""Analytic terrain and occlusion fixtures. No captured scene or task identities."""
from pathlib import Path
from tempfile import TemporaryDirectory
import math
import unittest

import numpy as np

from tools.outdoor import corridors as c, terrain


def surface(z=-.6):
    data = {k: np.full((200,200), z, np.float32) for k in ("surface_z", "lower_z", "laser_top_z")}
    data.update(origin_xy=np.array([-10.,-10.]), resolution=np.array(.1), classes=np.zeros((200,200),np.uint8),
                down_views=np.ones((200,200),np.uint8)*2, laser_views=np.ones((200,200),np.uint8))
    return data


def site(blocks=(), semantic=False):
    data = surface()
    s = c.Slice([-10.,-10.,10.,10.], 3.2)
    s.seen[:] = 2
    for e, n, radius in blocks:
        x, y = np.rint((np.array([e,n])-s.origin)/c.GRID).astype(int)
        pad = round(radius/c.GRID)
        region = np.s_[:,y-pad:y+pad,x-pad:x+pad]
        s.hits[region] = 2
        s.laser[region] = 1
        s.all_depth[region] = s.all_laser[region] = True
        if semantic:
            s.trees[region[1:]] = 2
    return c.Patch(data, s.materialize(), dict(bounds=[-10.,-10.,10.,10.], planned=2, stations=2), .39)


def compact(root):
    patch = site()
    patch.surface["surface_z"][:,:120] = np.nan
    criteria = terrain.plan(stations=c.stations(patch.proof["bounds"], 3.2, 10.),
                            bounds=patch.proof["bounds"], resolution=.1)
    (root/"plan.json").write_bytes(terrain.canonical(criteria))
    (root/"capture.jsonl").write_bytes(b"".join(
        terrain.canonical(dict(id=row["id"], stored=True))+b"\n" for row in criteria["stations"]))
    np.savez_compressed(root/"atlas.npz", **patch.surface)
    np.savez_compressed(root/"slice.npz", **patch.data)
    info = dict(planned=9, bounds=patch.proof["bounds"], schema=terrain.VERSION, resolution=.1)
    digest = {f:terrain.digest(root/f) for f in ("plan.json","capture.jsonl")}
    summary = dict(**info, captured=9, survey_only=True, aligned_scans=18,
                   hashes={**digest,"atlas.npz":terrain.digest(root/"atlas.npz")})
    (root/"summary.json").write_bytes(terrain.canonical(summary))
    receipt = dict(**info, stations=9, altitude=3.2,
                   hashes={**digest, **{f:terrain.digest(root/f) for f in ("summary.json","slice.npz")}})
    (root/"slice.json").write_bytes(terrain.canonical(receipt))


def options():
    return dict(split="D", count=1, kinds={"straight","turn","dynamic"}, seed=c.SEED,
                mount=.39, horizon=2., exclusions=[])


def candidates(patch, start=(-6.,0.)):
    return {row["kind"]:row for row in patch.candidates(np.asarray(start), {}, 0., set(c.KINDS))}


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


class Routes(unittest.TestCase):
    def test_dynamic_redirect_changes_endpoint_after_trigger(self):
        rows = candidates(site())
        self.assertEqual(set(rows), {"straight","turn","dynamic"})
        self.assertEqual(rows["straight"]["vertices"], [[6.,0.,3.2]])
        self.assertEqual(rows["turn"]["vertices"][0], [-1.5,0.,3.2])
        self.assertEqual(rows["dynamic"]["trigger_m"], 3.6)
        self.assertGreater(math.dist(rows["dynamic"]["vertices"][0], rows["dynamic"]["retarget_route"][0]), 6.)

    def test_detour_must_have_true_chord_block_and_offline_only_bypass(self):
        patch = site([(0.,0.,.2)])
        route = candidates(patch)["detour"]
        self.assertEqual(len(route["vertices"]), 1)
        self.assertEqual(route["witness"]["geometry"]["blocker"]["laser_votes"], 1)
        self.assertEqual(len(route["witness"]["geometry"]["free_alternative"]), 2)
        patch.data["center"][:] = False
        self.assertNotIn("detour", candidates(patch))
        wall = site([(0.,float(i),.6) for i in range(-9,10)])
        self.assertNotIn("detour", candidates(wall))

    def test_two_separate_trunk_pairs_require_independent_semantics(self):
        trees = [(-3.,-1.6,.2),(-3.,1.6,.2),(2.,1.6,.2),(2.,-1.6,.2)]
        patch = site(trees, True)
        gates = candidates(patch)["forest"]["witness"]["geometry"]["pairs"]
        np.testing.assert_allclose([g["along_m"] for g in gates], [3., 8.])
        self.assertEqual([g["width_m"] for g in gates], [3.2,3.2])
        self.assertNotIn("forest", candidates(site(trees)))
        self.assertNotIn("forest", candidates(site(trees[:3], True)))
        patch.data["actual"][:c.MID] = False
        self.assertFalse(c.stems(patch.data))
        staggered = [(-3.,-2.3,.2),(-2.,2.6,.2),(2.,3.4,.2),(1.,-3.4,.2)]
        gates = candidates(site(staggered, True))["forest"]["witness"]["geometry"]["pairs"]
        for gate in gates:
            a, b = (np.array(gate[key]["center"]) for key in ("left","right"))
            self.assertAlmostEqual(float((a-b) @ gate["normal"]), 0., places=4)
            self.assertAlmostEqual(math.dist(a,gate["point"][:2])+math.dist(b,gate["point"][:2]),
                                   gate["stem_distance_m"], places=5)

    def test_shadow_needs_three_occluded_targets_at_actual_sensor_height(self):
        patch = site([(-2.2,1.5,.4)])
        route = candidates(patch,(-4.5,0.))["unknown"]
        details = route["witness"]["geometry"]
        self.assertEqual(len(details["strip"]), 3)
        self.assertTrue(all(b["point"][2] > 3.2 for b in details["blockers"]))
        patch.data["actual"][c.MID+1:] = False
        self.assertNotIn("unknown", candidates(patch,(-4.5,0.)))

    def test_compact_replay_binds_order_aimpoints_and_raw_provenance(self):
        with TemporaryDirectory() as name:
            root = Path(name)
            compact(root)
            out = root/"D"
            stats = c.freeze([root], out, **options())
            self.assertEqual(stats["selected"], 3)
            summary = c.verify([root], out)
            self.assertFalse(summary["raw_replayed"])
            self.assertEqual(summary["manifest_sha"], terrain.digest(out/"manifest.json"))
            with self.assertRaises(FileExistsError):
                c.freeze([root], out, **options())
            with self.assertRaises((ValueError, KeyError, FileNotFoundError)):
                c.verify([root], out, raw=True)
            changed = c.read_record(out/"manifest.json")
            self.assertTrue(all(r["mount_z"] == .39 and r["horizon"] == 2. for r in changed))
            changed[0]["vertices"][0][0] += .5
            (out/"manifest.json").write_bytes(terrain.canonical(changed))
            with self.assertRaisesRegex(ValueError,"invalid route"):
                c.verify([root], out)
            (root/"capture.jsonl").write_bytes(b"")
            with self.assertRaisesRegex(ValueError,"unverified"):
                c.Patch.read(root, .39)

    def test_holdout_refuses_missing_exclusions_partial_quota_or_spatial_leak(self):
        with TemporaryDirectory() as name:
            root = Path(name)
            compact(root)
            out = root/"D"
            c.freeze([root], out, **options())
            opts = dict(options(), split="H", count=4, kinds=set(c.KINDS))
            with self.assertRaisesRegex(ValueError,"holdout"):
                c.freeze([root], None, **opts)
            opts["exclusions"] = [out/"manifest.json"]
            with self.assertRaisesRegex(ValueError,"overlap"):
                c.freeze([root], None, **opts)
            opts["count"] = 3
            with self.assertRaisesRegex(ValueError,"holdout"):
                c.freeze([root], None, **opts)


if __name__ == "__main__":
    unittest.main()
