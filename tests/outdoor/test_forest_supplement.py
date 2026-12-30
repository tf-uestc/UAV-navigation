"""Static forest supplementation. No simulator, control traces or route output."""
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest import mock

import numpy as np

from tests.outdoor.test_corridors import site
from tools.outdoor import corridors as c, terrain


TREES = [(-3.,-1.6,.2), (-3.,1.6,.2), (2.,-1.6,.2), (2.,1.6,.2)]


def patch(index, blocks=(), launch=(39, 99), altitude=3.2, *, semantic=True):
    """A single possible launch disk. Move complete patches, never witnesses."""
    p = site(blocks, semantic)
    x, y = launch
    laser = p.surface["laser_top_z"]
    laser[:] = np.nan
    for dx, dy in ((0, 0), (12, 0), (-12, 0), (0, 12), (0, -12)):
        laser[y+dy, x+dx] = -.6
    delta = np.array([index*25., 0.])
    p.surface["origin_xy"] = p.surface["origin_xy"] + delta
    p.data["origin_xy"] = p.data["origin_xy"] + delta
    p.data["z"] = np.array(altitude)
    p.proof.update(bounds=[float(v) for v in np.r_[delta-10, delta+10]], altitude=altitude)
    return c.Patch(p.surface, p.data, p.proof, .39)


def layout():
    original = [patch(i, [(0.,0.,.2)]) for i in range(4)]
    original.extend(patch(i, TREES, semantic=False) for i in range(4, 8))
    original.extend(patch(i) for i in range(8, 20))
    extra = [patch(i, TREES) for i in range(20, 23)]
    extra.append(patch(23, TREES, (41,100)))
    return original, extra


def exclusion(root):
    rows = [dict(split="D", kind="straight", start_enu=[-90.,0.,3.2], vertices=[[-75.,0.,3.2]])]
    path = root / "manifest.json"
    path.write_bytes(terrain.canonical(rows))
    record = dict(split="D", manifest_sha=c.identity(rows), sources=[dict(bounds=[-100.,-10.,-70.,10.])])
    (root / "design.json").write_bytes(terrain.canonical(record))
    return path


class Supplement(unittest.TestCase):
    def test_opt_in_only_and_extra_sources_get_same_preconditions(self):
        opt = dict(split="H", count=4, kinds=set(c.KINDS), seed=c.SEED, mount=.39, exclusions=[Path("D")])
        with self.assertRaisesRegex(ValueError, "opt-in"):
            c.assemble([], **opt, forest_extra=[Path("unrequested")])
        with self.assertRaisesRegex(ValueError, "opt-in"):
            c.assemble([], **dict(opt, split="D"), forest_supplement=True)
        main, extra = patch(1), patch(2, TREES)
        old = [dict(kind="straight", start_enu=[0.,0.,3.2], vertices=[[10.,0.,3.2]])]
        opts = dict(opt, forest_supplement=True, forest_extra=[extra])
        with mock.patch.object(c.Patch, "read", side_effect=lambda item, *_a, **_kw: item), \
             mock.patch.object(c, "prior_areas", return_value=(old, [extra.proof["bounds"]])):
            with self.assertRaisesRegex(ValueError, "overlap"):
                c.assemble([main], **opts)
            with self.assertRaisesRegex(ValueError, "duplicate"):
                c.assemble([main], **dict(opts, forest_extra=[main]))
            extra.proof["bounds"] = [90.,-10.,110.,10.]
            extra.proof["stations"] -= 1
            with self.assertRaisesRegex(ValueError, "incomplete"):
                c.assemble([main], **opts)

    def test_original_order_all_kinds_raw_forwarding_and_supplement_replay(self):
        primary, extra = layout()
        self.assertEqual(len(extra[-1].starts()), 0)
        # Fit actual ground once per analytic patch, then reuse this immutable
        # primary-start list. Dense launches still go through plane_fit.
        for item in primary + extra:
            fixed = item.starts()
            item.starts = lambda fixed=fixed: fixed
        calls = []

        def read(item, mount, *, raw):
            self.assertEqual(mount, .39)
            calls.append((item, raw))
            return item

        with TemporaryDirectory() as name, mock.patch.object(c.Patch, "read", side_effect=read):
            root = Path(name)
            out = root / "synthetic"
            prior = exclusion(root)
            options = dict(split="H", count=4, kinds=set(c.KINDS), seed=c.SEED, mount=.39, exclusions=[prior])
            base, original, before = c.assemble(primary, **options)
            self.assertNotIn("forest_supplement", base)
            self.assertEqual(base["missing"], {"forest": 4})
            with self.assertRaisesRegex(ValueError, "cannot fill"):
                c.freeze(primary, out, **options, forest_supplement=True, forest_extra=extra[:3])
            self.assertFalse(out.exists())
            stats = c.freeze(primary, out, **options, forest_supplement=True, forest_extra=extra)
            after = c.read_record(out / "manifest.json")
            proofs = c.read_record(out / "witnesses.json")
            self.assertEqual(after[:20], original)
            self.assertEqual({k: proofs[k] for k in before}, before)
            self.assertEqual(stats["sources"][:20], base["sources"])
            self.assertTrue(all(s["forest_only"] for s in stats["sources"][20:]))
            self.assertEqual(stats["forest_supplement"]["grid_selected"], 3)
            self.assertEqual(stats["forest_supplement"]["dense_selected"], 1)
            self.assertEqual(stats["forest_supplement"]["original_candidates"], 0)
            for kind in set(c.KINDS) - {"forest"}:
                self.assertEqual(stats["candidates"][kind], base["candidates"][kind])
            for row in after[20:]:
                self.assertEqual(row["kind"], "forest")
                detail = proofs[row["id"]]
                self.assertEqual(c.identity(detail), row["obstacle"]["sha256"])
                self.assertGreaterEqual(detail["clearance_m"], .8)
                self.assertGreaterEqual(detail["floor"]["laser_cells"], 5)
                self.assertEqual(len(detail["geometry"]["pairs"]), 2)
            calls.clear()
            summary = c.verify(primary, out, [prior], raw=True, forest_extra=extra)
            self.assertEqual(calls, [(p, True) for p in primary+extra])
            self.assertEqual(summary["routes"], 24)
            self.assertEqual(summary["by_kind"], {kind: 4 for kind in c.KINDS})
            with self.assertRaisesRegex(ValueError, "invalid route"):
                c.verify(primary, out, [prior], forest_extra=extra[::-1])
            with self.assertRaisesRegex(ValueError, "invalid route"):
                c.verify(primary, out, [prior])

    def test_dense_uses_original_fit_witness_clearance_and_footprint_rejections(self):
        def draw(p, previous=()):
            return c.design([p], "H", 1, {"forest"}, c.SEED, previous, forest_supplement=True)
        good = patch(0, TREES, (41, 100))
        rows, stats = draw(good)
        self.assertEqual(stats["forest_supplement"]["dense_selected"], 1)
        row, = rows
        start = np.asarray(row["start_enu"][:2])
        floor = c.plane_fit(good.surface, start, good.z)
        self.assertEqual(row["witness"]["floor"], floor)
        self.assertEqual([row], list(good.candidates(start, floor, row["yaw_enu"], {"forest"})))
        self.assertEqual([row], draw(good)[0])
        self.assertFalse(draw(good, [row])[0])
        self.assertFalse(draw(patch(0, TREES[:3], (41, 100)))[0])
        self.assertFalse(draw(patch(0, TREES, (41, 100), semantic=False))[0])
        for reason in ("water", "laser", "start", "midpoint"):
            p = patch(0, TREES, (41, 100))
            if reason == "water":
                p.surface["classes"][100, 41] = c.WATER
            elif reason == "laser":
                p.surface["laser_top_z"][100, 41] = np.nan
            elif reason == "start":
                p.data["clearance"][100, 41] = 1.09
            else:
                p.data["clearance"][:, 100] = 0.
            self.assertFalse(draw(p)[0], reason)

    def test_no_tree_reuse_across_altitudes_or_extra_start_on_an_original_route(self):
        low = patch(0, TREES)
        high = patch(0, TREES, altitude=4.2)
        original = patch(0)
        known = [(low.xy, low)]
        self.assertTrue(c.repeated_stem(high.xy, high, known))
        self.assertTrue(c.repeated_stem(high.xy+[1., 0.], high, known))
        self.assertFalse(c.repeated_stem(low.xy+[1., 0.], low, known))
        rows, _ = c.design([], "H", 2, {"forest"}, c.SEED, [],
                           forest_supplement=True, forest_extra=[low, high])
        self.assertEqual(len(rows), 1)
        rows, stats = c.design([original], "H", 1, {"forest", "straight"}, c.SEED, [],
                               forest_supplement=True, forest_extra=[low])
        self.assertEqual([r["kind"] for r in rows], ["straight"])
        self.assertEqual(stats["missing"], {"forest": 1})


@unittest.skipUnless(os.environ.get("UAV_FOREST_STATIC_AUDIT"), "optional six static survey products only")
class MeasuredGeometry(unittest.TestCase):
    def test_original_six_in_memory_only(self):
        root = Path(os.environ["UAV_FOREST_STATIC_AUDIT"])
        folders = [root / "H-terrain" / ("hs"+str(i)) for i in range(1, 7)]
        prior = [root / tag / "manifest.json" for tag in ("route-D", "route-D2", "faulttimeout01", "no-video-D")]
        opts = dict(split="H", count=4, kinds=set(c.KINDS), seed=c.SEED, mount=.39,
                    horizon=2., exclusions=prior)
        base, original, detail = c.assemble(folders, **opts)
        self.assertEqual(base["missing"], {"forest": 4})
        stats, extended, proofs = c.assemble(folders, **opts, forest_supplement=True)
        self.assertEqual(extended[:20], original)
        self.assertEqual({k: proofs[k] for k in detail}, detail)
        self.assertEqual(stats["missing"], {"forest": 3})
        self.assertEqual(stats["forest_supplement"]["dense_selected"], 1)
        self.assertEqual(extended[-1]["kind"], "forest")


if __name__ == "__main__":
    unittest.main()
