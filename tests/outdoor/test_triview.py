"""Artificial pinhole targets only. No station files or evaluation data."""
from dataclasses import replace
import json
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from navigation_core.outdoor import triview
from navigation_core.outdoor import _triview_match as match
from navigation_core.outdoor import _triview_surface as surface
from navigation_core.outdoor.contracts import CameraModel, Cloud, Estimate, TargetView
from tests.outdoor.test_parallax import scene


EMPTY = Estimate(None, None, "rgb_sgbm", 0., 0, "no_consistent_dense_patch")
CLOCK = 4_100_000_000


def _synthetic(front=25., *, size=192, half=21., shift=0., slope=(0., 0.), pattern=None,
               pair=None, background=5., box=None, curve=0.):
    """Render oriented planes or a curved patch by independent ray intersections."""
    f, c = size/2., (size-1.)/2.
    k = np.array([[f, 0., c], [0., f, c], [0., 0., 1.]])
    rng = np.random.default_rng(812)
    materials = [cv2.GaussianBlur(rng.integers(0, 256, (size, 3*size, 3), np.uint8), (3, 3), .65)
                 for _ in range(4)]
    if pattern:
        tex = rng.integers(0, 256, (size, pattern, 3), np.uint8)
        materials[1] = np.tile(tex, (1, 1+3*size//pattern, 1))[:, :3*size].copy()
    v, u = np.indices((size, size), dtype=np.float32)
    def render(sign):
        cam = CameraModel(CLOCK+(0 if sign == 0 else 100+sign), size, size, k,
                          [.64*sign, 0., 0.], np.eye(3), "camera")
        def plane(d, j, grad=(0., 0.)):
            a, b = grad
            x = (u+sign*(d-a*c+b*(v-c)))/(1-sign*a)
            if j and curve:
                for _ in range(12):
                    x = u+sign*(d+curve*((np.clip(x-c, -half, half))**2+
                                         (np.clip(v-c, -half, half))**2))
            pixels = cv2.remap(materials[j], (x+size).astype(np.float32), v, cv2.INTER_LINEAR)
            return pixels, x
        image = plane(background, 0)[0]
        if front is not None:
            planes = [(front, shift, half, 1)] if pair is None else pair
            for d, centre, radius, index in sorted(planes):
                layer, x = plane(d, index, slope)
                chosen = (abs(x-c-centre) <= radius) & (abs(v-c) <= half)
                image[chosen] = layer[chosen]
        return cam, image
    if box is None:
        box = (c+np.array([shift-1.24*half, -1.24*half, shift+1.24*half, 1.24*half]))
        box = tuple(np.clip(box, 0, size)*1000./size)
    cam, image = render(0)
    return TargetView(cam, box, ()), image, [render(-1), render(1)]


def _large(z):
    v, im, sides = scene(z, 150.)
    sides[1] = replace(sides[1][0], stamp_ns=sides[1][0].stamp_ns+1), sides[1][1]
    return v, im, sides


def _returns(view, uv, depth, origin=(0., 0., 0.), age=40_000_000):
    cam = view.camera
    d = (np.asarray(uv, float)-cam.K[:2, 2])/cam.K.diagonal()[:2]
    xyz = cam.origin+(np.column_stack((d, np.ones(len(d))))*np.asarray(depth).reshape(-1, 1)) @ cam.optical_to_enu.T
    return replace(view, scans=(Cloud(cam.stamp_ns-age, xyz, origin),))


def _run(args, value=EMPTY, votes=()):
    record = {}
    results = triview.compare(value, *args, votes=votes, evidence=record)
    json.dumps(record, allow_nan=False)
    return results, record


def _votes(second="not_found"):
    return tuple(triview.Vote(i, i+1, str(i), "ok" if i == 0 else second, 1. if i == 0 else 0., False)
                 for i in range(6))


class Matcher(unittest.TestCase):
    def test_continuous_extrema_versus_dense_enumeration(self):
        rng = np.random.default_rng(12)
        a, b = (rng.integers(0, 256, (21, 64), np.uint8) for _ in range(2))
        sample = np.array([12.37, 27.9, 39.01])
        for sign in (-1, 1):
            peaks = match._line(a, b, sample, np.array([9, 9, 9]), sign, 2)
            for i, x in enumerate(sample):
                def patches(im, starts):
                    x0 = np.floor(starts).astype(int)
                    ix = x0[:, None]+np.arange(-2, 3)
                    one = im[7:12, ix].transpose(1, 0, 2).astype(float)
                    two = im[7:12, np.minimum(ix+1, 63)].transpose(1, 0, 2).astype(float)
                    a = one+(two-one)*(starts-x0)[:, None, None]
                    a -= a.mean(axis=(1, 2), keepdims=True)
                    return a/np.linalg.norm(a, axis=(1, 2), keepdims=True)
                xs = np.arange(2., 61.00001, 1./256)
                xs = np.append(xs, [x, peaks.x[i]+3., peaks.x[i]-3.])
                xs = xs[(xs >= 2.) & (xs <= 61.) & ((xs-x)*sign >= 0.)]
                z = (patches(a, np.array([x]))*patches(b, xs)).sum(axis=(1, 2))
                self.assertAlmostEqual(z.max(), peaks.score[i], delta=2.e-5)
                rival = z[abs(xs-peaks.x[i]) >= 3.-1.e-9]
                self.assertAlmostEqual(rival.max(), peaks.rival[i], delta=2.e-5)

    def test_alias_and_unique_pixels(self):
        for period in (7, 17, 19, 23, 26, 33, 37):
            with self.subTest(period=period):
                result, _ = _run(_synthetic(42., pattern=period, half=27.))
                self.assertEqual(result["F15"], EMPTY)
        ok = match._unique(np.ones(4, bool), np.array([2., 2.3, 3., 2.]),
                           np.array([1, 1, 1, 2]), 192)
        self.assertEqual(ok.tolist(), [False, False, True, True])

    def test_screen_margin_includes_entire_patch_and_uncertainty(self):
        view, _, sides = _synthetic()
        side = sides[0][0]
        xy = np.array([[-5., 25.], [-5.01, 25.], [side.width+4., 25.], [side.width+4.01, 25.]])
        xyz = side.origin+side.rays(xy)
        np.testing.assert_array_equal(match._outside(side, xyz), [False, True, False, True])

    def test_physical_slope_and_lateral_translation(self):
        for shift in (-41., 0., 35.):
            args = _synthetic(25., slope=(.10, -.08), shift=shift)
            out, record = _run(args)
            value = out["F15T"]
            self.assertIsNotNone(value.surface_enu, record)
            xy, z = args[0].camera.project(value.surface_enu)
            self.assertAlmostEqual(.64*96./z, 25.+.10*(xy[0]-95.5)-.08*(xy[1]-95.5), delta=.35)

    def test_142_boundary_and_long_baseline(self):
        for disparity in (141.5, 142., 142.5, 171.):
            args = _synthetic(disparity, size=512, half=26., background=13.)
            out, record = _run(args)
            self.assertEqual(record["decision"], "F15T")
            point = out["F15T"].surface_enu
            self.assertAlmostEqual(.64*256./point[2], disparity, delta=.3)
            selected = record["F15T"]["selected"]
            self.assertLessEqual(abs(selected["across"]["x"]-selected["right"]["x"]), .9)

    def test_curved_surface_uses_observed_point(self):
        args = _synthetic(29., curve=-.0045)
        out, proof = _run(args)
        self.assertEqual(proof["decision"], "F15T")
        pixel, z = args[0].camera.project(out["F15"].surface_enu)
        expected = 29.-.0045*np.sum((pixel-95.5)**2)
        self.assertAlmostEqual(96.*.64/z, expected, delta=.35)

    def test_moving_target_and_opposite_slopes(self):
        v, image, others = _synthetic(26.)
        camera, rgb = others[1]
        moved = [others[0], (camera, np.roll(rgb, 8, axis=1))]
        self.assertEqual(_run((v, image, moved))[0]["F15"], EMPTY)
        for direction in (-1., 1.):
            sample = _synthetic(26., half=128., slope=(.04*direction, .03),
                                box=(350., 350., 650., 650.))
            self.assertEqual(_run(sample)[0]["F15"], EMPTY)

    def test_blank_flipped_duplicate_side_and_wrong_pose(self):
        view, im, sides = _synthetic()
        c, rgb = sides[1]
        cases = [(c, np.zeros_like(rgb)), (c, np.flip(rgb, 1)), (c, im),
                 (replace(c, origin=[.2, 0., 0.]), rgb), (replace(c, origin=[1.25, 0., 0.]), rgb),
                 (replace(c, stamp_ns=view.camera.stamp_ns-1), rgb),
                 (replace(c, stamp_ns=sides[0][0].stamp_ns), rgb),
                 (replace(c, origin=[.64, .05, 0.]), rgb), (c, np.roll(rgb, 7, axis=0))]
        for side in cases:
            self.assertEqual(_run((view, im, [sides[0], side]))[0]["F15"], EMPTY)
        self.assertEqual(_run((view, im, sides[:1]))[0]["F15"], EMPTY)
        self.assertEqual(_run((view, im, list(reversed(sides))))[0], _run((view, im, sides))[0])


class MeasuredSurfaces(unittest.TestCase):
    def test_disjoint_left_right_near_objects_do_not_seal_a_join(self):
        for a, b in ((240., 226.), (226., 240.)):
            pair = [(a, -75., 75., 1), (b, 75., 75., 2)]
            got, proof = _run(_synthetic(size=512, half=150., pair=pair))
            self.assertEqual(got["F15C"], EMPTY)
            self.assertGreater(min(proof["match"][k] for k in ("left_only", "right_only")), 12)

    def test_interleaved_patches_do_not_form_an_independent_surface(self):
        view, im, sides = _synthetic(25., half=31.)
        f = match.reconstruct(view, im, sides, {})
        active = f.triple & (f.disp > 17.)
        y, x = np.indices(f.shape)
        for alternate in (5., 16., 22., 23.6):
            for i, band in enumerate((x, y, x+y, x//2+y//2)):
                for period in (2, 3, 4):
                    for phase in range(period):
                        other = active & (((band+phase) % period) == 0).ravel()
                        # This isolates the surface stage from the photometric
                        # frontend. Every synthetic layer has valid coordinates.
                        d = np.where(other, alternate, f.disp)
                        z = np.where(other, f.fb/alternate, f.z)
                        field = replace(f, disp=d, z=z, point=match._point(view.camera, f.uv, z))
                        with self.subTest(layer=alternate, band=i, period=period, phase=phase):
                            with self.assertRaises(match.NoEvidence):
                                surface.groups(field, view.camera, None, False, {})

    def test_split_and_empty_seam(self):
        result, proof = _run(_large(.68))
        self.assertEqual(result["F15T"], EMPTY)
        self.assertEqual(proof["decision"], "F15C")
        self.assertAlmostEqual(result["F15C"].surface_enu[2], .68, delta=.002)
        self.assertEqual(result["F15"], result["F15C"])
        self.assertTrue(any(g.get("seam") == "triple" for g in proof["F15C"]["regions"]))
        result, proof = _run(_large(.64))
        self.assertEqual(result["F15C"], EMPTY)
        self.assertTrue(any(g["decision"] == "unobserved_seam" for g in proof["F15C"]["regions"]))

    def test_laser_only_seam_has_independent_area(self):
        view, im, sides = _large(.64)
        samples = [(u, v) for v in range(155, 366, 13) for u in (250, 260)]
        view = _returns(view, samples, .64)
        out, proof = _run((view, im, sides))
        self.assertEqual(proof["decision"], "F15C")
        self.assertAlmostEqual(out["F15"].surface_enu[2], .64, delta=.002)
        self.assertTrue(any(g.get("seam") == "lidar" for g in proof["F15C"]["regions"]))
        g = match.reconstruct(view, im, sides, {})
        for samples in ([(250, 180)]*8, [(250, y) for y in range(165, 366, 12)]):
            other = _returns(view, samples, .64)
            with self.assertRaises(match.NoEvidence):
                surface.groups(g, view.camera, surface.first_rays(other, {}), True, {})

    def test_current_physical_ray_through_surface_or_passing_by(self):
        view, im, sides = _synthetic(24.)
        through = _returns(view, [(96, 96)], 15.)
        self.assertEqual(_run((through, im, sides))[0]["F15"], EMPTY)
        for alternate in (_returns(view, [(96, 96)], 15., origin=(1., 0., 0.)),
                          _returns(view, [(96, 96)], 15., age=201_000_000),
                          _returns(view, [(96, 96)], 2.56), _returns(view, [(22, 22)], 15.)):
            result, _ = _run((alternate, im, sides))
            self.assertIsNotNone(result["F15"].surface_enu)

    def test_background_and_symmetric_competition(self):
        for args in (_synthetic(None), _synthetic(5., background=5.),
                     _synthetic(half=29., pair=[(33., -16., 12., 1), (25., 16., 12., 2)])):
            out, _ = _run(args)
            self.assertEqual(out["F15"], EMPTY)

    def test_veto_is_separate_and_needs_both_dispute_and_wall(self):
        args = _synthetic(None)
        value = Estimate((0., 0., 96.*.64/5.), None, "lidar", .9, 9)
        got, record = _run(args, value, _votes())
        self.assertEqual(got["F15C"], value)
        self.assertEqual(got["F15T"], value)
        self.assertIsNone(got["F15"].surface_enu)
        self.assertEqual(record["decision"], "disputed_plane")
        votes = list(_votes())
        votes[1] = replace(votes[1], ledger=votes[0].ledger)
        self.assertEqual(_run(args, value, votes)[0]["F15"], value)
        votes = list(_votes())
        votes[1] = replace(votes[1], digest=votes[0].digest)
        self.assertEqual(_run(args, value, votes)[0]["F15"], value)
        self.assertEqual(_run(args, value, _votes("bad_schema"))[0]["F15"], value)
        self.assertEqual(_run(_synthetic(), value, _votes())[0]["F15"], value)

    def test_covered_baseline_and_no_detector(self):
        v, im, sides = _synthetic()
        v = _returns(v, [(94., 94.), (97., 94.), (95.5, 97.)], 2.)
        value = Estimate((0., 0., 5.), None, "lidar", .8, 11)
        with patch.object(triview, "reconstruct", side_effect=AssertionError("no search")):
            got, reason = _run((v, im, sides), value)
            self.assertIsNone(got["F15"].surface_enu)
            self.assertEqual(reason["decision"], "occluded_base")
            self.assertIs(got["F15C"], value)
            self.assertIs(got["F15T"], value)
            self.assertEqual(_run((None, None, None))[0]["F15"], EMPTY)
            self.assertEqual(_run((replace(v, scans=()), None, None), value)[0]["F15"], value)

    def test_depth_array_has_no_path_to_prediction(self):
        view, im, sides = _synthetic()
        result = _run((view, im, sides))
        self.assertEqual(result[1]["decision"], "F15T")
        for value in (1.4, 47., np.nan):
            depth = np.full((192, 192), value)
            self.assertEqual(_run((replace(view, depth_m=depth), im, sides)), result)


if __name__ == "__main__":
    unittest.main()
