"""F16 synthetic optics, independent peak enumeration and physical counterexamples."""
from dataclasses import replace
import json
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from navigation_core.outdoor import _near_warp_photo as matcher
from navigation_core.outdoor import near_warp, relief
from navigation_core.outdoor.contracts import Estimate
from tests.outdoor.test_triview import _synthetic, _returns, EMPTY, CLOCK
from tools.outdoor.sensors import near_view


def _capture(d=128., bg=80., half=72., shift=1., slope=(0., 0.), curve=0., paint=False, pattern=None):
    """Native centres at (2u+.5,2v+.5). Only camera rays generate the sensor inputs."""
    v, image, sides = _synthetic(d, size=512, half=half, shift=shift, background=bg, slope=slope,
                                  curve=curve, pattern=pattern)
    y, x = np.indices((256, 256))*2-255
    front = (abs(x-shift) <= half) & (abs(y) <= half)
    disparity = d+slope[0]*x+slope[1]*y+curve*(x*x+y*y)
    depth = np.sqrt(1.+(x*x+y*y)/256.**2)*.64*256./np.where(front, disparity, bg)
    if paint:
        # Re-render the material albedo separately on each side.
        t, s = np.indices((512, 512), dtype=float)-255.5
        for rgb, sign in ((image, 0), (sides[0][1], -1), (sides[1][1], 1)):
            xx = s+sign*d
            for _ in range(12):
                xx = s+sign*(d+curve*(np.clip(xx, -half, half)**2+np.clip(t, -half, half)**2))
            patch = (abs(xx-shift) <= half) & (abs(t) <= half)
            tint = np.where(patch[:, :, None], [10, 90, 80], [85, 10, 20])
            rgb[:] = np.clip(rgb*.60+tint, 0, 255).astype(np.uint8)
    return v, image, sides, near_view(v.camera, v.box, depth, v.camera.stamp_ns)


def _measure(observation, prior=EMPTY):
    proof = {}
    res = near_warp.supplement(prior, *observation, evidence=proof)
    json.dumps(proof, allow_nan=False)
    return res, proof


class IrregularPhotometry(unittest.TestCase):
    def test_exact_piecewise_peaks_against_independent_enumeration(self):
        rng = np.random.default_rng(1717)
        for sign in (-1, 1):
            for _ in range(14):
                image = rng.integers(0, 256, (32, 92), np.uint8)
                x, y = np.meshgrid(np.arange(5), np.arange(5))
                start = np.column_stack((x.ravel()*2+40.5, y.ravel()*2+10.5))
                end = start+np.column_stack((sign*rng.uniform(9., 27., 25), rng.normal(0., .2, 25)))
                ref = rng.normal(size=25)
                ref -= ref.mean()
                ref /= np.linalg.norm(ref)
                p = matcher.peak(ref, start, end, image, sign)
                lo, hi = -min(end[:, 0]), 91-max(end[:, 0])
                if sign == 1:
                    lo = max(lo, max(start[:, 0]-end[:, 0]))
                else:
                    hi = min(hi, min(start[:, 0]-end[:, 0]))
                offsets = np.arange(lo, hi, 1./256)
                offsets = np.append(offsets, [hi, -2., 2.])
                offsets = np.append(offsets, (np.arange(92)[:, None]-end[:, 0]).ravel())
                offsets = offsets[(offsets >= lo) & (offsets <= hi)]
                # Independently pre-interpolate each scanline vertically.
                uy = np.floor(end[:, 1]).astype(int)
                yy = (end[:, 1]-uy)[:, None]
                rows = (1.-yy)*image[uy]+yy*image[uy+1]
                values = np.column_stack([np.interp(offsets+q, np.arange(92), row)
                                          for q, row in zip(end[:, 0], rows)])
                values -= values.mean(axis=1, keepdims=True)
                score = (values*ref).sum(axis=1)/np.linalg.norm(values, axis=1)
                self.assertAlmostEqual(p["peak"], score.max(), delta=1.e-5)
                self.assertAlmostEqual(p["rival"], score[abs(offsets) >= 2.].max(), delta=1.e-5)

    def test_clipping_one_sample_never_resizes_the_window(self):
        y, x = np.indices((5, 5))
        origin = np.column_stack((x.ravel()+10., y.ravel()+5.))
        target = origin+[4., 0.]
        target[0, 0] = 31.
        image = np.ones((32, 32), np.uint8)
        out = matcher.verify(image, image, origin, target, 1)
        self.assertEqual(out["reason"], "truncated")


class NativeWarp(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.flat = _capture()
        cls.sloped = _capture(d=142., shift=30., slope=(.15, .08))
        cls.bent = _capture(bg=6., shift=0., curve=-.003, paint=True)

    def test_preserves_freeze_without_touching_depth_or_rgb(self):
        v, _, _, _ = self.flat
        point = Estimate((0., 0., 1.5), None, "lidar", .9, 11)
        with patch.object(near_warp.near_backup, "_aligned", side_effect=AssertionError("depth")):
            self.assertIs(_measure((v, None, (), object()), point)[0], point)
            self.assertIs(_measure((None, None, (), object()))[0], EMPTY)

    def test_measured_near_rays_and_disjoint_observations(self):
        for scene in (self.flat, self.sloped):
            result, proof = _measure(scene)
            self.assertEqual(proof["decision"], "accepted")
            self.assertEqual(result.source, "near_depth")
            self.assertEqual(proof["basis"], "two_sides")
            self.assertGreaterEqual(min(proof["certified"]), 4)
            packet = scene[3]
            u, v = proof["native_pixel"]
            self.assertIn(v*256+u, proof["support"])
            self.assertIn(v*256+u, proof["joint"])
            self.assertGreaterEqual(proof["joint_area"], 12.)
            for item in proof["shortlist"]:
                ux, vy = item["pixel"]
                self.assertIn(vy*256+ux, proof["joint"])
            s = float(packet.depth_m[v, u])
            self.assertEqual(s, proof["slant_m"])
            expected = packet.camera.origin+packet.camera.rays([u, v])*s
            np.testing.assert_array_equal(expected, result.surface_enu)
            used = set()
            for j in proof["windows"]:
                pixels = {j+du+256*dv for du in range(-2, 3) for dv in range(-2, 3)}
                self.assertFalse(used.intersection(pixels))
                used.update(pixels)
            for side in proof["sides"]:
                for rec in side["confirmed"]:
                    self.assertLessEqual(rec["closure"], .65)
                    for direction in ("forward", "reverse"):
                        self.assertGreaterEqual(rec["at_zero"]-rec[direction]["rival"], .05)

    def test_curvature_with_real_contour_and_no_far_depth_influence(self):
        view, image, others, packet = self.bent
        ref = _measure(self.bent)
        self.assertEqual(ref[1]["decision"], "accepted")
        self.assertFalse(any(ref[1]["banks"]))
        raw = packet.depth_m.copy()
        bad = raw > 3.
        invalid = [np.nan, 47., 3.0001, .29, -1., np.inf, -np.inf]
        self.assertGreater(bad.sum(), 50_000)
        raw[bad] = np.resize(invalid, int(bad.sum()))
        self.assertEqual(_measure((view, image, others, replace(packet, depth_m=raw))), ref)
        planar = _capture(bg=6., shift=0., paint=True)
        self.assertEqual(_measure(planar)[1]["decision"], "no_local_boundary")

    def test_bad_packet_and_range_endpoints(self):
        v, image, others, packet = self.flat
        cam = packet.camera
        for dep in (None, replace(packet, depth_m=None), replace(packet, box=(1, 2, 3, 4)),
                    replace(packet, camera=replace(cam, name="other")),
                    replace(packet, camera=replace(cam, origin=[.001, 0., 0.])),
                    replace(packet, camera=replace(cam, stamp_ns=cam.stamp_ns-20_000_001))):
            self.assertIs(_measure((v, image, others, dep))[0], EMPTY)
        a = np.array([np.nextafter(np.float32(.3), np.float32(0.)), .3, 3.,
                      np.nextafter(np.float32(3.), np.float32(4.))], np.float32)
        g = relief._native_grid(replace(packet, depth_m=np.resize(a, (256, 256))), {})
        np.testing.assert_array_equal(g.source[0, :4], [0., float(a[1]), 3., 0.])

    def test_stuck_constant_full_and_partial_with_white_noise(self):
        view, image, side, packet = self.flat
        for value in (0., .30, 1.4, 3., 47., np.nan, np.inf, -np.inf):
            raw = np.full((256, 256), value)
            self.assertIs(_measure((view, image, side, replace(packet, depth_m=raw)))[0], EMPTY)
        rng = np.random.default_rng(88)
        for sigma in (0., .00025, .001, .003, .006, .01):
            raw = packet.depth_m.copy()
            mask = raw < 1.6
            raw[mask] = 1.4+rng.normal(0., sigma, mask.sum())
            self.assertIs(_measure((view, image, side, replace(packet, depth_m=raw)))[0], EMPTY)

    def test_wrong_depth_same_texture_and_competing_layers(self):
        view, image, side, packet = self.sloped
        d = packet.depth_m
        _, x = np.indices(d.shape)
        for field in (d+.25, np.where(d < 1.6, d+.08, d), d[:, ::-1], d[::-1],
                      np.roll(d, 8, axis=1), np.roll(d, 16, axis=0),
                      d+np.where((d < 1.6) & (x > 140), .09, 0.),
                      d+np.where((d < 1.6) & (x % 5 == 0), .29, 0.),
                      d+np.where(d < 1.6, .16*np.sin(.21*x), 0.)):
            result, _ = _measure((view, image, side, replace(packet, depth_m=field)))
            self.assertIs(result, EMPTY)

    def test_changed_local_region_cannot_supply_a_winning_ray(self):
        v, im, sides, p = self.sloped
        y, x = np.indices((256, 256))
        a, b = np.asarray(v.box).reshape(2, 2)*.256
        inside = ((abs(x-.5*(a[0]+b[0])) < .10*(b[0]-a[0])) &
                  (abs(y-.5*(a[1]+b[1])) < .10*(b[1]-a[1])))
        fake = p.depth_m.copy()
        fake[inside] += .50
        value, evidence = _measure((v, im, sides, replace(p, depth_m=fake)))
        if value.surface_enu is not None:
            u, v = evidence["native_pixel"]
            self.assertFalse(inside[v, u])
            self.assertEqual(evidence["slant_m"], float(p.depth_m[v, u]))
            self.assertFalse(inside.flat[evidence["support"]].any())
        other = np.where(inside, .1, 200.)
        self.assertIs(_measure((self.sloped[0], im, sides, replace(p, depth_m=other)))[0], EMPTY)

    def test_correlated_noise_is_not_a_curved_target(self):
        v, im, sides, p = self.flat
        rng = np.random.default_rng(912)
        for width in (6, 23, 64):
            noise = cv2.resize(rng.normal(0., 1., (width, width)), (256, 256), interpolation=cv2.INTER_CUBIC)
            d = np.where(p.depth_m < 1.6, 1.47+.06*noise, p.depth_m)
            self.assertIs(_measure((v, im, sides, replace(p, depth_m=d)))[0], EMPTY)

    def test_only_one_side_requires_real_coincident_beams(self):
        v, image, sides, packet = _capture(d=225., shift=-110., half=64.)
        uv = [(x, y) for x in (117, 145, 173) for y in (210, 256, 301)]
        current = _returns(v, uv, 256.*.64/225., origin=(0., -.08, 0.))
        for candidate in (v, _returns(v, uv, 256.*.64/225., age=201_000_000),
                          _returns(v, uv[:1]*40, 256.*.64/225.)):
            r, rec = _measure((candidate, image, sides, packet))
            self.assertIs(r, EMPTY)
            self.assertEqual(rec["decision"], "weak_independent_support")
        r, rec = _measure((current, image, sides, packet))
        self.assertEqual(r.source, "near_depth")
        self.assertEqual(rec["basis"], "laser_and_side")
        self.assertTrue(rec["strong_laser"])
        self.assertEqual(min(rec["per_side"]), 0)

    def test_complementary_failures_are_not_bilateral_observations(self):
        v, im, sides, packet = self.flat
        rng = np.random.default_rng(38165)
        for gap in (0, 8, 16, 30):
            for noisy in (False, True):
                broken = []
                for sg, (cam, rgb) in zip((-1, 1), sides):
                    x = np.arange(512)+sg*128-255.5
                    keep = sg*x < gap
                    copy = rgb.copy()
                    copy[:, keep] = (rng.integers(0, 256, copy[:, keep].shape, dtype=np.uint8)
                                     if noisy else 127)
                    broken.append((cam, copy))
                with self.subTest(gap=gap, noisy=noisy):
                    value, proof = _measure((v, im, broken, packet))
                    self.assertIs(value, EMPTY)
                    self.assertGreaterEqual(min(proof["per_side"]), 15)
                    self.assertEqual(proof["joint"], [])
                    self.assertEqual(proof["qualified"], 0)

    def test_current_laser_penetration_occlusion_and_bypass(self):
        v, image, sides, p = self.flat
        for origin, expected in (((0., -.08, 0.), "beam_passage"), ((0., -.60, 0.), "accepted")):
            alternate = _returns(v, [(256, 256)], 12., origin=origin)
            _, proof = _measure((alternate, image, sides, p))
            self.assertEqual(proof["decision"], expected)
        foreground = _returns(v, [(245, 245), (269, 245), (256, 267)], .75)
        self.assertEqual(_measure((foreground, image, sides, p))[1]["decision"], "closer_beams")

    def test_repeated_texture_and_shifted_or_wrong_side(self):
        repeated = _capture(pattern=17)
        self.assertIs(_measure(repeated)[0], EMPTY)
        v, image, sides, dep = self.flat
        c, b = sides[0]
        for altered in ((replace(c, origin=[-.631, 0., 0.]), b),
                        (replace(c, origin=[-.64, .0011, 0.]), b),
                        (replace(c, stamp_ns=CLOCK), b),
                        (replace(c, name="other"), b), (c, np.roll(b, 8, axis=0))):
            self.assertIs(_measure((v, image, [altered, sides[1]], dep))[0], EMPTY)


if __name__ == "__main__":
    unittest.main()
