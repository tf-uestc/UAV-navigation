"""Generated optical and laser measurements only. F12L and F12."""
from dataclasses import replace
import json
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from navigation_core.outdoor import _beam_graph as graph, beam, single
from tests.outdoor.test_frustum import _grid, _rig, _sparse
from tests.outdoor.test_relief import BODY, SCALE, U, V, VIEW, laser, packet, plane, roof, samples
from tests.outdoor.test_single import _sphere
from tests.outdoor.test_single_occlusion import _add


def measured(view, bgr=None, native=None):
    proof = {}
    result = beam.estimate(view, bgr, native, evidence=proof)
    json.dumps(proof, allow_nan=False)
    if result.surface_enu is not None:
        point = np.asarray(result.surface_enu)
        assert not single._occluded(view, point, {})
        detail = proof["laser"] if proof["near"]["modality"] == "preserved" else proof["near"]
        if result.source == "lidar":
            assert np.array_equal(point, view.scans[-1].points_enu[detail["selected_row"]])
        else:
            u, v = detail["native_pixel"]
            assert np.array_equal(point, native.camera.origin+native.camera.rays([u, v])*float(native.depth_m[v, u]))
    return result, proof


def _image():
    frame = np.full((512, 512, 3), 40, np.uint8)
    frame[198:314, 184:332] = [10, 20, 235]
    return frame


class Angular(unittest.TestCase):
    def test_exact_bounds(self):
        gap, near = .03, 2.
        alpha = 2.*np.arcsin(.5*gap)
        far = .025+near*(np.cos(alpha)+np.sin(alpha)/np.tan(np.deg2rad(20.)))
        self.assertTrue(graph._connected(near, far, gap, .12, near))
        self.assertFalse(graph._connected(near, far+1.e-6, gap, .12, near))
        self.assertTrue(graph._connected(near, near+.025, 0., .01, near))
        self.assertFalse(graph._connected(near, near+.025001, 0., .01, near))
        self.assertTrue(graph._connected(near, near, .06, .42, near))
        self.assertFalse(graph._connected(near, near, .060001, .42, near))

    def test_original_laser_precedes_depth(self):
        with patch.object(single, "supplement", side_effect=AssertionError("depth was consulted")):
            for z in (1.1, 2.4, 10., 30.):
                view = _sphere(z)
                value, record = measured(view, native=object())
                self.assertEqual(value.reason, "beam_laser")
                self.assertGreaterEqual(value.support, 7)
                self.assertGreaterEqual(len(record["laser"]["visible_rows"]), 7)
                # Include the displaced laser and the measured back wall.
                self.assertGreater(value.range_m(view.camera), .80*z)
                self.assertLess(value.range_m(view.camera), z)
        self.assertIs(beam.supplement(value, None, object()), value)
        with self.assertRaises(TypeError):
            beam.estimate(view, others=())

    def test_no_stale_or_second_echo_including_out_of_frame(self):
        for view in (_rig([]), _rig(_grid(), age=200_000_001), _rig([(248., 255., 5.)]*45)):
            self.assertIsNone(measured(view)[0].surface_enu)
        base = _rig(_grid(), age=200_000_000)
        self.assertIsNotNone(measured(base)[0].surface_enu)
        scan = base.scans[-1]
        rays = scan.points_enu-scan.origin
        # All very close first returns are behind the camera but in front
        # of the farther apparent target along the physical laser beams.
        close = scan.origin+rays*(.42/np.linalg.norm(rays, axis=1))[:, None]
        mixed = replace(scan, points_enu=np.vstack([scan.points_enu, close, scan.points_enu]))
        self.assertIsNone(measured(replace(base, scans=(mixed,)))[0].surface_enu)
        self.assertEqual(measured(_rig(_grid()[::-1]*4))[0], measured(base)[0])

    def test_visibility_order_before_any_occlusion(self):
        view = _rig(_grid(2.5, 11., 6))
        clear, pa = measured(view)
        shape = [[-4., .21], [4., .21], [0., -3.25]]
        for ratio in (.65, .8, .90):
            covered = _add(view, clear.surface_enu, shape, ratio)
            result, pb = measured(covered)
            record = pb["laser"]
            self.assertEqual(record["shortlist"], pa["laser"]["shortlist"])
            self.assertEqual(record["selected_rank"], 1)
            self.assertTrue(record["visibility"][0]["covered"])
            self.assertEqual(record["selected_row"], record["shortlist"][1])
            self.assertEqual(clear.surface_enu[-1], result.surface_enu[-1])
        # The first 11 are frozen. One lucky survivor cannot promote a sheet.
        with patch.object(single, "_occluded", side_effect=[True]*10+[False]) as check:
            self.assertIsNone(beam.laser(view).surface_enu)
            self.assertEqual(check.call_count, 11)

    def test_interleaving_spacing_phase_and_rotation(self):
        rng = np.random.default_rng(534)
        for step, period in ((3, 2), (5, 3), (7, 4), (9, 4)):
            for phase in range(period):
                for mode in ("stripe", "diagonal", "block"):
                    hits = []
                    for u, v, z in _grid(2.5, 10., step):
                        i, j = int((u-170)/step), int((v-170)/step)
                        k = {"stripe": i, "diagonal": i+j, "block": i//2+j//2}[mode]
                        if z == 2.5 and (k+phase) % period == 0:
                            z = 4.1
                        u, v = np.array([u, v])+rng.uniform(-.12, .12, 2)
                        hits.append((u, v, z))
                    view = _rig(hits)
                    scan = view.scans[0]
                    r = cv2.Rodrigues(rng.normal(0., 1., 3))[0]
                    t = rng.uniform(-30., 30., 3)
                    moved = replace(view, camera=replace(view.camera, origin=t, optical_to_enu=r),
                                    scans=(replace(scan, origin=scan.origin@r.T+t,
                                                   points_enu=scan.points_enu@r.T+t),))
                    self.assertIsNone(measured(moved)[0].surface_enu, (step, phase, mode))

    def test_wall_tilt_clipping_and_two_real_objects(self):
        for slope in (-.003, 0., .003):
            data = [(u+.23, v+.41, 3.7/(1.+slope*(u-250))) for u in range(150, 350, 5)
                    for v in range(170, 345, 6)]
            self.assertIsNone(measured(_rig(data), _image())[0].surface_enu)
        pair = [(u+.2, v+.3, (4. if u < 256 else 8.) if
                 180 < u < 330 and 195 < v < 297 and not 249 < u < 262 else 35.)
                for u in range(101, 410, 6) for v in range(91, 354, 6)]
        self.assertIsNone(measured(_rig(pair, (165, 185, 346, 310)), _image())[0].surface_enu)
        clipped = [(u+.2, v+.3, 3.6 if u < 68 and 184 < v < 276 else 14.)
                   for u in range(-95, 175, 6) for v in range(91, 354, 6)]
        left = _rig(clipped, (0, 164, 80, 296))
        right = _rig([(511.-x, y, z) for x, y, z in clipped], (432, 164, 512, 296))
        a, b = measured(left)[0], measured(right)[0]
        if a.surface_enu is not None:
            self.assertAlmostEqual(a.range_m(left.camera), b.range_m(right.camera), delta=.12)
        else:
            self.assertIsNone(b.surface_enu)


class Color(unittest.TestCase):
    def test_tiny_real_patch_false_contours_glare_and_texture(self):
        view = _sparse()
        image = np.full((512, 512, 3), 88, np.uint8)
        image[248:263, 248:263] = [10, 20, 240]
        self.assertEqual(measured(view, image)[0].support, 3)
        for n in (1, 2):
            bright = np.full_like(image, 88)
            for x, y in ((250, 250), (259, 251), (254, 260)):
                bright[y:y+n, x:x+n] = [10, 20, 240]
            self.assertIsNone(measured(view, bright)[0].surface_enu)
        stripe = np.full_like(image, 88)
        stripe[:, 248:263] = [10, 20, 240]
        shadow = np.full_like(image, 88)
        shadow[248:263, 248:263] = 230
        low = np.full_like(image, 88)
        low[248:263, 248:263] = [88, 90, 92]
        repeated = image.copy()
        repeated[228:243, 248:263] = [10, 20, 240]
        for rgb in (None, shadow, stripe, low, repeated, np.full_like(image, 128)):
            self.assertIsNone(measured(view, rgb)[0].surface_enu)
        rng = np.random.default_rng(623482)
        for size in (6, 16, 47, 512):
            pixels = rng.integers(0, 256, (size, size, 3), dtype=np.uint8)
            self.assertIsNone(measured(view, cv2.resize(pixels, (512, 512)))[0].surface_enu)

    def test_drift_no_history_votes_from_repeated_or_displaced_directions(self):
        view = _sparse()
        scan = view.scans[-1]
        def prior(dx, age):
            points = scan.points_enu.copy()
            points[:, 0] += dx*points[:, 2]/256.
            return replace(scan, points_enu=points, stamp_ns=scan.stamp_ns-age)
        for shifts in ((0., 0.), (3., 2.), (2., 2.)):
            history = (prior(shifts[0], 200_000_000), prior(shifts[1], 100_000_000), scan)
            self.assertIsNone(measured(replace(view, scans=history))[0].surface_enu)
        stable = replace(view, scans=(prior(-1.3, 200_000_000), prior(1.3, 100_000_000), scan))
        self.assertIsNotNone(measured(stable)[0].surface_enu)


class Native(unittest.TestCase):
    def test_near_real_depth_colour_and_corroboration(self):
        image = _image()
        measured_z = roof(np.nan)
        empty, _ = measured(VIEW, native=packet(measured_z))
        self.assertIsNone(empty.surface_enu)
        actual, proof = measured(VIEW, image, packet(measured_z))
        self.assertEqual(actual.reason, "beam_native_color_uncovered")
        self.assertGreaterEqual(proof["near"]["native_color"]["iou"], .70)
        for value in (-.5, .20, 3.0001, 47., np.nan, np.inf):
            self.assertEqual(measured(VIEW, image, packet(roof(value)))[0], actual)
        self.assertEqual(measured(VIEW, None, packet(plane()))[0].source, "near_depth")
        pair = measured(laser(samples(plane())), None, packet(plane()))[0]
        self.assertEqual(pair.reason, "near_paired_laser")

    def test_unrelated_background_vs_actual_crossing(self):
        hits = samples(np.where(((U+V)//4)%2, 4.1, 8.)*SCALE, (96, 161), (100, 157), 4)
        denied, a = measured(laser(hits), None, packet(plane()))
        self.assertIsNone(denied.surface_enu)
        self.assertEqual(a["near"]["near"], "physical_contradiction")
        accepted, b = measured(laser(hits, offset=(1.6, .08, -1.)), None, packet(plane()))
        self.assertEqual(accepted.reason, "single_native_uncovered")
        self.assertEqual(b["laser"]["decision"], "interleaved_beams")
        self.assertEqual(b["near"]["crossed"], 0)

    def test_near_noise_repeated_and_displaced_outline(self):
        image, d = _image(), roof(np.nan)
        rng = np.random.default_rng(901)
        clipped = d.copy()
        clipped[BODY] = np.minimum(3., clipped[BODY]*1.7)
        cut = d.copy()
        cut[112:137, 103:119] = np.nan
        for dep in (plane(np.nan), plane(np.nan)+rng.normal(0., .001, d.shape), clipped, cut,
                    np.roll(d, 8, 1), np.full_like(d, 1.4), rng.normal(1.4, .00025, d.shape)):
            self.assertIsNone(measured(VIEW, image, packet(dep))[0].surface_enu)
        shadow = np.full_like(image, 40)
        shadow[198:314, 184:332] = 154
        open_edge = image.copy()
        open_edge[198:314, 332:] = [10, 20, 235]
        repeated = image.copy()
        repeated[110:190, 200:290] = [10, 20, 235]
        bands = image.copy()
        bands[:, ::6] = [10, 20, 235]
        for rgb in (shadow, open_edge, repeated, bands, np.roll(image, 16, 0)):
            self.assertIsNone(measured(VIEW, rgb, packet(d))[0].surface_enu)


if __name__ == "__main__":
    unittest.main()
