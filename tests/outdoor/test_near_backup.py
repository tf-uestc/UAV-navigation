"""Native near-range and projected-return fixtures, independent of field data."""
from dataclasses import replace
import unittest

import numpy as np

from navigation_core.outdoor.contracts import CameraModel, Cloud, Estimate, TargetView
from navigation_core.outdoor.near_backup import supplement


STAMP = 4_000_000_000
K = np.array([[256., 0., 255.5], [0., 256., 255.5], [0., 0., 1.]])
RGB = CameraModel(STAMP, 512, 512, K, [42., -30., 3.],
                  [[0., 0., 1.], [1., 0., 0.], [0., 1., 0.]], "front")
NATIVE = replace(RGB, width=256, height=256,
                 K=[[128., 0., 127.5], [0., 128., 127.5], [0., 0., 1.]])
BOX = tuple(v*1000./256. for v in (80, 80, 176, 176))
VIEW = TargetView(RGB, BOX, ())
EMPTY = Estimate(None, None, "lidar+rgb_parallax", 0., 0, "no_surface")
V, U = np.indices((256, 256))
SCALE = np.sqrt(1. + ((U-127.5)/128.)**2 + ((V-127.5)/128.)**2)
BODY = (slice(99, 157), slice(92, 166))
THIN = (slice(96, 160), slice(122, 134))


def packet(depth):
    return TargetView(NATIVE, BOX, (), depth)


def surface(region=BODY, background=47., slope=.009, z=1.5):
    depth = np.broadcast_to(background, U.shape).astype(float).copy()
    actual = (z + slope*(U-128.) + .0035*(V-128.)) * SCALE
    depth[region] = actual[region]
    return depth


def lidar(points, age=50_000_000):
    xyz = [NATIVE.origin + NATIVE.rays([u, v])*d for u, v, d in points]
    return replace(VIEW, scans=(Cloud(STAMP-age, xyz, NATIVE.origin + [0., 0., -.08]),))


class NearBackupTests(unittest.TestCase):
    def test_valid_baselines_are_untouched_even_before_inspecting_packets(self):
        for source in ("lidar", "rgb_parallax", "other"):
            for confidence in (.1, .99):
                before = Estimate((60., 0., 2.), None, source, confidence, 1, "measured")
                self.assertIs(supplement(before, VIEW, packet(surface())), before)
                self.assertIs(supplement(before, None, None), before)

    def test_empty_far_invalid_and_below_minimum(self):
        for depth in (None, np.zeros(U.shape), np.full(U.shape, 47.), np.full(U.shape, np.nan),
                      np.full(U.shape, np.inf), np.full(U.shape, .2999), np.full(U.shape, 3.001)):
            result = supplement(EMPTY, VIEW, packet(depth))
            self.assertIsNone(result.surface_enu)
            self.assertIn(EMPTY.reason, result.reason)
        self.assertIsNone(supplement(EMPTY, VIEW, None).surface_enu)

    def test_constant_and_jittered_spoofs_even_with_laser_agreement(self):
        rng = np.random.default_rng(19)
        support = lidar([(125, 125, 1.4), (130, 132, 1.4)])
        for sigma in (0., 1.e-6, .0005, .002):
            for localized in (False, True):
                depth = 1.4 + rng.normal(0., sigma, U.shape)
                if localized:
                    only = np.full(U.shape, np.nan)
                    only[BODY] = depth[BODY]
                    depth = only
                out = supplement(EMPTY, support, packet(depth))
                self.assertIsNone(out.surface_enu, (sigma, localized, out))

    def test_alignment_and_provenance(self):
        observation = packet(surface())
        for cam in (RGB, replace(NATIVE, name="wrong"), replace(NATIVE, stamp_ns=STAMP+20_000_001),
                    replace(NATIVE, stamp_ns=STAMP-20_000_001),
                    replace(NATIVE, origin=NATIVE.origin+[0., 0., .001]),
                    replace(NATIVE, optical_to_enu=np.eye(3)),
                    replace(NATIVE, K=[[128., 0., 128.], [0., 128., 128.], [0., 0., 1.]])):
            depth = np.ones((cam.height, cam.width), np.float32)
            out = supplement(EMPTY, VIEW, TargetView(cam, BOX, (), depth))
            self.assertTrue(out.reason.endswith("unaligned_native_depth"), out)
        cloud = lidar([(127, 127, 1.6)]).scans
        for wrong in (replace(observation, box=(0., 0., 500., 500.)),
                      replace(observation, scans=cloud)):
            self.assertTrue(supplement(EMPTY, VIEW, wrong).reason.endswith("unaligned_native_depth"))

    def test_changing_invalid_far_values_has_no_effect(self):
        results = [supplement(EMPTY, VIEW, packet(surface(background=far)))
                   for far in (np.nan, 0., .15, 3.01, 47., np.inf)]
        self.assertIsNotNone(results[0].surface_enu)
        self.assertTrue(all(result == results[0] for result in results))

    def test_relief_and_both_directions_of_scatter_use_a_measured_pixel(self):
        # A tilted connected surface spans more than half a metre in the box.
        rng = np.random.default_rng(22)
        d = surface(background=2.45*SCALE)
        scatter = rng.random(U.shape)
        d[scatter < .018] = .67
        d[scatter > .98] = 2.9
        d[128, 128] = .37
        native = packet(d)
        out = supplement(EMPTY, VIEW, native)
        self.assertIsNotNone(out.surface_enu, out)
        self.assertTrue(out.reason.startswith("near_depth_fallback:localized:"))
        self.assertEqual(out.source, "near_depth")
        self.assertIsNone(out.center_enu)
        self.assertAlmostEqual(out.range_m(RGB), 1.5, delta=.08)
        uv, _ = NATIVE.project(out.surface_enu)
        u, v = np.rint(uv).astype(int)
        np.testing.assert_allclose(uv, [u, v], atol=1.e-6)
        self.assertAlmostEqual(out.range_m(RGB), float(native.depth_m[v, u]), places=6)

    def test_sloping_background_and_support_outside_the_detector(self):
        ground = SCALE / (.67 + .0022*(V-128.) + .001*(U-128.))
        for depth in (ground, 1.4*SCALE, surface((slice(2, 50), slice(20, 70))),
                      surface((slice(65, 90), slice(70, 130)))):
            out = supplement(EMPTY, VIEW, packet(depth))
            self.assertIsNone(out.surface_enu, out)

    def test_limit_cannot_turn_a_featureless_wall_into_a_target(self):
        for z in (2.82, 2.85, 2.90, 2.95, 2.97):
            d = z * SCALE
            for outside in (np.nan, 47.):
                out = supplement(EMPTY, VIEW, packet(np.where(d > 3., outside, d)))
                self.assertIsNone(out.surface_enu, out)
                self.assertTrue(out.reason.endswith("near_limit_cutoff"), out)

    def test_narrow_near_surface_needs_two_independent_current_returns(self):
        d = surface(THIN)
        a, b = (126, 121, d[121, 126]), (130, 135, d[135, 130])
        for view in (VIEW, lidar([a]*50), lidar([a, b], age=200_000_001),
                     lidar([a, (126.1, 121.1, a[2])])):
            out = supplement(EMPTY, view, packet(d))
            self.assertIsNone(out.surface_enu, out)
        good = supplement(EMPTY, lidar([a, b]), packet(d))
        self.assertIsNotNone(good.surface_enu, good)
        self.assertIn("laser_verified", good.reason)
        self.assertAlmostEqual(good.range_m(RGB), 1.5, delta=.08)
        self.assertEqual(good, supplement(EMPTY, lidar([b, a, a, a]), packet(d)))

    def test_interior_laser_conflict_is_not_outvoted_by_duplicates(self):
        d = surface()
        a, b = (126, 121, d[121, 126]), (130, 135, d[135, 130])
        for observed in (.6, 2.4, 17.):
            out = supplement(EMPTY, lidar([a, b]*25 + [(129, 130, observed)]), packet(d))
            self.assertIsNone(out.surface_enu, out)
            self.assertTrue(out.reason.endswith("near_lidar_conflict"), out)

    def test_dense_return_consensus_tolerates_isolated_scatter_only(self):
        d = surface()
        grid = [(x, y, d[y, x]) for x in range(112, 145, 6) for y in range(112, 145, 6)]
        out = supplement(EMPTY, lidar(grid + [(129, 128, .8)]*20), packet(d))
        self.assertIsNotNone(out.surface_enu, out)
        self.assertIn("laser_verified", out.reason)
        opposed = [(x, 128, .8) for x in range(122, 134)]
        self.assertIsNone(supplement(EMPTY, lidar(grid + opposed), packet(d)).surface_enu)

    def test_measurements_near_both_limits_and_an_off_axis_patch(self):
        for z in (.45, 2.81):
            d = surface(slope=.001, z=z)
            out = supplement(EMPTY, VIEW, packet(d))
            self.assertIsNotNone(out.surface_enu, out)
            self.assertAlmostEqual(out.range_m(RGB), z, delta=.04)
        d = np.full(U.shape, 47.)
        d[50:100, 32:92] = (1.2*SCALE)[50:100, 32:92]
        box = tuple(v*1000./256. for v in (22, 35, 102, 115))
        out = supplement(EMPTY, replace(VIEW, box=box), replace(packet(d), box=box))
        self.assertIsNotNone(out.surface_enu, out)
        self.assertAlmostEqual(out.range_m(RGB), 1.2*SCALE[75, 62], delta=.035)
        self.assertAlmostEqual(float(NATIVE.project(out.surface_enu)[1]), 1.2, places=5)

    def test_no_central_surface_is_not_filled_from_ring(self):
        d = surface()
        d[111:146, 111:146] = np.nan
        self.assertIsNone(supplement(EMPTY, VIEW, packet(d)).surface_enu)

    def test_competing_layers_and_tiny_support_abstain(self):
        d = surface((slice(88, 168), slice(88, 126)), z=1.2)
        d = surface((slice(88, 168), slice(130, 168)), background=d, z=2.05)
        out = supplement(EMPTY, VIEW, packet(d))
        self.assertTrue(out.reason.endswith("competing_near_surfaces"), out)
        d = surface((slice(126, 131), slice(126, 131)))
        self.assertIsNone(supplement(EMPTY, VIEW, packet(d)).surface_enu)


if __name__ == "__main__":
    unittest.main()
