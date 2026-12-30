import unittest
from unittest.mock import patch

import numpy as np

from navigation_core.outdoor.contracts import CameraModel, Cloud, TargetView
from navigation_core.outdoor.ranging import estimate, near_depth


def scene(depth, box=(625, 375, 875, 625), scans=()):
    camera = CameraModel(10_000_000_000, 512, 512,
                         [[256, 0, 256], [0, 256, 256], [0, 0, 1]], [2, -3, 5],
                         [[1, 0, 0], [0, 0, 1], [0, -1, 0]], "front")
    return TargetView(camera, box, scans, depth)


def image(value):
    return np.full((512, 512), value, dtype=np.float32)


class NearFieldTests(unittest.TestCase):
    def test_inclusive_bounds_and_slant_not_z(self):
        for distance in (.3, 1.75, 3.):
            target = scene(image(distance))
            result = near_depth(target)
            self.assertEqual(result.source, "near_depth")
            self.assertAlmostEqual(result.range_m(target.camera), distance, places=6)
            ray = np.array([1., 2., 0.]) / np.sqrt(5.)
            np.testing.assert_allclose(result.surface_enu, target.camera.origin + distance * ray)
            self.assertIsNone(result.center_enu)
            self.assertGreater(result.support, 100)
            self.assertGreater(result.confidence, .5)

    def test_perspective_plane_and_invalid_corner(self):
        u, v = np.meshgrid(np.arange(512), np.arange(512))
        depth = 2. * np.sqrt(1. + ((u - 256) / 256) ** 2 + ((v - 256) / 256) ** 2)
        depth[205:220, 332:359] = np.nan
        result = near_depth(scene(depth))
        np.testing.assert_allclose(result.surface_enu, (3., -1., 5.), atol=1e-5)

    def test_missing_invalid_far_and_tiny_boxes(self):
        self.assertEqual(near_depth(scene(None)).reason, "missing_depth")
        for value in (-1., 0., .29999, 3.0001, 25., np.inf, -np.inf, np.nan):
            result = near_depth(scene(image(value)))
            self.assertIsNone(result.surface_enu)
            self.assertEqual(result.confidence, 0.)
        tiny = scene(image(1.), (500, 500, 503, 503))
        self.assertEqual(near_depth(tiny).reason, "depth_box_too_small")

    def test_isolated_near_returns_do_not_trigger_fallback(self):
        for invalid in (np.nan, 40.):
            sparse = image(invalid)
            sparse[254:259, 381:386] = 1.5
            branch = image(invalid)
            branch[:, 379:390] = .9
            centre = image(invalid)
            centre[224:288, 352:416] = 2.
            for depth in (sparse, branch, centre):
                result = near_depth(scene(depth))
                self.assertIsNone(result.surface_enu)
                self.assertEqual(result.reason, "insufficient_near_pixels")

    def test_fragmentation_and_inconsistent_depth(self):
        strips = image(1.8)
        strips[:, ::10] = np.nan
        self.assertEqual(near_depth(scene(strips)).reason, "fragmented_near_depth")
        split = image(1.)
        split[:, 384:] = 2.6
        self.assertEqual(near_depth(scene(split)).reason, "inconsistent_near_depth")

    def test_broad_vertical_occluder_and_central_hole(self):
        branch = image(30.)
        branch[:, 356:412] = 1.25
        self.assertEqual(near_depth(scene(branch)).reason, "fragmented_near_depth")
        hole = image(2.)
        hole[243:270, 371:398] = np.nan
        self.assertEqual(near_depth(scene(hole)).reason, "no_central_depth")


class FallbackTests(unittest.TestCase):
    def test_consistent_false_near_image_cannot_override_reliable_far_laser(self):
        cam = scene(None).camera
        points = [[x, 29., z] for x in (17., 18., 19.) for z in (4., 5., 6.)]
        scans = (Cloud(cam.stamp_ns, points, [2., -3., 4.92]),)
        original = scene(None, scans=scans)
        false_near = scene(image(1.25), scans=scans)
        self.assertAlmostEqual(near_depth(false_near).range_m(cam), 1.25)
        for base in ("R1", "R2", "R3", "R4", "R5"):
            expected = estimate(original, base)
            actual = estimate(false_near, "R7", base=base)
            self.assertGreater(expected.range_m(cam), 35.)
            self.assertIsNotNone(actual.surface_enu)
            self.assertEqual(actual, expected)

    def test_valid_laser_never_queries_or_changes_with_depth(self):
        cam = scene(None).camera
        cluster = np.array([[x, 13., z] for x in (9.5, 10., 10.5) for z in (4.5, 5., 5.5)])
        scans = (Cloud(cam.stamp_ns, cluster, [2., -3., 4.92]),)
        laser_only = scene(None, scans=scans)
        contradictory = scene(image(1.2), scans=scans)
        self.assertEqual(near_depth(contradictory), near_depth(scene(image(1.2))))
        for base in ("R1", "R2", "R3", "R4", "R5"):
            reference = estimate(laser_only, base)
            self.assertGreater(reference.range_m(cam), 15.)
            with patch("navigation_core.outdoor.ranging.near_depth",
                       side_effect=AssertionError("laser measurement must take precedence")):
                for depth in (None, image(1.2), image(90.), image(np.nan)):
                    target = scene(depth, scans=scans)
                    self.assertEqual(estimate(target, "R7", base=base), reference)
                    self.assertEqual(estimate(target, base), reference)

    def test_fallback_and_dual_rejection_are_auditable(self):
        target = scene(image(2.5))
        fallback = estimate(target, "R7")
        self.assertAlmostEqual(fallback.range_m(target.camera), 2.5)
        self.assertEqual(fallback.source, "near_depth")
        self.assertEqual(fallback.reason, "near_depth_fallback:no_scan")
        for depth, why in ((None, "missing_depth"), (image(3.01), "insufficient_near_pixels")):
            rejected = estimate(scene(depth), "R7")
            self.assertIsNone(rejected.surface_enu)
            self.assertEqual(rejected.confidence, 0.)
            self.assertEqual(rejected.reason, "lidar:no_scan|near_depth:" + why)

    def test_expired_laser_cannot_supply_a_coordinate(self):
        cam = scene(None).camera
        expired = Cloud(cam.stamp_ns - 200_000_001, [[10., 13., 5.]], [2., -3., 4.92])
        result = estimate(scene(image(2.), scans=(expired,)), "R7")
        self.assertAlmostEqual(result.range_m(cam), 2.)
        self.assertEqual(result.reason, "near_depth_fallback:unsynchronized_scan")
        far = estimate(scene(image(5.), scans=(expired,)), "R7")
        self.assertIsNone(far.surface_enu)
        self.assertIn("unsynchronized_scan", far.reason)

    def test_base_is_fixed_and_cannot_recurse(self):
        cam = scene(None).camera
        single = Cloud(cam.stamp_ns, [[10., 13., 5.]], [2., -3., 4.92])
        view = scene(image(1.), scans=(single,))
        self.assertEqual(estimate(view, "R7", base="R1"), estimate(view, "R1"))
        self.assertEqual(estimate(view, "R7", base="R2").reason,
                         "near_depth_fallback:insufficient_support")
        self.assertEqual(estimate(view, "R7").reason,
                         "near_depth_fallback:no_supported_cluster")
        for bad in ("R0", "R6", "R7", "unknown"):
            with self.assertRaises(ValueError):
                estimate(view, "R7", base=bad)


if __name__ == "__main__":
    unittest.main()
