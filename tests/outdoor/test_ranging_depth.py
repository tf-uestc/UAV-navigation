import unittest

import numpy as np

from navigation_core.outdoor.contracts import CameraModel, TargetView
from navigation_core.outdoor._ranging_depth import near_depth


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


if __name__ == "__main__":
    unittest.main()
