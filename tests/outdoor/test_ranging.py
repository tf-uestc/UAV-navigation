import math
import unittest

import numpy as np

from navigation_core.outdoor.contracts import CameraModel, Cloud, TargetView
from navigation_core.outdoor.ranging import estimate


BOX = (375, 375, 625, 625)
NOW = 1_810_000_001_000_000_000


def camera():
    return CameraModel(NOW, 512, 512, [[256, 0, 256], [0, 256, 256], [0, 0, 1]],
                       [2, -3, 5], [[1, 0, 0], [0, 0, 1], [0, -1, 0]], "front")


def scan(uvz, age_ns=0, origin=(2.1, -3.2, 4.92)):
    cam = camera()
    u, v, z = np.asarray(uvz, dtype=float).reshape(-1, 3).T
    # Direct construction in ENU for this camera, independent of project/rays.
    points = cam.origin + np.column_stack(((u - 256) * z / 256., z, (256 - v) * z / 256.))
    return Cloud(NOW - age_ns, points, origin)


def view(uvz, box=BOX, age_ns=0):
    return TargetView(camera(), box, (scan(uvz, age_ns),))


class ProjectionTests(unittest.TestCase):
    def test_off_axis_camera_slant_and_roi(self):
        target = view([(384, 256, 12), (383, 256, 12), (385, 256, 12),
                       (256, 256, 3), (384, 256, -8)], (700, 400, 800, 600))
        for mode in ("R1", "R2"):
            result = estimate(target, mode)
            self.assertEqual(result.support, 3)
            self.assertEqual(result.surface_enu, (8., 9., 5.))
            self.assertAlmostEqual(result.range_m(target.camera), math.hypot(6, 12))
            self.assertIsNone(result.center_enu)
            self.assertGreater(result.confidence, 0.)

    def test_empty_behind_off_image_and_stale(self):
        for target, reason in (
                (TargetView(camera(), BOX, ()), "no_scan"),
                (view([]), "no_visible_return"),
                (view([(256, 256, -5), (3, 3, 0), (-1, 256, 2), (512, 17, 3)],
                      (0, 0, 1000, 1000)), "no_visible_return"),
                (view([(330, 256, 8)]), "empty_box"),
                (view([(256, 256, 8)], age_ns=200_000_001), "unsynchronized_scan")):
            for mode in ("R1", "R2"):
                result = estimate(target, mode)
                self.assertEqual(result.reason, reason)
                self.assertIsNone(result.range_m(target.camera))
                self.assertEqual(result.confidence, 0.)
        fresh = view([(256, 256, 8)], age_ns=200_000_000)
        self.assertEqual(estimate(fresh, "R1").range_m(fresh.camera), 8.)

    def test_single_frame_never_uses_depth_or_older_points(self):
        target = TargetView(camera(), BOX, (scan([(256, 256, 12)], 10), scan([])),
                            np.ones((512, 512)))
        for mode in ("R1", "R2"):
            self.assertIsNone(estimate(target, mode).surface_enu)

    def test_r2_rejects_single_duplicate_and_mixed_returns(self):
        for points in ([(256, 256, 15)], [(256, 256, 15)] * 20,
                       [(196, 196, 8), (196, 200, 8), (196, 204, 8)],
                       [(242, 250, 6), (250, 250, 6), (260, 245, 14), (267, 250, 14)]):
            target = view(points)
            self.assertIsNotNone(estimate(target, "R1").surface_enu)
            self.assertIsNone(estimate(target, "R2").surface_enu)
            self.assertTrue(estimate(target, "R2").reason)

    def test_r2_robust_central_selection(self):
        center = [(u, 256, 9.) for u in (239, 247, 256, 265, 273)]
        margin = [(200, v, 22.) for v in range(200, 300, 4)]
        target = view(center + margin + [(252, 251, 2.)])
        self.assertGreater(estimate(target, "R1").range_m(target.camera), 20.)
        result = estimate(target, "R2")
        self.assertEqual(result.support, 5)
        self.assertEqual(result.range_m(target.camera), 9.)

    def test_r2_duplicates_do_not_change_depth_vote_or_support(self):
        near = [(u, 256, 8.) for u in (240, 248, 256)]
        far = [(u, 256, 16.) for u in (244, 252, 260, 268)]
        mixed = near + far
        reference = estimate(view(mixed), "R2")
        self.assertEqual(reference.reason, "mixed_depths")
        for sample in (near[0], far[0]):
            repeated = view([sample] * 30 + mixed)
            self.assertEqual(estimate(repeated, "R2"), reference)
        self.assertEqual(estimate(view(near + [near[1]] * 30), "R2"),
                         estimate(view(near), "R2"))

    def test_external_or_unknown_mode(self):
        for mode in ("R0", "R6", "bad"):
            with self.assertRaises(ValueError):
                estimate(view([]), mode)


if __name__ == "__main__":
    unittest.main()
