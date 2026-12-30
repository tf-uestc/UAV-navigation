"""F1 evaluated only on constructed sensor inputs, without target annotations."""
import math
import unittest

import numpy as np

from navigation_core.outdoor.contracts import CameraModel, Cloud, TargetView
from navigation_core.outdoor.foreground import estimate
from navigation_core.outdoor.ranging import estimate as baseline


NOW = 1_810_000_001_000_000_000
CAM = CameraModel(NOW, 512, 512, [[256, 0, 256], [0, 256, 256], [0, 0, 1]],
                  [2, -3, 5], [[1, 0, 0], [0, 0, 1], [0, -1, 0]], "front")
BOX = (375, 375, 625, 625)


def cloud(samples, age=0, origin=(2.1, -3.2, 4.92)):
    u, v, z = np.asarray(samples, dtype=float).reshape(-1, 3).T
    xyz = CAM.origin + np.column_stack(((u-256)*z/256., z, (256-v)*z/256.))
    return Cloud(NOW-age, xyz, origin)


def scene(samples, box=BOX, history=(), age=0, depth=None):
    return TargetView(CAM, box, tuple(history) + (cloud(samples, age),), depth)


def grid(lo, hi, step, z):
    return [(u, v, z) for u in range(lo, hi, step) for v in range(lo, hi, step)]


WALL = grid(156, 360, 8, 26.)
SUBJECT = grid(232, 281, 12, 12.)
TWIG = [(257, v, 3.) for v in range(208, 306, 3)]
SLOPE = [(u, v, 1./(.060 + .00030*(v-256) + .00009*(u-256)))
         for u in range(152, 361, 8) for v in range(152, 361, 8)]


class GeometryTests(unittest.TestCase):
    def test_no_scan_stale_missing_anchor_and_off_axis(self):
        self.assertEqual(estimate(TargetView(CAM, BOX, ())).reason, "no_scan")
        for frames, age in (([], 0), ([(255, 256, -5)], 0), ([(3, 2, 6)], 0),
                            (SUBJECT + WALL, 200_000_001)):
            self.assertIsNone(estimate(scene(frames, age=age)).surface_enu)
        self.assertEqual(estimate(scene(SUBJECT + WALL, age=200_000_000)).range_m(CAM), 12.)
        off = scene([(u+128, v, z) for u, v, z in WALL + SUBJECT], (625, 375, 875, 625))
        result = estimate(off)
        self.assertEqual(result.surface_enu, (8., 9., 5.))
        self.assertIsNone(result.center_enu)
        self.assertAlmostEqual(result.range_m(CAM), math.hypot(6., 12.))

    def test_wall_penetration_no_hits_or_only_one_nearer_hit(self):
        for rays in (WALL, WALL + [(256, 256, 7.)], WALL + [(256, 256, 7.)] * 80):
            result = estimate(scene(rays))
            self.assertIsNone(result.surface_enu)
            self.assertIsNone(result.center_enu)
            self.assertEqual(result.confidence, 0.)
            self.assertTrue(result.reason)

    def test_oblique_background_is_recognized_across_multiple_depths(self):
        background = scene(SLOPE)
        self.assertIsNotNone(baseline(background, "R3").surface_enu)
        self.assertEqual(estimate(background).reason, "background_continuation")
        layered = scene(SLOPE + SUBJECT)
        self.assertGreater(baseline(layered, "R3").range_m(CAM), 16.)
        self.assertEqual(estimate(layered).range_m(CAM), 12.)

    def test_noisy_perspective_continuation(self):
        rng = np.random.default_rng(105)
        u, v = rng.uniform(140., 370., size=(2, 360))
        z = (1. + rng.normal(0., .004, size=len(u)))/(.06 + .0003*(v-256) + .00009*(u-256))
        background = list(zip(u, v, z))
        self.assertIsNone(estimate(scene(background)).surface_enu)
        self.assertAlmostEqual(estimate(scene(background + SUBJECT)).range_m(CAM), 12.)

    def test_thin_branch_rejected_even_when_closest(self):
        self.assertLess(baseline(scene(WALL + TWIG), "R3").range_m(CAM), 3.1)
        self.assertEqual(estimate(scene(WALL + TWIG)).reason, "narrow_or_peripheral")
        result = estimate(scene(WALL + TWIG + SUBJECT))
        self.assertEqual(result.support, len(SUBJECT))
        self.assertEqual(result.surface_enu, (2., 9., 5.))

    def test_missing_one_sided_and_nearer_surroundings_abstain(self):
        left = [(u, v, z) for u, v, z in WALL if u < 191 and 200 <= v < 312]
        for context in ([], left, grid(167, 352, 9, 10.)):
            self.assertIsNone(estimate(scene(context + SUBJECT)).surface_enu)
        self.assertEqual(estimate(scene(SUBJECT)).reason, "missing_background")

    def test_small_target_requires_independent_2d_support_and_farther_rays(self):
        tiny = (480, 480, 520, 520)
        target = [(251, 255, 28.), (260, 255, 28.), (255, 262, 28.)]
        far = grid(227, 286, 6, 55.)
        result = estimate(scene(far + target, tiny))
        self.assertEqual(result.support, 3)
        self.assertAlmostEqual(result.range_m(CAM), 28., delta=.01)
        for rays in (far + target[:2], WALL + target,
                     far + [(250.1, 255., 28.), (250.4, 255.1, 28.), (250.9, 255.6, 28.)]):
            self.assertIsNone(estimate(scene(rays, tiny)).surface_enu)

    def test_competing_clusters_and_disconnected_speckles(self):
        other = grid(229, 283, 11, 16.)
        self.assertEqual(estimate(scene(WALL + SUBJECT + other)).reason, "ambiguous_foreground")
        points = [(219, 249, 8.), (256, 278, 8.), (293, 251, 8.)]
        self.assertIsNone(estimate(scene(WALL + points)).surface_enu)

    def test_duplicates_permutations_and_near_depth_do_not_change_measurement(self):
        reference = estimate(scene(WALL + SUBJECT + TWIG))
        points = WALL + SUBJECT + TWIG + [SUBJECT[0]]*50 + [WALL[0]]*100 + [TWIG[12]]*300
        np.random.default_rng(12).shuffle(points)
        bogus = np.full((512, 512), .6, dtype=np.float32)
        self.assertEqual(estimate(scene(points, depth=bogus)), reference)
        self.assertEqual(estimate(scene(WALL, depth=bogus)).reason, "background_continuation")

    def test_yaw_and_translation_preserve_actual_hit(self):
        initial = scene(WALL + SUBJECT)
        yaw = np.array([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]])
        shift = np.array([40., -20., 8.])
        cam = CameraModel(NOW, 512, 512, CAM.K, yaw @ CAM.origin + shift,
                          yaw @ CAM.optical_to_enu, "arbitrary")
        scan = initial.scans[-1]
        moved = Cloud(scan.stamp_ns, scan.points_enu @ yaw.T + shift, yaw @ scan.origin + shift)
        result = estimate(TargetView(cam, BOX, (moved,)))
        np.testing.assert_allclose(result.surface_enu, yaw @ estimate(initial).surface_enu + shift)
        self.assertEqual(result.range_m(cam), 12.)


class HistoryTests(unittest.TestCase):
    def test_history_requires_current_foreground_and_external_evidence(self):
        old = cloud(WALL + SUBJECT, 450_000_000)
        for current in (WALL, SUBJECT, [], [(u, v, z) for u, v, z in WALL if u < 192]):
            self.assertIsNone(estimate(scene(current, history=[old])).surface_enu)

    def test_current_hit_only_and_stamp_limits(self):
        current = WALL + [SUBJECT[7], SUBJECT[12]]
        old = cloud(WALL + SUBJECT, 1_000_000_000, origin=(1., -4., 4.92))
        sparse = scene(current, history=[old], age=65_000_000)
        result = estimate(sparse)
        self.assertGreaterEqual(result.support, 3)
        self.assertEqual(result.surface_enu, tuple(sparse.scans[-1].points_enu[-1]))
        stale = cloud(WALL + SUBJECT, 1_000_000_001)
        self.assertIsNone(estimate(scene(current, history=[stale])).surface_enu)
        repeated = [cloud(current, age * 100_000_000) for age in (4, 3, 2, 1)]
        self.assertIsNone(estimate(scene(current, history=repeated)).surface_enu)

    def test_old_chain_cannot_join_opposite_current_patches(self):
        bridge = [(u, v, 12.) for u in range(223, 291, 4) for v in (248, 256, 264)]
        current = [(u, v, 12.) for u in (220, 292) for v in (248, 256, 264)]
        old = cloud(bridge, 450_000_000)
        self.assertIsNone(estimate(scene(WALL + current, history=[old])).surface_enu)


class AppearanceTests(unittest.TestCase):
    def test_optional_color_is_neutral_without_separation_and_can_veto(self):
        target = scene(WALL + SUBJECT)
        bgr = np.full((512, 512, 3), 80, dtype=np.uint8)
        self.assertEqual(estimate(target, bgr), estimate(target))
        bgr[225:287, 225:287] = [10, 20, 220]
        self.assertEqual(estimate(target, bgr).range_m(CAM), 12.)
        self.assertIsNone(estimate(scene(WALL), bgr).surface_enu)
        self.assertIsNone(estimate(scene(SLOPE), bgr).surface_enu)
        for u, v, _ in SUBJECT:
            bgr[v, u] = 80
        self.assertEqual(estimate(target, bgr).reason, "color_disagreement")

    def test_wrong_shape_or_dtype_is_an_alignment_error(self):
        for bad in (np.zeros((512, 512, 3)), np.zeros((512, 512), dtype=np.uint8),
                    np.zeros((256, 256, 3), dtype=np.uint8)):
            with self.assertRaises(ValueError):
                estimate(scene(WALL + SUBJECT), bad)


if __name__ == "__main__":
    unittest.main()
