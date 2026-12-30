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


def grid(lo, hi, step, depth):
    return [(u, v, depth) for u in range(lo, hi, step) for v in range(lo, hi, step)]


class ClusterTests(unittest.TestCase):
    def test_collar_background_and_foreground_branch(self):
        wall = grid(156, 360, 8, 26.)
        target = grid(232, 281, 12, 12.)
        twig = [(257, v, 3.) for v in range(208, 306, 3)]
        scene = view(wall + twig + target)
        self.assertGreater(estimate(scene, "R1").range_m(scene.camera), 24.)
        for mode in ("R3", "R4", "R5"):
            result = estimate(scene, mode)
            self.assertEqual(result.support, len(target))
            self.assertEqual(result.surface_enu, (2., 9., 5.))
            self.assertAlmostEqual(result.range_m(scene.camera), 12.)
            self.assertEqual(estimate(view(wall), mode).reason, "background_continuation")
            repeated = view(wall + target + twig + [twig[2]] * 100 + [target[0]] * 80)
            self.assertEqual(estimate(repeated, mode), result)

    def test_tiny_distant_goal_with_two_rays(self):
        target = [(254, 256, 40.), (258, 256, 40.)]
        small = (490, 490, 510, 510)
        for mode in ("R3", "R4", "R5"):
            result = estimate(view(target + grid(249, 265, 2, 55.), small), mode)
            self.assertEqual(result.support, 2)
            self.assertAlmostEqual(result.range_m(camera()), 40., delta=.002)
            self.assertIsNone(result.center_enu)
            self.assertIsNone(estimate(view(target, BOX), mode).surface_enu)
            self.assertIsNone(estimate(view(target[:1], small), mode).surface_enu)

    def test_disconnected_and_peripheral_rejected(self):
        for samples in ([(215, 256, 10), (256, 256, 10), (298, 256, 10)],
                        [(199, 201, 6), (202, 206, 6), (201, 211, 6)]):
            self.assertEqual(estimate(view(samples), "R3").reason, "no_supported_cluster")

    def test_sparse_branch_continues_outside_tiny_box(self):
        tiny = (480, 480, 520, 520)
        branch = [(256, v, 4.) for v in (242, 251, 260, 269)]
        target = [(251, 257, 23.), (261, 257, 23.)]
        self.assertIsNone(estimate(view(branch, tiny), "R3").surface_enu)
        result = estimate(view(branch + target, tiny), "R3")
        self.assertAlmostEqual(result.range_m(camera()), 23., delta=.01)

    def test_box_uses_observed_extents_and_returns_an_actual_hit(self):
        # Oblique facade. The detector centre is biased to the right.
        samples = [(256 + x * 256 / (12 + .25 * x), 256 - z * 256 / (12 + .25 * x),
                    12 + .25 * x)
                   for x in np.linspace(-1.2, 1.2, 9) for z in np.linspace(-.75, .75, 5)]
        scene = view(samples, (400, 375, 650, 625))
        simple = estimate(scene, "R3")
        self.assertIsNone(simple.center_enu)
        self.assertGreater(simple.surface_enu[0], 2.3)
        for mode in ("R4", "R5"):
            result = estimate(scene, mode)
            np.testing.assert_allclose(result.center_enu, (2., 9., 5.), atol=1e-4)
            self.assertTrue(np.any(np.all(scene.scans[0].points_enu == result.surface_enu, axis=1)))
            self.assertAlmostEqual(result.range_m(scene.camera), 12., delta=.01)

    def test_collinear_returns_do_not_imply_a_volume(self):
        line = [(u, 256, 8.) for u in range(230, 281, 5)]
        result = estimate(view(line), "R4")
        self.assertIsNotNone(result.surface_enu)
        self.assertIsNone(result.center_enu)


class FusionTests(unittest.TestCase):
    def test_camera_yaw_and_enu_translation_preserve_measurement(self):
        scans = (scan(grid(236, 279, 8, 8.), 400_000_000, [1., -4., 4.92]),
                 scan(grid(240, 273, 8, 8.), 50_000_000))
        original = TargetView(camera(), BOX, scans)
        yaw = np.array([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]])
        translation = np.array([40., -20., 8.])
        cam = original.camera
        aligned = CameraModel(cam.stamp_ns, cam.width, cam.height, cam.K,
                              yaw @ cam.origin + translation, yaw @ cam.optical_to_enu, "rotated")
        shifted = tuple(Cloud(s.stamp_ns, s.points_enu @ yaw.T + translation,
                              yaw @ s.origin + translation) for s in scans)
        moved = TargetView(aligned, BOX, shifted)
        for mode in ("R3", "R4", "R5"):
            before, after = estimate(original, mode), estimate(moved, mode)
            self.assertAlmostEqual(before.range_m(cam), after.range_m(aligned))
            np.testing.assert_allclose(after.surface_enu, yaw @ before.surface_enu + translation)
            if mode != "R3":
                np.testing.assert_allclose(after.center_enu, yaw @ before.center_enu + translation)

    def test_sparse_moving_sensor_reprojects_enu_at_camera_time(self):
        for origins in (((2., -3., 4.92),) * 3,
                        ((1., -4., 4.8), (1.5, -3.5, 4.85), (2., -3., 4.92))):
            scans = (scan([(244, 256, 12.)], 1_000_000_000, origins[0]),
                     scan([(256, 262, 12.)], 500_000_000, origins[1]),
                     scan([(266, 256, 12.)], 100_000_000, origins[2]))
            scene = TargetView(camera(), BOX, scans)
            for mode in ("R1", "R2", "R3", "R4"):
                self.assertEqual(estimate(scene, mode),
                                 estimate(TargetView(camera(), BOX, scans[-1:]), mode))
            self.assertIsNone(estimate(scene, "R3").surface_enu)
            fused = estimate(scene, "R5")
            self.assertEqual(fused.support, 3)
            self.assertAlmostEqual(fused.range_m(scene.camera), 12., delta=.01)
            old = scan([(244, 256, 12.)], 1_000_000_001, origins[0])
            stale = TargetView(camera(), BOX, (old,) + scans[1:])
            self.assertIsNone(estimate(stale, "R5").surface_enu)

    def test_old_target_cannot_replace_a_new_one(self):
        history = scan(grid(200, 315, 5, 19.), 400_000_000)
        recent = scan(grid(240, 273, 8, 8.), 10_000_000)
        scene = TargetView(camera(), BOX, (history, recent))
        self.assertEqual(estimate(scene, "R5").range_m(scene.camera), 8.)
        empty = TargetView(camera(), BOX, (history, scan([])))
        self.assertEqual(estimate(empty, "R5").reason, "no_fresh_support")
        incompatible = TargetView(camera(), BOX, (history, scan([(256, 256, 7.)])))
        self.assertIsNone(estimate(incompatible, "R5").surface_enu)

    def test_static_duplicates_cannot_manufacture_support(self):
        scans = tuple(scan([(256, 256, 10.)], i * 100_000_000) for i in reversed(range(10)))
        self.assertIsNone(estimate(TargetView(camera(), BOX, scans), "R5").surface_enu)

    def test_same_depth_distractor_and_historical_bridge_cannot_replace_anchor(self):
        current = scan([(u, 256, 12.) for u in (234, 235, 236, 282)])
        anchor = estimate(TargetView(camera(), BOX, (current,)), "R4")
        self.assertEqual(anchor.support, 3)
        right = [(275, 245, 12.), (275, 267, 12.)]
        bridge = [(u, 256, 12.) for u in (248, 252, 256, 260, 264, 268)]
        for old in (right, right + bridge):
            target = TargetView(camera(), BOX, (scan(old, 150_000_000), current))
            fused = estimate(target, "R5")
            self.assertEqual(fused, anchor)

    def test_anchor_recruits_adjacent_returns_but_not_a_chain(self):
        current = scan([(u, 256, 12.) for u in (234, 235, 236)])
        near = [(234, 248, 12.), (235, 264, 12.)]
        far = [(u, 256, 12.) for u in range(268, 305, 2)]
        nearby = TargetView(camera(), BOX, (scan(near, 150_000_000), current))
        fused = estimate(nearby, "R5")
        self.assertEqual(fused.support, 5)
        self.assertIsNotNone(fused.center_enu)
        chain = near + [(252, 256, 12.), (260, 256, 12.)] + far
        scene = TargetView(camera(), BOX, (scan(chain, 150_000_000), current))
        self.assertEqual(estimate(scene, "R5").support, 7)

    def test_sparse_current_scan_cannot_borrow_an_old_distant_component(self):
        chain = [(280, 256, 12.), (256, 256, 12.), (236, 256, 12.)]
        history = scan(grid(210, 240, 5, 12.) + chain, 800_000_000)
        sparse = scan([(296, 256, 12.)])
        self.assertIsNone(estimate(TargetView(camera(), BOX, (history, sparse)), "R5").surface_enu)
        opposite = scan([(234, 256, 12.), (282, 256, 12.)])
        shared = scan([(256, v, 12.) for v in range(244, 270, 4)], 100_000_000)
        ambiguous = TargetView(camera(), BOX, (shared, opposite))
        self.assertIsNone(estimate(ambiguous, "R5").surface_enu)

    def test_older_supplemental_evidence_is_less_confident(self):
        current = scan([(256, 256, 12.)])
        old = [(248, 247, 12.), (264, 265, 12.), (248, 265, 12.), (264, 247, 12.)]
        scores = []
        for age in (100_000_000, 800_000_000):
            result = estimate(TargetView(camera(), BOX, (scan(old, age), current)), "R5")
            self.assertEqual(result.support, 5)
            scores.append(result.confidence)
        self.assertGreater(scores[0], scores[1])


if __name__ == "__main__":
    unittest.main()
