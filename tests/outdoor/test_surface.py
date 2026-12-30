"""Synthetic F3/F3N checks. The shared F2 fixture renders each exposure independently."""
from dataclasses import replace
import unittest

import numpy as np

from navigation_core.outdoor.contracts import Cloud, TargetView
from navigation_core.outdoor.foreground import estimate as first
from navigation_core.outdoor.parallax import estimate as second
from navigation_core.outdoor.surface import estimate

if __package__:
    from .test_parallax import BASE, LEFT, RIGHT, NOW, WALL, _plane, scene, texture
else:
    from test_parallax import BASE, LEFT, RIGHT, NOW, WALL, _plane, scene, texture


def scan(uvz, age=0):
    u, v, z = np.array(uvz).reshape(-1, 3).T
    return Cloud(NOW - age, np.column_stack(((u - 256) * z / 256., (v - 256) * z / 256., z)),
                 [0., 0., -.08])


def lidar(args, uvz, age=0, old=()):
    view, bgr, others = args
    return replace(view, scans=tuple(old) + (scan(uvz, age),)), bgr, others


def native(view, values):
    k = view.camera.K.copy()
    k[:2] /= 2.
    k[:2, 2] -= .25
    cam = replace(view.camera, K=k, width=256, height=256)
    return TargetView(cam, view.box, (), values)


def slant_plane(z=1.8):
    u, v = np.meshgrid(np.arange(256), np.arange(256))
    return z * np.sqrt(1. + ((u - 127.75) / 128.)**2 + ((v - 127.75) / 128.)**2)


def layers(near, far):
    surrounding = [(u, v, far) for u in range(200, 317, 10) for v in range(200, 317, 10)
                   if u < 208 or u > 307 or v < 208 or v > 307]
    patch = [(u, v, near) for u in range(229, 280, 10) for v in range(229, 280, 10)]
    return surrounding + patch


class SurfaceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.original = scene(12.)
        cls.color = texture(193, (-80, 40, -30))

    def test_coplanar_target_with_independent_visual_support(self):
        args = scene(12., bg=12., material=self.color)
        self.assertIsNone(second(*args).surface_enu)
        result = estimate(*args)
        self.assertEqual(result.source, "rgb_parallax")
        self.assertEqual(result.reason, "weighted_surface")
        self.assertAlmostEqual(result.range_m(BASE), 12., delta=.10)

    def test_distinctive_area_against_untracked_exterior(self):
        args = scene(12., wall=np.full_like(WALL, 128))
        self.assertIsNone(second(*args).surface_enu)
        self.assertAlmostEqual(estimate(*args).range_m(BASE), 12., delta=.10)

    def test_unmodified_wall_and_sloped_ground_do_not_create_foreground(self):
        for args in (scene(None, bg=12.), scene(None, bg=60.)):
            self.assertIsNone(estimate(*args).surface_enu)
        normal = np.array([.02, .035, .065])
        view, _, _ = self.original
        bgr = _plane(BASE, normal, WALL)[0]
        sides = [(cam, _plane(cam, normal, WALL)[0]) for cam in (LEFT, RIGHT)]
        self.assertIsNone(estimate(view, bgr, sides).surface_enu)

    def test_weak_disparity_alone_is_not_enough(self):
        args = scene(60., wall=np.full_like(WALL, 200), material=self.color)
        self.assertIsNone(estimate(*args).surface_enu)
        self.assertIsNone(estimate(*scene(90., bg=120.)).surface_enu)

    def test_actual_far_measurements_remain_eligible(self):
        for z in (25., 40., 60.):
            result = estimate(*scene(z, bg=80.))
            self.assertIsNotNone(result.surface_enu, result.reason)
            self.assertAlmostEqual(result.range_m(BASE), z, delta=.012 * z)

    def test_thin_localized_surface_verified_by_independent_laser_directions(self):
        view, image, sides = scene(12., half=np.array([5., 40.]))
        view = replace(view, box=(430., 400., 570., 600.))
        returns = [(256, v, 12.) for v in (236, 244, 252, 260, 268, 276)]
        args = lidar((view, image, sides), returns)
        self.assertIsNone(first(args[0]).surface_enu)
        result = estimate(*args)
        self.assertEqual(result.source, "lidar")
        self.assertEqual(result.reason, "parallax_verified_lidar")
        self.assertGreaterEqual(result.support, 2)
        self.assertTrue(np.any(np.all(args[0].scans[-1].points_enu == result.surface_enu, axis=1)))
        self.assertAlmostEqual(result.range_m(BASE), 12., delta=.03)

    def test_single_or_repeated_laser_pixels_never_inflate_corroboration(self):
        target = [(256, 256, 12.)]
        repeat = estimate(*lidar(self.original, target * 100, old=[scan(target, 120_000_000)]))
        self.assertEqual(repeat, estimate(*lidar(self.original, target)))
        self.assertEqual(repeat.source, "rgb_parallax")
        off = lidar(self.original, [(209, 209, 12.), (208, 209, 12.), (207, 208, 12.)])
        self.assertEqual(estimate(*off).source, "rgb_parallax")

    def test_close_current_hit_vetoes_even_a_high_score_distant_laser_patch(self):
        args = lidar(scene(60., bg=68.), layers(60., 68.) + [(256, 256, 3.)])
        original = first(args[0])
        self.assertGreater(original.confidence, .9)
        self.assertGreater(original.range_m(BASE), 59.)
        for others in (args[2], []):
            result = estimate(args[0], args[1], others)
            self.assertIsNone(result.surface_enu)
            self.assertEqual(result.reason, "nearer_measured_return")

    def test_nearer_recent_scan_not_erased_by_same_pixel_in_new_scan(self):
        target = layers(60., 68.) + [(256, 256, 60.)]
        old = [(256, 256, 3.)]
        a = lidar(self.original, target, old=[scan(old, 200_000_000)])
        b = lidar(self.original, target, old=[scan(old, 200_000_001)])
        self.assertEqual(estimate(a[0], a[1], []).reason, "nearer_measured_return")
        self.assertGreater(estimate(b[0], b[1], []).range_m(BASE), 59.)

    def test_reliable_lidar_retained_and_conflicting_far_laser_rejected(self):
        matching = lidar(self.original, layers(12., 28.))
        self.assertEqual(estimate(*matching), first(matching[0]))
        conflict = lidar(self.original, layers(26., 40.))
        self.assertEqual(estimate(*conflict).reason, "farther_lidar_conflict")
        self.assertEqual(estimate(matching[0], matching[1], []), first(matching[0]))
        weak = lidar(scene(40.), [(256., 256., 3.)])
        self.assertEqual(estimate(*weak).reason, "nearer_measured_return")

    def test_pure_rgb_no_depth_dependency_and_same_side_rejection(self):
        view, image, sides = self.original
        clean = estimate(view, image, sides)
        contaminated = replace(view, depth_m=np.full((512, 512), 1.))
        self.assertEqual(estimate(contaminated, image, sides), clean)
        self.assertEqual(estimate(view, image, sides, native(view, slant_plane())), clean)
        self.assertIsNone(estimate(view, image, [sides[1], sides[1]]).surface_enu)


class NearFallbackTests(unittest.TestCase):
    def setUp(self):
        self.view = TargetView(BASE, (390., 390., 610., 610.), ())
        self.packet = native(self.view, slant_plane())

    def check(self, packet):
        return estimate(self.view, None, [], depth_view=packet)

    def test_native_nonconstant_near_fallback_only_after_abstention(self):
        self.assertIsNone(estimate(self.view, None, []).surface_enu)
        found = self.check(self.packet)
        self.assertEqual(found.source, "near_depth")
        self.assertTrue(found.reason.startswith("near_depth_fallback:"))
        self.assertAlmostEqual(found.range_m(BASE), 1.8, delta=.001)
        self.assertIsNone(self.check(native(self.view, slant_plane(3.2))).surface_enu)

    def test_stuck_patch_full_frame_and_nonfinite_pixels_are_rejected(self):
        patch = np.full((256, 256), 40.)
        patch[90:166, 90:166] = 1.8
        patch[120:121, 120:125] = np.linspace(1.80, 1.81, 5)
        for raw in (np.full((256, 256), 1.8), patch):
            result = self.check(native(self.view, raw))
            self.assertIsNone(result.surface_enu)
            self.assertIn("constant_near_depth", result.reason)
        for invalid in (0., .29, 3.1, 70., np.nan, np.inf):
            self.assertIsNone(self.check(native(self.view, np.full((256, 256), invalid))).surface_enu)
        twig = np.full((256, 256), 35.)
        twig[:, 125:130] = slant_plane()[:, 125:130]
        self.assertIsNone(self.check(native(self.view, twig)).surface_enu)

    def test_wrong_camera_pose_box_scale_clock_and_cloud_are_rejected(self):
        a, c = self.packet, self.packet.camera
        k = c.K.copy()
        k[0, 2] += .5
        wrong = [replace(a, camera=replace(c, name="unrelated")),
                 replace(a, camera=replace(c, origin=[.1, 0., 0.])),
                 replace(a, camera=replace(c, K=k)),
                 replace(a, camera=replace(c, stamp_ns=NOW+20_000_001)),
                 replace(a, box=(400., 400., 600., 600.)),
                 replace(a, scans=(scan([(256., 256., 2.)]),)),
                 replace(self.view, depth_m=np.full((512, 512), 1.8))]
        for packet in wrong:
            result = self.check(packet)
            self.assertIsNone(result.surface_enu)
            self.assertIn("unaligned_native_depth", result.reason)
        timed = replace(a, camera=replace(c, stamp_ns=NOW+20_000_000))
        self.assertIsNotNone(self.check(timed).surface_enu)


if __name__ == "__main__":
    unittest.main()
