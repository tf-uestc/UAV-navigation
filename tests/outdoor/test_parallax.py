"""Static pinhole fixtures for F2. Images are rendered from independent ray/plane intersections."""
from dataclasses import replace
import math
import unittest

import cv2
import numpy as np

from navigation_core.outdoor.contracts import CameraModel, Cloud, Estimate, TargetView
from navigation_core.outdoor.parallax import estimate


NOW = 1_810_000_001_000_000_000
K = np.array([[256., 0., 256.], [0., 256., 256.], [0., 0., 1.]])
UV = np.stack(np.meshgrid(np.arange(512), np.arange(512)), axis=-1)
DIRECTIONS = np.dstack(((UV - 256.) / 256., np.ones((512, 512))))


def camera(x=0., y=0., z=0., angle=0.):
    a = math.radians(angle)
    rotation = np.array([[math.cos(a), 0., math.sin(a)], [0., 1., 0.],
                         [-math.sin(a), 0., math.cos(a)]])
    # Static bench exposures can occur later than the original detector frame.
    return CameraModel(NOW + int(abs(x) * 1.e9), 512, 512, K, [x, y, z], rotation, "rgb")


BASE = camera()
LEFT = camera(-.64)
RIGHT = camera(.64)


def texture(seed, shift=(0, 0, 0)):
    rng = np.random.default_rng(seed)
    t = cv2.GaussianBlur(rng.integers(0, 256, (1024, 1024, 3), dtype=np.uint8), (3, 3), .65)
    return np.clip(t.astype(int) + shift, 0, 255).astype(np.uint8)


WALL = texture(123)
PATCH = texture(456, (20, -30, 35))


def _plane(cam, normal, material):
    # World plane N dot X = 1. Each side camera observes the same stationary
    # material through its own rays. No stereo or estimation routine is reused.
    direction = DIRECTIONS @ cam.optical_to_enu.T
    scale = (1. - np.dot(cam.origin, normal)) / (direction @ normal)
    pos = cam.origin + scale[:, :, None] * direction
    uv = 256. * pos[:, :, :2] / pos[:, :, 2:] + 256.
    image = cv2.remap(material, (uv + 256.).astype(np.float32), None, cv2.INTER_LINEAR)
    return image, uv


def render(cam, depth, half=42., offset=(0, 0), *, bg=60., material=PATCH, wall=WALL, twig=False):
    image, _ = _plane(cam, (0., 0., 1. / bg), wall)
    if depth is not None:
        patch, uv = _plane(cam, (0., 0., 1. / depth), material)
        mask = np.all(abs(uv - (np.array(offset) + 256.)) < half, axis=2)
        image[mask] = patch[mask]
    if twig:
        branch, uv = _plane(cam, (0., 0., 1. / 3.), WALL)
        mask = np.abs(uv[:, :, 0] - 256.) < 2.
        image[mask] = branch[mask]
    return image


def scene(depth=12., half=42., offset=(0, 0), cameras=(LEFT, RIGHT), **kwargs):
    midpoint = 256. + np.array(offset)
    box = tuple(np.r_[midpoint - half * 1.25, midpoint + half * 1.25].clip(0., 512.) * 1000. / 512.)
    original = render(BASE, depth, half, offset, **kwargs)
    others = [(cam, render(cam, depth, half, offset, **kwargs)) for cam in cameras]
    return TargetView(BASE, box, ()), original, others


def lidar(distance, confidence=.85, support=6):
    return Estimate((0., 0., distance), None, "lidar", confidence, support)


class ThreeViewTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.reference = scene()

    def test_near_far_and_small_foreground(self):
        for depth, half in ((2., 42.), (12., 42.), (40., 42.), (40., 8.)):
            with self.subTest(depth=depth, half=half):
                view, bgr, others = scene(depth, half=half)
                result = estimate(view, bgr, others)
                self.assertIsNotNone(result.surface_enu, result.reason)
                self.assertAlmostEqual(result.range_m(BASE), depth, delta=.012 * depth)
                self.assertIsNone(result.center_enu)
                self.assertEqual(result.source, "rgb_parallax")
                self.assertGreaterEqual(result.support, 5)
                self.assertGreaterEqual(result.confidence, .50)

    def test_off_axis_slant_world_transform_and_order(self):
        view, bgr, others = scene(12., offset=(142, -70))
        result = estimate(view, bgr, others)
        target = 12. * np.array([142./256., -70./256., 1.])
        self.assertAlmostEqual(result.range_m(BASE), np.linalg.norm(target), delta=.12)
        self.assertEqual(result, estimate(view, bgr, list(reversed(others))))
        change = np.array([[0., 1., 0.], [0., 0., 1.], [1., 0., 0.]])
        translation = np.array([10., -8., 4.])

        def moved(cam):
            return replace(cam, origin=change @ cam.origin + translation,
                           optical_to_enu=change @ cam.optical_to_enu, name="another")

        transformed = estimate(replace(view, camera=moved(BASE)), bgr,
                               [(moved(cam), image) for cam, image in others])
        np.testing.assert_allclose(transformed.surface_enu,
                                   change @ result.surface_enu + translation, atol=.01)

    def test_non_symmetric_calibration_and_real_rotation(self):
        for pair in ((camera(-.47), camera(.72)),
                     (camera(-.60, .01, -.02, 1.), camera(.69, -.02, .03, -.65))):
            result = estimate(*scene(15., cameras=pair))
            self.assertAlmostEqual(result.range_m(BASE), 15., delta=.15)

    def test_pure_rgb_has_no_laser_or_depth_dependency(self):
        view, bgr, others = self.reference
        original = estimate(view, bgr, others)
        bad_cloud = Cloud(NOW, [[0., 0., 30.]] * 50, [0., 0., 0.])
        contaminated = replace(view, scans=(bad_cloud,), depth_m=np.full((512, 512), .5))
        self.assertEqual(original, estimate(contaminated, bgr, others))
        unrelated = Estimate((0., 0., .6), None, "near_depth", .99, 100)
        self.assertEqual(original, estimate(view, bgr, others, unrelated))

    def test_blank_exterior_needs_distinct_visible_foreground(self):
        sky = np.full_like(WALL, 200)
        distinctive = texture(781, (-80, 50, -30))
        match = estimate(*scene(40., half=30., wall=sky, material=distinctive))
        self.assertAlmostEqual(match.range_m(BASE), 40., delta=.5)
        blank = np.full_like(WALL, 128)
        for args in (dict(material=blank), dict(material=blank, wall=blank)):
            self.assertIsNone(estimate(*scene(**args)).surface_enu)

    def test_thin_near_occluder_cannot_replace_wider_foreground(self):
        result = estimate(*scene(12., twig=True))
        self.assertAlmostEqual(result.range_m(BASE), 12., delta=.20)
        self.assertIsNone(estimate(*scene(None, twig=True)).surface_enu)

    def test_missing_same_side_non_lateral_and_inconsistent_calibration(self):
        view, bgr, others = self.reference
        l, r = others
        for pair in ([], [l], [l, l], [l, (camera(-.32), r[1])],
                     [(camera(-.01), l[1]), r], [(camera(-.6, .22), l[1]), r],
                     [(camera(-.6, angle=25.), l[1]), r], [l, (camera(.45), r[1])]):
            result = estimate(view, bgr, pair)
            self.assertIsNone(result.surface_enu)
            self.assertEqual(result.confidence, 0.)
            self.assertTrue(result.reason)

    def test_one_occluded_wrong_depth_sign_or_repeated_image(self):
        view, bgr, others = self.reference
        l, r = others
        for pair in ([l, (RIGHT, render(RIGHT, None))], [l, (RIGHT, render(RIGHT, 17.))],
                     [(LEFT, r[1]), (RIGHT, l[1])], [(LEFT, bgr), (RIGHT, bgr)]):
            self.assertIsNone(estimate(view, bgr, pair).surface_enu)

    def test_ambiguous_texture_and_invalid_disparity_ranges(self):
        coords = np.arange(1024) // 4
        periodic = np.repeat((((coords[:, None]+coords[None, :]) % 2)*170 + 40)
                             [:, :, None], 3, axis=2).astype(np.uint8)
        for case in (scene(material=periodic), scene(.7), scene(90., bg=120.)):
            self.assertIsNone(estimate(*case).surface_enu)

    def test_continuous_wall_and_slanted_surface_are_not_targets(self):
        self.assertIsNone(estimate(*scene(None)).surface_enu)
        normal = np.array([.02, .035, .065])
        view, _, _ = self.reference
        bgr = _plane(BASE, normal, WALL)[0]
        others = [(cam, _plane(cam, normal, WALL)[0]) for cam in (LEFT, RIGHT)]
        self.assertIsNone(estimate(view, bgr, others).surface_enu)

    def test_image_alignment_and_small_box(self):
        view, bgr, others = self.reference
        for bad in (None, bgr[:, :, 0], bgr[:200], bgr.astype(np.float32)):
            self.assertEqual(estimate(view, bad, others).reason, "unaligned_image")
        self.assertEqual(estimate(view, bgr, [others[0], (RIGHT, bgr[:10])]).reason,
                         "unaligned_image")
        tiny = replace(view, box=(499., 499., 501., 501.))
        self.assertEqual(estimate(tiny, bgr, others).reason, "box_too_small")

    def test_reliable_laser_survives_missing_stereo_and_agreement(self):
        view, bgr, others = self.reference
        reference = lidar(12.1)
        self.assertIs(estimate(view, bgr, [], reference), reference)
        self.assertIs(estimate(view, bgr, others, reference), reference)
        refused = Estimate(None, None, "lidar", 0., 0, "no_scan")
        fallback = estimate(view, bgr, others, refused)
        self.assertEqual(fallback.source, "rgb_parallax")
        self.assertEqual(fallback.reason, "parallax_fallback:no_scan")
        self.assertAlmostEqual(fallback.range_m(BASE), 12., delta=.12)

    def test_conflict_never_blindly_returns_the_far_surface(self):
        args = self.reference
        nearer = estimate(*args, laser=lidar(6.))
        self.assertEqual(nearer.range_m(BASE), 6.)
        self.assertEqual(nearer.reason, "nearer_lidar_conflict")
        farther = estimate(*args, laser=lidar(26.))
        self.assertIsNone(farther.surface_enu)
        self.assertEqual(farther.reason, "lidar_parallax_conflict")
        weak = estimate(*args, laser=lidar(26., .25))
        self.assertAlmostEqual(weak.range_m(BASE), 12., delta=.12)
        self.assertEqual(weak.reason, "nearer_parallax_conflict")
        self.assertIsNone(estimate(*args, laser=lidar(6., .25)).surface_enu)
        self.assertIsNone(estimate(args[0], args[1], [], lidar(16., .25)).surface_enu)


if __name__ == "__main__":
    unittest.main()
