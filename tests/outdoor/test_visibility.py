"""F5 stationary pinhole fixtures. Independent plane renderer and exact measured rays."""
from dataclasses import replace
import json
import unittest
from pathlib import Path
import tempfile
from unittest.mock import patch

import cv2
import numpy as np

from navigation_core.outdoor.contracts import CameraModel, Cloud, Estimate, TargetView
from navigation_core.outdoor import visibility


NOW = 3_000_000_000
K = [[256., 0., 255.5], [0., 256., 255.5], [0., 0., 1.]]
CAM = CameraModel(NOW, 512, 512, K, [0., 0., 0.], np.eye(3), "front")
CAMS = tuple(replace(CAM, origin=[s*.64, 0., 0.], stamp_ns=NOW + 100+s) for s in (-1, 1))
EMPTY = Estimate(None, None, "rgb_sgbm", 0., 0, "no_consistent_dense_patch")
RNG = np.random.default_rng(409)
TEX = cv2.GaussianBlur(RNG.integers(0, 256, (512, 512, 3), dtype=np.uint8), (3, 3), .7)
WALL = RNG.integers(0, 256, (512, 512, 3), dtype=np.uint8)
PERIODIC = np.tile(RNG.integers(0, 256, (8, 8, 3), dtype=np.uint8), (64, 64, 1))
V, U = np.indices((512, 512), dtype=np.float32)


class VisibilityRunner(unittest.TestCase):
    def test_paired_replay_never_reads_depth_and_retains_f4(self):
        from tools.outdoor.infer import infer
        view,image,others=capture()
        with tempfile.TemporaryDirectory() as name:
            d=Path(name)
            (d/"sensor.json").write_text(json.dumps(dict(camera=0,query="test")))
            det=dict(query="test",box=list(view.box),status="ok",digest="d",elapsed_s=.2,
                     ledger_id=1,cost_cny=.001)
            (d/"detector.json").write_text(json.dumps(det))
            with patch("tools.outdoor.infer.read_observation",return_value=(view.camera,view.scans)), \
                    patch("cv2.imread",return_value=image), \
                    patch("tools.outdoor.sensors.stereo_observations",return_value=(others,[])), \
                    patch("tools.outdoor.infer.native_depth",side_effect=AssertionError("unexpected depth")):
                target=infer(d,["F4","F5","F5R"],lateral=d)
            json.dumps(target,allow_nan=False)
            for row in target[1:]:
                self.assertEqual(row["visibility_proof"]["kind"],row["mode"])
                for k,v in row["base_estimate"].items():
                    self.assertEqual(target[0][k],v)
                self.assertGreaterEqual(row["additional_ms"],0.)


def capture(objects=((227, 259, 52, 64., 0.),), *, texture=TEX, step=7, box=None):
    """Objects are x, y, half extent, disparity at x, inverse-depth slope."""
    if box is None:
        x, y, r = objects[0][:3]
        box = np.array([x-1.24*r, y-1.24*r, x+1.24*r, y+1.24*r]).clip(0, 512)
    low, high = np.array(box).reshape(2, 2)
    border = .7 * (high-low)
    u, v = np.meshgrid(*(np.arange(max(0, int(a)), min(512, int(b)), step)+.25
                         for a, b in zip(low-border, high+border)))
    depth = np.full(u.shape, 163.84/4.)
    for x, y, half, d, slope in objects:
        inside = (abs(u-x) < half) & (abs(v-y) < half)
        depth[inside] = (163.84/d)/(1. + slope*(u[inside]-x)/256.)
    cloud = np.stack(((u-255.5)*depth/256., (v-255.5)*depth/256., depth), axis=-1)
    scan = Cloud(NOW-40_000_000, cloud.reshape(-1, 3), [0., 0., -1.])
    view = TargetView(CAM, tuple(np.asarray(box)*1000./512.), (scan,))

    def render(sign):
        raw = np.roll(WALL, -sign*4, axis=1).copy()
        for x, y, r, d, slope in sorted(objects, key=lambda obj: obj[3]):
            # Solve u_side = u - sign*disparity*(1 + slope*(u-x)/256)
            # for the original texture coordinate of this real camera ray.
            uv = (U + sign*d*(1.-slope*x/256.)) / (1.-sign*d*slope/256.)
            patch = cv2.remap(texture, uv, V, cv2.INTER_LINEAR)
            use = (abs(uv-x) < r) & (abs(V-y) < r)
            raw[use] = patch[use]
        return raw
    return view, render(0), [(c, render(sign)) for c, sign in zip(CAMS, (-1, 1))]


def scan_with(view, points, age=40_000_000):
    cloud = Cloud(NOW-age, points, view.scans[-1].origin)
    return replace(view, scans=(cloud,))


def actual(points, source="lidar"):
    return Estimate(tuple(map(float, points)), None, source, .86, 10, "base")


class VisibilityTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.threads = cv2.getNumThreads()
        cv2.setNumThreads(1)
        cls.scene = capture()

    @classmethod
    def tearDownClass(cls):
        cv2.setNumThreads(cls.threads)

    def test_near_beyond_fixed_disparity_off_axis_slanted_and_far(self):
        for x, y, half, shift, tilt in ((245, 234, 55, 160., 0.), (368, 135, 53, 23., .4),
                                        (202, 248, 42, 5., 0.), (261, 234, 90, 80., .95)):
            with self.subTest(disparity=shift, tilt=tilt):
                view, bgr, others = capture(((x, y, half, shift, tilt),))
                log = {}
                out = visibility.complete(view, bgr, others, EMPTY, evidence=log)
                self.assertIsNotNone(out.surface_enu, log)
                self.assertEqual(out.reason, "visibility_verified_lidar")
                self.assertEqual(out.surface_enu, tuple(view.scans[-1].points_enu[log["selected_row"]]))
                uv, z = CAM.project(out.surface_enu)
                self.assertAlmostEqual(z, (163.84/shift)/(1. + tilt*(uv[0]-x)/256.), places=4)
                evidence = next(r for r in log["components"] if r.get("row") == log["selected_row"])
                self.assertIn(log["selected_row"], evidence["support_rows"])
                self.assertEqual(len(evidence["support_rows"]), out.support)
                self.assertGreaterEqual(evidence["dual_cells"], 3)
                json.dumps(log, allow_nan=False)
                self.assertEqual(visibility.complete(view, bgr, others[::-1], EMPTY), out)

    def test_no_replacement_of_existing_f4_and_no_calls_on_preserved_results(self):
        for source in ("lidar", "rgb_parallax", "rgb_sgbm", "near_depth"):
            base = actual((1., 2., 3.), source)
            self.assertIs(visibility.complete(None, None, None, base), base)
            self.assertIs(visibility.complete(None, None, None, base, refine=True), base)
        base = actual((1., 2., 3.), "rgb_sgbm")
        with patch.object(visibility.dense, "estimate", return_value=base) as predictor:
            self.assertIs(visibility.estimate(*self.scene, refine=True), base)
            predictor.assert_called_once()
        with patch.object(visibility.dense, "estimate", return_value=EMPTY) as predictor:
            self.assertIsNotNone(visibility.estimate(*self.scene).surface_enu)
            predictor.assert_called_once()

    def test_current_scan_and_valid_view_are_required(self):
        view, image, others = self.scene
        old = scan_with(view, view.scans[0].points_enu, 201_000_000)
        fresh = scan_with(view, view.scans[0].points_enu, 200_000_000)
        empty = Cloud(NOW, np.empty((0, 3)), [0., 0., 0.])
        for bad in (None, old, replace(view, scans=()), replace(view, scans=view.scans+(empty,))):
            self.assertIsNone(visibility.complete(bad, image, others, EMPTY).surface_enu)
        self.assertIsNotNone(visibility.complete(fresh, image, others, EMPTY).surface_enu)
        self.assertIsNone(visibility.estimate(None, None, None).surface_enu)
        for side in (None, [], others[:1], [(None, image), others[1]], [others[0], ("invalid",)],
                     [others[0], others[0]], [others[0], (others[1][0], None)],
                     [(replace(others[0][0], stamp_ns=NOW-1), others[0][1]), others[1]],
                     [(replace(others[0][0], origin=[-.64, .1, 0.]), others[0][1]), others[1]]):
            self.assertIsNone(visibility.complete(view, image, side, EMPTY).surface_enu)

    def test_repeated_points_and_same_pixel_copies_do_not_buy_support(self):
        view, image, others = self.scene
        original = visibility.complete(view, image, others, EMPTY)
        p = view.scans[0].points_enu
        selected = np.asarray(original.surface_enu)
        for points in (p[::-1], np.repeat(p, 4, axis=0),
                       np.vstack((p, np.repeat([selected*1.001], 150, axis=0)))):
            out = visibility.complete(scan_with(view, points), image, others, EMPTY)
            self.assertEqual(out, original)
        tiny = np.repeat([selected], 100, axis=0)
        self.assertIsNone(visibility.complete(scan_with(view, tiny), image, others, EMPTY).surface_enu)

    def test_unresolved_texture_wall_and_competing_foreground(self):
        for fixture in (capture(texture=PERIODIC), capture(texture=np.full_like(TEX, 100)),
                        capture(objects=(), box=(143, 180, 358, 385))):
            self.assertIsNone(visibility.complete(*fixture, EMPTY).surface_enu)
        twin = capture(((163, 256, 51, 57., 0.), (309, 256, 51, 34., 0.)),
                       box=(99, 191, 376, 321))
        proof = {}
        out = visibility.complete(*twin, EMPTY, evidence=proof)
        self.assertIsNone(out.surface_enu, proof)
        self.assertEqual(proof["decision"], "competing_visible_surfaces", proof)
        # Texture failure on the actual nearer component should not promote
        # the independently verified but more distant second surface.
        material = TEX.copy()
        material[:, :235] = 128
        smooth = capture(((163, 256, 51, 57., 0.), (309, 256, 51, 34., 0.)),
                         box=(99, 191, 376, 321), texture=material)
        out = visibility.complete(*smooth, EMPTY, evidence=proof)
        self.assertIsNone(out.surface_enu, proof)
        self.assertIn(proof["decision"], ("competing_visible_surfaces", "nearer_measured_component"))

    def test_bad_views_and_truncation_are_not_occlusions(self):
        view, image, others = capture(((256, 256, 151, 47., 0.),))
        cam, good = others[0]
        for bad in (np.zeros_like(good), image, good[:, ::-1], good[::-1], WALL,
                    np.roll(good, 14, axis=0), others[1][1]):
            out = visibility.complete(view, image, [(cam, bad), others[1]], EMPTY)
            self.assertIsNone(out.surface_enu, out)
        outside = capture(((441, 255, 44, 148., 0.),))
        self.assertIsNone(visibility.complete(*outside, EMPTY).surface_enu)

    def test_periodic_aliases_at_unlisted_integer_and_fractional_offsets(self):
        rng = np.random.default_rng(23456)
        periods = (7, 13, 16, 17, 18, 19, 20, 21, 23, 24, 26, 33, 37, 27, 35, 17.5, 27.5, 35.5)
        for period in periods:
            with self.subTest(period=period):
                if isinstance(period, int):
                    tile = rng.integers(0, 256, (512, period, 3), dtype=np.uint8)
                    tex = np.tile(tile, (1, 1+512//period, 1))[:, :512].copy()
                else:
                    tile = rng.integers(0, 256, (512, round(2*period), 3), dtype=np.uint8)
                    fine = np.tile(tile, (1, 1+round(512/period), 1))
                    tex = cv2.GaussianBlur(fine, (7, 3), 1.7)[:, :1024:2].copy()
                # An incorrect laser surface induces a disparity exactly one
                # texture repeat away from the actual rendered correspondence.
                wrong, _, _ = capture(((240, 250, 88, 60.-period, 0.),), texture=tex)
                _, bgr, sides = capture(((240, 250, 88, 60., 0.),), texture=tex)
                proof = {}
                result = visibility.complete(wrong, bgr, sides, EMPTY, evidence=proof)
                self.assertIsNone(result.surface_enu, proof)
                record = proof["components"][0]
                for name in ("left", "right"):
                    self.assertGreater(record[name]["ambiguous"], record[name]["matched"])

    def test_continuous_peak_search_respects_sign_and_excludes_current_basin(self):
        # Construct the exact normalized template of a fractional match
        # between two integer columns, independently of the matcher.
        image = np.random.default_rng(774).integers(0, 256, (32, 265), dtype=np.uint8)
        for peak_x, direction in ((238, 1), (12, -1)):
            for frac in (.125, .39, .5, .8):
                block = image[12:18, peak_x-2:peak_x+4].astype(float)
                block = .65*block[:-1]+.35*block[1:]
                patch = (1.-frac)*block[:, :-1]+frac*block[:, 1:]
                template = (patch-patch.mean()).reshape(1, -1)
                template /= np.linalg.norm(template)
                p = np.array([[128., 14.35]], np.float32)
                q = np.array([[128.+5.*direction, 14.35]], np.float32)
                true_peak = np.array([[peak_x+frac, 14.35]], np.float32)
                rival = visibility._competitor(image, template, p, q, q)
                self.assertAlmostEqual(rival[0], 1., places=5)
                for seed in (p-(q-p), true_peak):
                    no_rival = visibility._competitor(image, template, p, seed, seed)
                    self.assertLess(no_rival[0], .95)

    def test_measured_outside_occluder_can_explain_a_hidden_side(self):
        view, image, sides = self.scene
        points = view.scans[-1].points_enu
        foreground = points[points[:, 2] < 5.]
        side = sides[1][0]
        occluders = side.origin + .25*(foreground-side.origin)
        uv, _ = CAM.project(occluders)
        self.assertTrue(np.all(uv[:, 0] > view.box[2]*.512))
        # The right image sees a different textured obstruction, no target.
        others = [sides[0], (side, WALL)]
        self.assertIsNone(visibility.complete(view, image, others, EMPTY).surface_enu)
        proof = {}
        scan = scan_with(view, np.vstack((points, occluders)))
        out = visibility.complete(scan, image, others, EMPTY, evidence=proof)
        self.assertIsNotNone(out.surface_enu, proof)
        winner = next(r for r in proof["components"] if r.get("row") == proof["selected_row"])
        self.assertEqual(winner["right"]["selected"], "occluded")
        self.assertGreaterEqual(winner["right"]["occluder_row"], len(points))
        self.assertGreaterEqual(winner["left_only_cells"], 8)
        # F5R requires bilateral matches even here.
        baseline = actual(foreground[0])
        self.assertIs(visibility.complete(scan, image, others, baseline, refine=True), baseline)

    def test_refinement_is_same_component_latest_sample_or_exact_passthrough(self):
        view, image, others = capture(((149, 162, 48, 22., 0.),))
        points = view.scans[-1].points_enu
        primary = points[points[:, 2] < 10.]
        base = actual(primary[np.argmax(np.linalg.norm(primary, axis=1))])
        proof = {}
        out = visibility.complete(view, image, others, base, refine=True, evidence=proof)
        self.assertEqual(out.reason, "visibility_same_surface", proof)
        detail = next(r for r in proof["components"] if r.get("row") == proof["selected_row"])
        self.assertEqual(tuple(points[detail["baseline_row"]]), base.surface_enu)
        self.assertEqual(tuple(points[detail["row"]]), out.surface_enu)
        self.assertGreaterEqual(detail["dual_cells"], 8)
        self.assertAlmostEqual(out.surface_enu[2], base.surface_enu[2])
        median = detail["area_median_m"]
        self.assertLess(abs(out.range_m(CAM)-median), abs(base.range_m(CAM)-median))
        for keep in (actual(points[0]), actual(np.asarray(base.surface_enu)+.01),
                     actual(base.surface_enu, "rgb_sgbm"), out):
            self.assertIs(visibility.complete(view, image, others, keep, refine=True), keep)
        self.assertIs(visibility.complete(view, image, others[:1], base, refine=True), base)

    def test_depth_packet_never_used_for_either_method(self):
        view, image, others = self.scene
        out = visibility.complete(*self.scene, EMPTY)
        for value in (.4, 1.4, 47., float("nan")):
            altered = replace(view, depth_m=np.full(image.shape[:2], value, np.float32))
            self.assertEqual(out, visibility.complete(altered, image, others, EMPTY))
            self.assertEqual(out, visibility.complete(altered, image, others, EMPTY, refine=True))

    def test_full_path_grid_keeps_every_f4_output_or_returns_an_observed_ray(self):
        for slope in (.75, 1., 1.3):
            for displacement in (64., 105., 155.):
                scene = capture(((262, 246, 90, displacement, slope),))
                baseline = visibility.dense.estimate(*scene)
                proof = {}
                out = visibility.complete(*scene, baseline, evidence=proof)
                if baseline.surface_enu is not None:
                    self.assertIs(out, baseline)
                elif out.surface_enu is None:
                    self.assertNotIn("selected_row", proof)
                else:
                    self.assertEqual(tuple(scene[0].scans[-1].points_enu[proof["selected_row"]]),
                                     out.surface_enu)
                    uv, z = CAM.project(out.surface_enu)
                    self.assertAlmostEqual(z*(1.+slope*(uv[0]-262)/256.), 163.84/displacement, places=4)


if __name__ == "__main__":
    unittest.main()
