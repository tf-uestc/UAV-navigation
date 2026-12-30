"""F17C analytic camera/beam fixtures. No external observations or labels."""
from dataclasses import replace
import json
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from navigation_core.outdoor import contour_lidar as method
from navigation_core.outdoor.contracts import CameraModel, Cloud, Estimate, TargetView


EMPTY = Estimate(None, None, "rgb_sgbm", 0., 0, "surface:weak_bilateral_support")
STAMP = 2_900_000_000


def _scene(kind="relief", seed=0, *, shift=(0, 0), origin=(0., .08, 0.), stride=7, scale=1.):
    rng = np.random.default_rng(seed)
    n = 172
    f = 144.
    y, x = np.indices((n, n))
    x0 = (12 if kind == "clipped" else 81)+rng.integers(-6, 7)+shift[0]
    y0 = 82+rng.integers(-5, 6)+shift[1]
    w, h = (5, 48) if kind == "thread" else (43, 47)
    a = (x-x0)/w
    b = (y-y0)/h
    shape = a*a+b*b <= 1.
    if kind == "two":
        shape = ((np.abs(a)-.62)/.38)**2+b*b <= 1.
    ratio = .8 if kind == "tight" else 1.12
    base = 91.+13.*(x/n)+rng.normal(0., 3., (n, n))
    fg = {"same": [0., 0., 0.], "faint": [2., 5., -2.]}.get(kind, [52., 102., -20.])
    rgb = base[:, :, None]+np.array([20., 0., -10.])+rng.normal(0., 1., (n, n, 3))
    rgb += np.array(fg)*shape[:, :, None]
    if kind == "hetero":
        rgb += (shape & (a > .1))[:, :, None]*np.array([70., -130., 65.])
    if kind == "noise":
        rgb = rng.integers(0, 256, rgb.shape)
    surface = 6.+2.3*(.52*a*a+.43*b*b+.13*a)
    rear = 15.+.11*(y-y0)/f
    depth = np.where(shape, surface, rear)
    if kind == "poster":
        depth = 9.+.6*a+.1*b
    if kind == "fold":
        depth = 9.-1.6*np.maximum(0., 1.-a*a-b*b)
    if kind == "ramp":
        depth = 6.+4.*(a*a+b*b)
    if kind == "reverse":
        depth = np.where(shape, rear, 5.)
    if kind == "one_side":
        depth = np.where(shape | (a <= .5), 7., rear)
    if kind == "sparse":
        stride = 36
    ph = rng.integers(0, stride, 2)
    if kind in ("layer", "stripe", "parallel"):
        band = y//stride+(2*x//stride if kind == "layer" else 0)
        depth = np.where((band % 3 == 0) & shape, rear, depth)
        if kind == "parallel":
            depth = np.where(shape, np.where(band % 3 == 0, 6.23, 6.), rear)
    if kind == "shifted":
        depth = np.roll(depth, 50, axis=1)
    image = np.clip(rgb, 0, 255).astype(np.uint8)
    bounds = np.clip([x0-ratio*w, y0-ratio*h, x0+ratio*w, y0+ratio*h], 0., n)
    k = np.asarray([[f, 0., 85.5], [0., f, 85.5], [0., 0., 1.]])
    camera = CameraModel(STAMP, n, n, k, np.zeros(3), np.eye(3), "central")
    samples = np.s_[int(ph[0]):n:stride, int(ph[1]):n:stride]
    z = depth[samples].ravel()*scale
    u, v = x[samples].ravel(), y[samples].ravel()
    points = np.column_stack(((u-85.5)/f*z, (v-85.5)/f*z, z))
    scan = Cloud(STAMP-45_000_000, points, origin)
    return TargetView(camera, tuple(bounds*1000./n), (scan,)), image


def _measure(view, image, base=EMPTY):
    proof = {}
    value = method.supplement(base, view, image, evidence=proof)
    json.dumps(proof, allow_nan=False)
    return value, proof


def _tilted(seed, stride, base, gap, period=2, pattern=0, phase=0):
    view, image = _scene("relief", seed, stride=stride)
    scan = view.scans[0]
    points = scan.points_enu.copy().astype(float)
    xy, z = view.camera.project(points)
    u, w = np.rint(xy).astype(int).T
    t = (u//stride+w//stride, u//stride, w//stride, (u//stride)//2+(w//stride)//2)[pattern]
    band = (t+phase) % period == 0
    z0 = z if base is None else 6.+base*(u-84.)
    depth = np.where(z < 12., z0+gap*band, z)
    points *= (depth/z)[:, None]
    return replace(view, scans=(replace(scan, points_enu=points),)), image


def _irregular(seed, stride, offset=0., motion=.19, period=2, axis=0, base=None):
    # Irregular angular samples of the analytic surface. Texture and the
    # detector are the same for every variant of a given seed.
    view, image = _scene("relief",seed, stride=stride)
    scan = view.scans[0]
    u, v = np.rint(view.camera.project(scan.points_enu)[0]).astype(int).T
    band = (u//stride+v//stride, u//stride, v//stride)[axis] % period == 0
    rng = np.random.default_rng(seed)
    x0 = 81+rng.integers(-6, 7)
    y0 = 82+rng.integers(-5, 6)
    x, y = np.stack([u, v])+rng.normal(0., motion*stride, (2, len(u)))
    a, b = (x-x0)/43., (y-y0)/47.
    z = 6.+2.3*(.52*a*a+.43*b*b+.13*a) if base is None else 6.+base*(x-84.)
    depth = np.where(a*a+b*b <= 1., z+offset*band, 15.+.11*(y-y0)/144.)
    points = np.column_stack(((x-85.5)/144.*depth, (y-85.5)/144.*depth, depth))
    return replace(view, scans=(replace(scan, points_enu=points),)), image


class Contour(unittest.TestCase):
    def test_current_real_visible_raw_endpoint_and_independent_pairs(self):
        view, image = _scene()
        value, rec = _measure(view, image)
        self.assertEqual(rec["decision"], "accepted")
        self.assertEqual(len(rec["outline"]["masks"]), 2)
        self.assertGreaterEqual(rec["outline"]["iou"], .72)
        self.assertEqual(value.source, "lidar")
        self.assertEqual(value.support, len(set(rec["representatives"])))
        self.assertGreaterEqual(value.support, 5)
        self.assertEqual(rec["selected_row"], rec["visible"][0])
        self.assertIn(rec["selected_row"], rec["shortlist"])
        scan = view.scans[-1]
        self.assertEqual(tuple(scan.points_enu[rec["selected_row"]]), value.surface_enu)
        self.assertEqual(value.range_m(view.camera), rec["slant_m"])
        np.testing.assert_allclose(scan.origin+rec["beam_m"]*np.asarray(rec["direction_enu"]),
                                   value.surface_enu, rtol=0., atol=1.e-10)
        rows = [r for edge in rec["edges"] for r in edge["rows"]]
        cells = [tuple(c) for edge in rec["edges"] for c in edge["cells"]]
        self.assertGreaterEqual(len(rows), 6)
        self.assertEqual(len(set(rows)), len(rows))
        self.assertEqual(len(set(cells)), len(rows))
        self.assertGreaterEqual(len(set(edge["sector"] for edge in rec["edges"])), 2)
        for edge in rec["edges"]:
            self.assertGreater(edge["z"][1], edge["z"][0])
            self.assertGreater(edge["beam_m"][1], edge["beam_m"][0])
            self.assertIn(edge["neighbour"], rec["patch_rows"])
            self.assertIn(edge["rows"][0], rec["patch_rows"])
            self.assertNotIn(edge["rows"][1], rec["front_rows"])

    def test_off_axis_relief_low_texture_clipped_and_nonconcentric(self):
        cases = [("relief", dict(shift=(20, 22))), ("relief", dict(origin=(.2, .11, -.6))),
                 ("clipped", dict(shift=(-8, 0))), ("hetero", {}), ("faint", {}),
                 ("relief", dict(scale=3.))]
        for kind, params in cases:
            with self.subTest(kind=kind, params=params):
                v, im = _scene(kind, **params)
                value, proof = _measure(v, im)
                self.assertEqual(proof["decision"], "accepted")
                self.assertTrue(5.9 <= value.surface_enu[2]/params.get("scale", 1.) <= 7.5)
                self.assertTrue(all(min(c["rim"]) > .5 for c in proof["edges"]))

    def test_blank_noise_double_hollow_smooth_slope_and_reversal(self):
        for kind in ("same", "poster", "fold", "ramp", "two", "reverse", "one_side", "noise",
                     "shifted", "thread", "sparse", "tight"):
            with self.subTest(kind=kind):
                value, proof = _measure(*_scene(kind))
                self.assertIs(value, EMPTY)
                self.assertEqual(proof["modality"], "abstain")
                if kind == "poster":
                    # Both masks agree exactly on a physically flat painted sign.
                    self.assertGreater(proof["outline"]["iou"], .99)
                    self.assertEqual(proof["decision"], "few_real_edges")

    def test_interleaved_layers_and_small_parallel_gap(self):
        for kind in ("stripe", "layer", "parallel"):
            for seed in (1, 5):
                with self.subTest(kind=kind, seed=seed):
                    value, proof = _measure(*_scene(kind, seed))
                    self.assertIs(value, EMPTY)
                    self.assertIn(proof["decision"], ["parallel_layers", "interleaved",
                                                      "alternating_curvature", "disconnected_front"])

    def test_local_residuals_on_sloped_and_rounded_interleaved_banks(self):
        for args in ((0, 5, .017, .18), (1, 7, .032, .42), (2, 10, None, .18),
                     (3, 5, None, .75), (1, 7, .032, .18, 3, 1), (3, 10, .017, .18, 4, 2)):
            with self.subTest(case=args):
                value, proof = _measure(*_tilted(*args))
                self.assertIs(value, EMPTY)
                self.assertIn(proof["decision"], ("alternating_curvature", "parallel_layers",
                                                  "interleaved", "disconnected_front"))
        for base in (.017, .032, None):
            self.assertIsNotNone(_measure(*_tilted(0, 7, base, 0.))[0].surface_enu)

    def test_irregular_angles_local_holdout_cannot_create_a_point(self):
        for seed, jitter, direction, base in ((0, .19, 2, .017), (0, .25, 1, None), (2, .19, 1, None)):
            args = (jitter, 4, direction, base)
            clear, _ = _measure(*_irregular(seed, 10, 0., *args))
            self.assertIsNotNone(clear.surface_enu)
            mixed, record = _measure(*_irregular(seed, 10, .18, *args))
            self.assertIs(mixed, EMPTY)
            self.assertIn(record["decision"], ("alternating_residuals", "alternating_curvature"))

    def test_rear_stripe_cannot_win_at_an_imbalanced_count_boundary(self):
        for origin in ((0., .08, 0.), (.2, .06, -.22)):
            for gap in (0., .18):
                view, image = _irregular(37, 10, gap, .22, 4, 2, .026)
                moved = replace(view, scans=(replace(view.scans[0], origin=origin),))
                value, proof = _measure(moved, image)
                if gap == 0.:
                    self.assertIsNotNone(value.surface_enu)
                else:
                    self.assertIs(value, EMPTY)
                    self.assertEqual(proof["decision"], "alternating_residuals")
                    counts = proof["withheld"]
                    self.assertGreaterEqual(len(set(counts["near"]+counts["rear"])),
                                            .16*counts["tested"])

    def test_disputed_endpoint_does_not_trigger_a_walk_down_the_shortlist(self):
        view, image = _scene()
        _, original = _measure(view, image)
        scan = view.scans[0]
        pixels, _ = view.camera.project(scan.points_enu)
        row = int(np.linalg.norm(pixels-[59., 72.], axis=1).argmin())
        xyz = scan.points_enu.astype(float)
        xyz[row] *= original["median_m"]/np.linalg.norm(xyz[row])
        changed = replace(view, scans=(replace(scan, points_enu=xyz),))
        value, record = _measure(changed, image)
        self.assertIs(value, EMPTY)
        self.assertEqual(record["decision"], "disputed_endpoint")
        self.assertEqual(record["endpoint_check"]["row"], row)
        self.assertEqual(record["visible"][0], row)
        self.assertGreater(len(record["visible"]), 1)
        self.assertNotIn("selected_row", record)

    def test_rgb_order_determinism_exception_recovery_and_no_mutation(self):
        view, image = _scene()
        original = image.copy()
        value, proof = _measure(view, image)
        threads = cv2.getNumThreads()
        with patch.object(cv2, "grabCut", side_effect=cv2.error("synthetic")):
            rejected, why = _measure(view, image)
        self.assertIs(rejected, EMPTY)
        self.assertEqual(why["decision"], "opencv_failure")
        self.assertEqual(threads, cv2.getNumThreads())
        _measure(*_scene("hetero", 7))
        cv2.setRNGSeed(2222)
        expected = cv2.randu(np.zeros((8, 8), np.float32), 0., 1.)
        cv2.setRNGSeed(2222)
        again, detail = _measure(view, image)
        np.testing.assert_array_equal(cv2.randu(np.zeros((8, 8), np.float32), 0., 1.), expected)
        self.assertEqual((again, detail), (value, proof))
        np.testing.assert_array_equal(original, image)

    def test_guarded_paths_do_not_consult_additional_sensors(self):
        good = Estimate((1., 2., 9.), None, "lidar", .71, 25, "base")
        with patch.object(method, "_measure", side_effect=AssertionError):
            self.assertIs(_measure(object(), object(), good)[0], good)
            self.assertIs(_measure(None, object())[0], EMPTY)
        view, im = _scene()
        want = _measure(view, im)
        altered = replace(view, depth_m=np.full(im.shape[:2], .8, np.float32))
        self.assertEqual(_measure(altered, im), want)
        self.assertEqual(_measure(view, np.zeros_like(im))[1]["decision"], "flat_rgb")
        self.assertEqual(_measure(view, im[::-1, :-1, 0])[1]["decision"], "invalid_rgb")
        self.assertEqual(_measure(view, None)[1]["decision"], "invalid_rgb")

    def test_stale_previous_point_and_missing_or_repeated_scan(self):
        view, im = _scene()
        scan = view.scans[-1]
        old = replace(scan, stamp_ns=STAMP-200_000_001)
        self.assertEqual(_measure(replace(view, scans=()), im)[1]["decision"], "no_scan")
        self.assertEqual(_measure(replace(view, scans=(old,)), im)[1]["decision"], "stale_scan")
        empty = replace(scan, points_enu=np.empty((0, 3)))
        self.assertIs(_measure(replace(view, scans=(old, empty)), im)[0], EMPTY)
        one = replace(scan, points_enu=np.repeat(scan.points_enu[260:261], 200, axis=0))
        self.assertIs(_measure(replace(view, scans=(old, one)), im)[0], EMPTY)
        max_age = replace(scan, stamp_ns=STAMP-200_000_000)
        self.assertIsNotNone(_measure(replace(view, scans=(max_age,)), im)[0].surface_enu)
        prior, _ = _scene("one_side", 7)
        latest = prior.scans[0]
        self.assertIs(_measure(replace(view, scans=(old, latest)), im)[0], EMPTY)

    def test_duplicate_rows_and_same_direction_behind_first_hit(self):
        view, im = _scene()
        original, proof = _measure(view, im)
        cloud = view.scans[-1]
        xyz = cloud.points_enu
        echo = cloud.origin+1.65*(xyz-cloud.origin)
        augmented = np.vstack((xyz, xyz, echo))
        for points in (augmented, augmented[::-1]):
            newer = replace(view, scans=(replace(cloud, points_enu=points),))
            value, current = _measure(newer, im)
            self.assertEqual(value, original)
            self.assertEqual(len(current["edges"]), len(proof["edges"]))
        # A whole set of nearer returns along exactly the same beams hides
        # the apparent silhouette. A later return cannot restore the edge.
        first = cloud.origin+(xyz-cloud.origin)*(2.-cloud.origin[2])/(xyz[:, 2:]-cloud.origin[2])
        newer = replace(view, scans=(replace(cloud, points_enu=np.vstack((xyz, first))),))
        self.assertIs(_measure(newer, im)[0], EMPTY)

    def test_optical_triangle_forbids_measuring_behind_it(self):
        view, im = _scene()
        base, proof = _measure(view, im)
        cam, scan = view.camera, view.scans[-1]
        uv = proof["pixel"]+np.array([[-2., -2.], [2., -2.], [0., 2.]])
        face = np.column_stack([3.*(uv-cam.K[:2, 2])/144., [3.]*3])
        blocked = replace(view, scans=(replace(scan, points_enu=np.vstack((scan.points_enu, face))),))
        self.assertTrue(method.single._occluded(blocked, np.asarray(base.surface_enu), {}))
        value, detail = _measure(blocked, im)
        self.assertNotEqual(value.surface_enu, base.surface_enu)
        first = detail["visibility"][0]
        self.assertTrue(first["covered"])
        self.assertEqual(first["row"], proof["selected_row"])
        self.assertTrue(set(first["occlusion"]["face"]) == set(range(len(scan.points_enu),
                                                                  len(scan.points_enu)+3)))
        self.assertFalse(method.single._occluded(blocked, np.asarray(value.surface_enu), {}))

    def test_gabriel_disks_include_intervening_firsts_before_cut(self):
        view, im = _scene()
        _, proof = _measure(view, im)
        scene = method.frustum._collect(view, {})
        g = method._geometry(view, scene)
        a, b = [np.flatnonzero(scene.points.row == row)[0] for row in proof["edges"][0]["rows"]]
        self.assertTrue(method._adjacent(g, a, b))
        midpoint = .5*(scene.points.uv[a]+scene.points.uv[b])
        context = np.vstack((g.context, midpoint))
        other = replace(g, context=context[context[:, 0].argsort()])
        self.assertFalse(method._adjacent(other, a, b))
        direction = g.unit[g.scene.sample[[a, b]]].sum(axis=0)
        other = replace(g, unit=np.vstack((g.unit, direction/np.linalg.norm(direction))))
        self.assertFalse(method._adjacent(other, a, b))

    def test_reflection_and_proper_rotation_keep_actual_surface(self):
        view, im = _scene(shift=(20, 15))
        cloud, cam = view.scans[0], view.camera
        bounds = np.asarray(view.box).reshape(2, 2)*.172
        bounds[:, 0] = 171.-bounds[::-1, 0]
        mirrored = replace(view, box=tuple(bounds.ravel()/.172),
                           scans=(replace(cloud, points_enu=cloud.points_enu*[-1, 1, 1]),))
        value, _ = _measure(mirrored, np.ascontiguousarray(im[:, ::-1]))
        self.assertTrue(5.9 <= value.surface_enu[2] <= 7.5)
        r = np.array([[0., 0., 1.], [1., 0., 0.], [0., 1., 0.]])
        translation = np.array([4., 1., 2.])
        rotated = replace(view, camera=replace(cam, origin=translation, optical_to_enu=r),
                          scans=(replace(cloud, origin=translation+r @ cloud.origin,
                                         points_enu=translation+cloud.points_enu @ r.T),))
        value, _ = _measure(rotated, im)
        self.assertTrue(5.9 <= value.surface_enu[0]-4. <= 7.5)


if __name__ == "__main__":
    unittest.main()
