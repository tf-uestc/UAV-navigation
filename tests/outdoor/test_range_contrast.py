"""F13. Synthetic geometric scenes. No observations or scored examples."""
from dataclasses import replace
import json
import unittest

import cv2
import numpy as np

from navigation_core.outdoor import range_contrast as contrast, single
from navigation_core.outdoor.contracts import Cloud, TargetView
from tests.outdoor.test_frustum import CAM, _grid, _rig, _sparse
from tests.outdoor.test_relief import BODY, NATIVE, SCALE, U, V, VIEW, laser, packet, plane, roof, samples
from tests.outdoor.test_single import _sphere
from tests.outdoor.test_single_occlusion import _add, _screen


def probe(view, native=None):
    evidence = {}
    result = contrast.estimate(view, native, evidence=evidence)
    json.dumps(evidence, allow_nan=False)
    if result.surface_enu is not None:
        if result.source == "lidar":
            proof = evidence["laser"]
            scan = view.scans[-1]
            assert proof["scan_ns"] == scan.stamp_ns
            assert result.surface_enu == tuple(scan.points_enu[proof["selected_row"]])
            assert len(set(proof["visible_rows"])) >= 3
            assert len(set(proof["sectors"])) >= 2
        else:
            proof = evidence["near"]
            u, v = proof["native_pixel"]
            value = float(native.depth_m[v, u])
            assert .30 <= value <= 3.
            assert result.surface_enu == tuple(native.camera.origin+native.camera.rays([u, v])*value)
            assert sum(b["accepted"] for b in proof["banks"]) >= 3
        assert not single._occluded(view, result.surface_enu, {})
    return result, evidence


def tiny(a=170, b=101, n=8):
    box = tuple(i*1000./256. for i in (a, b, a+n, b+n))
    d = 1.96*SCALE
    d[b:b+n, a:a+n] = 1.13*SCALE[b:b+n, a:a+n]
    return replace(VIEW, box=box), TargetView(NATIVE, box, (), d)


class AngularContrast(unittest.TestCase):
    def test_detached_objects_mirror_and_off_axis(self):
        for dx, dy, sign in ((0, 0, 1), (-133, 80, 1), (137, -55, 1), (129, 80, -1)):
            for z in (2.5, 22.):
                rays = [(sign*(u-254)+254+dx, v+dy, d) for u, v, d in _grid(z, 40.)]
                box = (214+dx, 214+dy, 294+dx, 294+dy)
                # At an off-axis displaced rig some candidate wall beams
                # actually cross the opaque plate. Remove these physically
                # impossible returns in the positive synthetic fixture.
                raw = _rig(rays, box)
                scan = raw.scans[0]
                front = scan.points_enu[:, 2] == z
                hull = cv2.convexHull(raw.camera.project(scan.points_enu[front])[0].astype(np.float32))
                delta = scan.points_enu-scan.origin
                crossing = scan.origin+delta*(z-scan.origin[2])/delta[:, 2:]
                pixels, _ = raw.camera.project(crossing)
                rays = [point for point, near, pixel in zip(rays, front, pixels)
                        if near or cv2.pointPolygonTest(hull, tuple(pixel), False) < 0.]
                view = _rig(rays, box)
                value, proof = probe(view)
                self.assertAlmostEqual(value.surface_enu[2], z, places=5)
                self.assertEqual(probe(_rig(rays[::-1]*2, box))[0], value)
                self.assertIs(contrast.supplement(value, None, object()), value)
                self.assertEqual(probe(replace(view, depth_m=np.full((512, 512), 1.4)), object()),
                                 (value, proof))

    def test_anisotropic_physical_sweeps_and_sparse_triangle(self):
        for z in (1.1, 2.4, 6., 20., 30.):
            view = _sphere(z)
            value, proof = probe(view)
            self.assertEqual(value.source, "lidar")
            self.assertGreater(value.range_m(view.camera), .80*z)
            self.assertLess(value.range_m(view.camera), z)
            self.assertEqual(len(proof["laser"]["frames"]), 5)
        view = _sparse()
        self.assertEqual(probe(view)[0].support, 3)
        scan = view.scans[0]
        for extra in (scan.points_enu[-2:], scan.points_enu[-1:]):
            cloud = np.vstack((scan.points_enu[:-3], np.tile(extra, (100, 1))))
            self.assertIsNone(probe(replace(view, scans=(replace(scan, points_enu=cloud),)))[0].surface_enu)
        # A short nearer hit on each of the exact same beams projects
        # outside the camera rectangle from the displaced scanner.
        closer = scan.origin+.35*(scan.points_enu[-3:]-scan.origin)
        cloud = np.vstack((scan.points_enu, closer))
        self.assertIsNone(probe(replace(view, scans=(replace(scan, points_enu=cloud),)))[0].surface_enu)

    def test_real_current_not_historical_structure(self):
        prior = _rig(_grid(), age=180_000_000).scans[0]
        for view in (_rig([]), _rig([(252, 254, 2.), (251, 261, 2.)]), _rig(_grid(11., 11.))):
            self.assertIsNone(probe(replace(view, scans=(prior, *view.scans)))[0].surface_enu)
        view = _rig(_grid(), age=200_000_001)
        self.assertEqual(probe(view)[1]["laser"]["decision"], "stale_scan")
        view = _rig(_grid(), age=200_000_000)
        a, first = probe(view)
        old = replace(prior, stamp_ns=view.camera.stamp_ns-1_000_000_001)
        self.assertEqual(probe(replace(view, scans=(old, *view.scans))), (a, first))
        self.assertIsNotNone(a.surface_enu)
        moved = replace(old, stamp_ns=view.camera.stamp_ns-230_000_000, origin=prior.origin+[.05, 0, 0])
        b, second = probe(replace(view, scans=(moved, *view.scans)))
        self.assertEqual(a, b)
        self.assertEqual(second["laser"]["frames"][-1]["ignored"], "moving_origin")

    def test_corner_planes_and_one_sided_voids(self):
        p = _grid()
        for slope in (0., -.005, .006):
            for op in (lambda x: x, abs):
                wall = [(u, v, 4.2/(1.+slope*op(u-254))) for u, v, z in p]
                self.assertIsNone(probe(_rig(wall))[0].surface_enu)
                partial = [(u, v, z) for u, v, z in wall if u < 274]
                self.assertIsNone(probe(_rig(partial))[0].surface_enu)
        cases = [[r for r in p if r[2] < 5.],
                 [r for r in p if r[0] < 256. or r[2] > 5.],
                 [r for r in p if np.hypot(r[0]-254., r[1]-254.) > 15.],
                 [r for r in p if abs(r[0]-254.) > 9. or r[2] > 5.],
                 [(u, v, 11. if abs(u-254.) < 12. else z) for u, v, z in p]]
        for points in cases:
            self.assertIsNone(probe(_rig(points))[0].surface_enu)
        for drop in (True, False):
            points = [(u-255., v, z) for u, v, z in p if not drop or u >= 255.]
            self.assertIsNone(probe(_rig(points, (0., 214., 39., 294.)))[0].surface_enu)

    def test_separated_modes_even_inside_a_single_narrow_kernel(self):
        for z, other in ((2.5, 4.1), (20., 20.45), (20., 21.8)):
            for step, off, k in ((5, 2, 3), (7, 0, 4), (7, 3, 4), (9, 1, 2)):
                p = _grid(z, 39., step)
                for fun in (lambda x, y: x+y, lambda x, y: x//2, lambda x, y: x//3+y//3):
                    values = [(u, v, other if d == z and
                               (fun(int((u-170)/step), int((v-170)/step))+off) % k == 0 else d)
                              for u, v, d in p]
                    fraction = sum(d == other for _, _, d in values)/sum(d == z for _, _, d in p)
                    if .2 <= fraction <= .80:
                        self.assertIsNone(probe(_rig(values))[0].surface_enu, (z, other, step, k))
        for step in (3, 5, 7, 9):
            for period in (2, 3, 4):
                fence = [(u, v, 11. if int((u-170)/step) % period == 1 else z)
                         for u, v, z in _grid(step=step)]
                self.assertIsNone(probe(_rig(fence))[0].surface_enu)

    def test_nonuniform_alternating_returns_and_true_scanner_bypass(self):
        counts = {4.1: 0, 10.: 0}
        for step in (4, 6, 7):
            points = np.asarray(_grid(2.5, 10., step))
            x, y, d = points.T
            a, b = ((t-170)//step for t in (x, y))
            for period in (2, 3, 4):
                for offset in range(period):
                    for j, field in enumerate((a+b, a, b, a//2+b//2)):
                        alternate = (field+offset) % period == 0
                        if np.mean(alternate[d == 2.5]) < .20:
                            continue
                        rng = np.random.default_rng(offset+101*j)
                        rays = points.copy()
                        rays[:, :2] += rng.normal(0., .22*step, (len(points), 2))
                        for layer in counts:
                            rays[(d == 2.5) & alternate, 2] = layer
                            counts[layer] += 1
                            self.assertIsNone(probe(_rig(rays))[0].surface_enu)
        self.assertEqual(counts, {4.1: 108, 10.: 108})
        points = [(u, v, 11. if abs(u-255.) < 6.2 and abs(v-255.) < 6.2 else z)
                  for u, v, z in _grid(step=5)]
        self.assertIsNone(probe(_rig(points, origin=(0., 0., 0.)))[0].surface_enu)
        for dx in (.9, -.9):
            out, note = probe(_rig(points, origin=(dx, 0., 0.)))
            self.assertEqual(out.surface_enu[2], 2.5)
            self.assertEqual(note["laser"]["enclosed_rows"], [])
        thin = [(u, v, z) for u, v, z in _grid(step=3) if z == 11. or abs(u-254) < 4.]
        self.assertEqual(probe(_rig(thin))[0].surface_enu[2], 2.5)

    def test_gabriel_camera_edges_cannot_skip_a_continuous_foreground_slope(self):
        for step in (3, 5, 7):
            for sign, angle, dx in ((1., 0., 0.), (-1., .52, 112.), (1., 1.57, -99.)):
                x, y, _ = np.asarray(_grid(step=step)).T
                u = (x-254.)*np.cos(angle)-(y-254.)*np.sin(angle)
                v = (x-254.)*np.sin(angle)+(y-254.)*np.cos(angle)
                box = (214.+dx, 214., 294.+dx, 294.)
                for w in (12., 24.):
                    z = 2.5-.70*np.exp(-(u**2+v**2)/(2.*w**2))
                    rays = np.column_stack((254.+sign*u+dx, 254.+v, z))
                    self.assertIsNone(probe(_rig(rays, box))[0].surface_enu)
        a, b = np.array([1., 1.]), np.array([5., 1.])
        context = np.array([[1., 1.], [3., 3.], [5., 1.]])
        self.assertTrue(contrast._neighbours(context, a, b, 16.))
        context[1, 1] -= .001
        self.assertFalse(contrast._neighbours(context, a, b, 16.))

    def test_sparse_two_layer_jitter_current_real_angular_pitch(self):
        cam = replace(CAM, K=[[260., 0., 256.], [0., 260., 256.], [0., 0., 1.]])
        for step in (16, 20):
            radius = int(177/step)
            u, v = np.meshgrid(*[np.arange(-radius, radius+1)]*2)
            rng = np.random.default_rng(395)
            x = (u+rng.normal(0., .22, u.shape))*step
            y = (v+rng.normal(0., .22, v.shape))*step
            inside = np.maximum(abs(x), abs(y)) <= 105.
            for band in (u, v, u+v, u//2+v//2):
                for period in (2, 3, 4):
                    for phase in range(period):
                        z = np.where(inside & ((band+phase) % period != 0), 2.5, 10.)
                        points = np.stack((x*z/260., y*z/260., z), axis=-1).reshape(-1, 3)
                        scan = Cloud(cam.stamp_ns-45_000_000, points, [0., 0., 0.])
                        view = TargetView(cam, (275., 275., 725., 725.), (scan,))
                        self.assertIsNone(probe(view)[0].surface_enu)

    def test_camera_occlusion_cannot_be_bypassed_by_the_original_medoid(self):
        for shape in ("tri", "thin", "patch"):
            view, hull = _screen(2.5, .8, 0., shape)
            value, proof = probe(view)
            if value.surface_enu is not None:
                uv, _ = view.camera.project(value.surface_enu)
                self.assertLess(cv2.pointPolygonTest(hull, tuple(uv), True), 0.)
                self.assertIn(proof["laser"]["selected_row"], proof["laser"]["visible_rows"])


class ShortRange(unittest.TestCase):
    def test_native_small_rectangles_and_four_measured_banks(self):
        for n in (6, 8, 10, 12, 14):
            view, obs = tiny(n=n)
            out, proof = probe(view, obs)
            self.assertEqual(out.reason, "contrast_native_uncovered")
            self.assertEqual(sum(b["accepted"] for b in proof["near"]["banks"]), 4)
        for view, obs in (tiny(n=5), tiny(a=0), tiny(b=0)):
            self.assertIsNone(probe(view, obs)[0].surface_enu)
        for d in (plane(), roof()):
            self.assertEqual(probe(VIEW, packet(d))[0].source, "near_depth")

    def test_depth_is_censored_before_any_geometry(self):
        initial = plane()
        source = packet(initial).depth_m
        valid = (source >= .30) & (source <= 3.)
        for bad in (.29, -1., 3.01, 47., np.nan, np.inf, -np.inf):
            replaced = packet(np.where(valid, source, bad))
            self.assertEqual(probe(VIEW, replaced), probe(VIEW, packet(initial)))
            self.assertIsNone(probe(VIEW, packet(plane(bad)))[0].surface_enu)
        for level in (.3, 1.4, 3.):
            for sigma in (0., .00025):
                d = np.full(SCALE.shape, level)+np.random.default_rng(43).normal(0., sigma, SCALE.shape)
                self.assertIsNone(probe(VIEW, packet(d))[0].surface_enu)
                step = plane()
                step[BODY] = d[BODY]
                self.assertIsNone(probe(VIEW, packet(step))[0].surface_enu)

    def test_missing_edges_waves_and_impostors(self):
        fields = [1.62*SCALE, 1.6*SCALE/(1.+(U-128)*.003), (1.55+.05*np.sin(U*.2))*SCALE,
                  1.7*SCALE+.3*np.sin(V*.25), np.where((U//3)%2 == 0, 1.12, 2.31)*SCALE]
        half = plane()
        half[:, :128] = np.nan
        fields.append(half)
        two = plane()
        two[96:158, 82:102] = np.nan
        two[96:158, 160:176] = np.nan
        fields.append(two)
        for d in fields:
            self.assertIsNone(probe(VIEW, packet(d))[0].surface_enu)
        for size in (8, 17, 31):
            tex = np.random.default_rng(71).normal(0., 1., (size, size))
            noise = cv2.resize(tex, (256, 256), interpolation=cv2.INTER_CUBIC)
            for sigma in (.015, .035, .05, .1):
                d = (1.5+sigma*noise)*SCALE
                self.assertIsNone(probe(VIEW, packet(d))[0].surface_enu)
                sparse = np.full_like(d, np.nan)
                sparse[BODY] = d[BODY]
                self.assertIsNone(probe(VIEW, packet(sparse))[0].surface_enu)
        view, native = tiny(n=12)
        for wrong in (np.fliplr(native.depth_m), np.flipud(native.depth_m),
                      np.roll(native.depth_m, 8, axis=1)):
            self.assertIsNone(probe(view, replace(native, depth_m=wrong))[0].surface_enu)
        for bad in (replace(NATIVE, stamp_ns=NATIVE.stamp_ns-20_000_001),
                    replace(NATIVE, origin=NATIVE.origin+[0., .01, 0.]),
                    replace(NATIVE, name="other")):
            self.assertIsNone(probe(view, replace(native, camera=bad))[0].surface_enu)

    def test_false_slant_patterns_with_a_real_backing_bank(self):
        for n in (6, 12):
            view, native = tiny(a=32, b=101, n=n)
            x, y = np.indices((n, n))
            impulse = np.zeros((n, n))
            impulse[n//2, n//2] = .02
            rng = np.random.default_rng(68)
            cases = [impulse, .006*(-1.)**x, .006*(-1.)**y, .006*(-1.)**(x+y),
                     .006*np.sin(.5*np.pi*x), .006*np.sin(.5*np.pi*y)]
            white = rng.normal(0., 1., (n, n))
            for sigma in (.00025, .001, .003, .006):
                cases.append(sigma*white)
            for noise in cases:
                d = native.depth_m.copy()
                d[101:101+n, 32:32+n] = 1.13+noise
                self.assertIsNone(probe(view, replace(native, depth_m=d))[0].surface_enu)

    def test_laser_ray_crossing_or_nearer_surface_vetoes_native(self):
        d = plane()
        for z in (.72, 4.2):
            view = laser([(122., 120., z)], offset=(0., 0., 0.))
            value, proof = probe(view, packet(d))
            self.assertIsNone(value.surface_enu)
            self.assertEqual(proof["near"]["near"], "physical_contradiction")
        view = laser(samples(d))
        value, proof = probe(view, packet(d))
        self.assertEqual(value.reason, "contrast_native_shared")
        self.assertGreater(len(proof["near"]["agree"]), 3)
        # A front triangle below the direct-agreement tolerance can still
        # screen the returned camera ray from a displaced scanner.
        prior = laser([(110, 110, d[110, 110])])
        nominal = probe(prior, packet(d))[0]
        screen = _add(prior, nominal.surface_enu, [[-4., .21], [4., .21], [0., -3.25]], .95)
        self.assertIsNone(probe(screen, packet(d))[0].surface_enu)
        view, native = tiny()
        miss = replace(laser([(174., 105., 5.)], offset=(.65, 0., 0.)), box=view.box)
        out, info = probe(miss, native)
        self.assertEqual(out.reason, "contrast_native_uncovered")
        self.assertGreater(info["near"]["bypass"], 0)
        through = replace(laser([(174., 105., 5.)], offset=(0., 0., 0.)), box=view.box)
        self.assertIsNone(probe(through, native)[0].surface_enu)


if __name__ == "__main__":
    unittest.main()
