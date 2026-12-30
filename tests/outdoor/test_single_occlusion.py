"""F11 camera visibility. Synthetic first returns from displaced sensor origins."""
from dataclasses import replace
import unittest

import cv2
import numpy as np

from navigation_core.outdoor import foreground, single
from tests.outdoor.test_frustum import _grid, _rig
from tests.outdoor.test_relief import laser, packet, plane, samples
from tests.outdoor.test_single import _estimate, _sphere


def _screen(z, ratio, dx, shape):
    """Build an opaque finite foreground. Drop blocked rear laser returns first."""
    rear = np.asarray(_grid(z, 11., 6))
    raw = _rig(rear)
    original = foreground.estimate(raw)
    center = raw.camera.project(original.surface_enu)[0]+[dx, 0.]
    if shape == "patch":
        u, v = np.meshgrid([-3., 0., 3.], [-4., -1.75, .5])
        points = np.column_stack((u.ravel(), v.ravel()))
    else:
        edge = .21 if shape == "thin" else .60
        points = np.array([[-4., edge], [4., edge], [0., -3.25]])
    uv = center+points
    hull = cv2.convexHull(uv.astype(np.float32))
    # Synthetic camera is the ENU origin, with optical XYZ axes.
    origin = raw.scans[0].origin
    xyz = np.column_stack(((rear[:, :2]-255.5)*rear[:, 2:]/256., rear[:, 2]))
    front_z = z*ratio
    crossing = origin+(xyz-origin)*(front_z-origin[2])/(xyz[:, 2:]-origin[2])
    screen_uv = 255.5+crossing[:, :2]*256./front_z
    dist = np.array([cv2.pointPolygonTest(hull, tuple(q), True) for q in screen_uv])
    visible = rear[dist < 0.]
    front = np.column_stack((uv, np.repeat(front_z, len(points))))
    return _rig(np.vstack((visible, front))), hull


def _add(view, point, shape, ratio):
    target, z = view.camera.project(point)
    rays = view.camera.rays(target+np.asarray(shape))
    optical_z = rays@view.camera.optical_to_enu[:, 2]
    actual = view.camera.origin+rays*(z*np.asarray(ratio)/optical_z)[:, None]
    scan = view.scans[-1]
    merged = replace(scan, points_enu=np.vstack([scan.points_enu, actual]))
    return replace(view, scans=(*view.scans[:-1], merged))


class CameraVisibility(unittest.TestCase):
    def test_168_independent_measured_front_surfaces(self):
        blocked = clear = 0
        for z in (2.5, 6.):
            for ratio in np.arange(65, 96, 5)/100.:
                for dx in range(4):
                    for shape in ("tri", "thin", "patch"):
                        view, hull = _screen(z, ratio, dx, shape)
                        f1 = foreground.estimate(view)
                        self.assertGreater(f1.confidence, .85)
                        q, _ = view.camera.project(f1.surface_enu)
                        inside = cv2.pointPolygonTest(hull, tuple(q), True) > 0.
                        result, proof = _estimate(view, native=object())
                        if inside:
                            blocked += 1
                            self.assertIsNone(result.surface_enu, (z, ratio, dx, shape))
                            self.assertEqual(proof["laser"]["decision"], "nearer_obstruction")
                            self.assertEqual(proof["near"]["near"], "laser_conflict")
                            face = proof["laser"]["occlusion"]
                            self.assertEqual(len(set(face["face"])), 3)
                            self.assertGreater(face["margin_px"], 0.)
                        else:
                            clear += 1
                            self.assertEqual(result, f1)
        self.assertEqual((blocked, clear), (112, 56))

    def test_near_edge_mirror_no_interpolation_across_holes_or_jumps(self):
        view = _rig(_grid(2.5, 11., 6))
        point = np.asarray(foreground.estimate(view).surface_enu)
        for sign in (-1, 1):
            for margin, blocked in ((.002, True), (0., True), (-.002, False), (-1., False)):
                shape = np.array([[-4., margin], [4., margin], [0., -3.25]])*[sign, 1.]
                actual = _add(view, point, shape, .8)
                self.assertEqual(single._occluded(actual, point, {}), blocked)
        cases = [([[-10., 2.], [10., 2.], [0., -5.]], .8),
                 ([[-4., .2], [4., .2], [0., -.2]], .8),
                 ([[-4., .2], [4., .2], [0., -3.25]], [.65, .80, .95]),
                 ([[-4., .2], [4., .2], [0., -3.25]], 1.12),
                 ([[-4., .2], [4., .2], [-4., .2]], .8)]
        for shape, ratio in cases:
            actual = _add(view, point, shape, ratio)
            self.assertFalse(single._occluded(actual, point, {}), (shape, ratio))

    def test_existing_pair_and_native_depth_candidates_are_also_screened(self):
        d = plane()
        for obs, source in ((samples(d), "paired_laser"), ([(110, 110, d[110, 110])], "native_shared")):
            view = laser(obs)
            nominal, proof = _estimate(view, native=packet(d))
            self.assertEqual(proof["near"]["modality"], source)
            for ratio in (.92, .95, .955):
                current = _add(view, nominal.surface_enu, [[-4., .21], [4., .21], [0., -3.25]], ratio)
                denied, record = _estimate(current, native=packet(d))
                self.assertIsNone(denied.surface_enu)
                self.assertEqual(record["near"]["near"], "nearer_obstruction")
                key = "candidate_row" if source == "paired_laser" else "candidate_native_pixel"
                self.assertIn(key, record["near"]["occlusion"])

    def test_real_radial_candidates_and_mirror_can_remain_visible(self):
        view = _sphere(3., n=1)
        scan = view.scans[-1]
        beams = scan.points_enu.astype(float)-scan.origin
        target = scan.points_enu[:, 2] < 3.02
        x = beams[target]
        beams[target] = x*(1.+1.2*x[:, 0]/np.linalg.norm(x, axis=1))[:, None]
        points = beams+scan.origin
        lo, top, hi, bottom = view.box
        ranges = []
        for sign in (1., -1.):
            axis = [sign, 1., 1.]
            q = replace(scan, points_enu=points*axis, origin=scan.origin*axis)
            box = view.box if sign > 0. else (1000.-hi, top, 1000.-lo, bottom)
            current = replace(view, scans=(q,), box=box)
            value, proof = _estimate(current)
            self.assertEqual(proof["laser"]["f1"]["reason"], "incoherent_surface")
            self.assertEqual(proof["laser"]["frustum"]["decision"], "perforated_core")
            self.assertEqual(value.reason, "radial_laser")
            ranges.append(value.range_m(current.camera))
        self.assertAlmostEqual(*ranges, places=4)


if __name__ == "__main__":
    unittest.main()
