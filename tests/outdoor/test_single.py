"""F11. Calibrated synthetic single-rig cases only."""
from dataclasses import replace
import json
import unittest
from unittest.mock import patch

import numpy as np

from navigation_core.outdoor import foreground, frustum, near_pair, single
from navigation_core.outdoor.contracts import Cloud, TargetView
from tests.outdoor.test_frustum import CAM, _grid, _rig
from tests.outdoor.test_relief import (BODY, EMPTY, RGB, SCALE, U, VIEW, laser, packet,
                                       plane, roof, samples)


def _sphere(z, n=5):
    """One central camera. A displaced laser measures the sphere or back wall."""
    origin = np.array([0., .08, -1.])
    center = np.array([0., .15*z, z])
    c = center-origin
    scans = []
    for i in range(5-n, 5):
        az, elev = np.meshgrid(np.arange(500)*(2.*np.pi/500)+i*.002,
                              np.deg2rad(np.linspace(-52., 7., 40)))
        d = np.column_stack([q.ravel() for q in (np.sin(az)*np.cos(elev), -np.sin(elev),
                                                 np.cos(az)*np.cos(elev))])
        proj = d@c
        disc = proj**2-(c@c-(z*.17)**2)
        t = proj-np.sqrt(np.maximum(0., disc))
        wall = (z+7.)/np.maximum(.03, d[:, 2])
        lengths = np.where((disc > 0.) & (t > 0.), t, np.minimum(wall, 55.))
        scans.append(Cloud(CAM.stamp_ns-420_000_000+i*100_000_000, origin+d*lengths[:, None], origin))
    return TargetView(CAM, tuple(np.array([195, 231, 315, 356])*1000./512.), tuple(scans))


def _estimate(view, image=None, native=None):
    proof = {}
    result = single.estimate(view, image, native, evidence=proof)
    json.dumps(proof, allow_nan=False)
    if result.surface_enu is not None:
        record = proof["laser"] if proof["near"]["modality"] == "preserved" else proof["near"]
        if result.source == "lidar":
            scan = view.scans[-1]
            assert record["scan_ns"] == scan.stamp_ns
            row = record["selected_row"]
            assert tuple(scan.points_enu[row]) == result.surface_enu
            vec = scan.points_enu[row]-scan.origin
            np.testing.assert_allclose(record["direction_enu"], vec/np.linalg.norm(vec))
        else:
            u, v = record["native_pixel"]
            measured = native.camera.origin+native.camera.rays([u, v])*float(native.depth_m[v, u])
            assert tuple(measured) == result.surface_enu
            assert record["depth_ns"] == native.camera.stamp_ns
    return result, proof


class SingleLaser(unittest.TestCase):
    def test_protect_reliable_f1_and_forbid_other_views(self):
        with patch.object(frustum.visibility, "_side", side_effect=AssertionError("side view")), \
             patch.object(near_pair, "supplement", side_effect=AssertionError("depth")):
            for z in (1.3, 6., 19., 30.):
                view = _rig(_grid(z, 48.))
                original = foreground.estimate(view)
                actual, proof = _estimate(view, native=object())
                self.assertEqual(original, actual)
                self.assertAlmostEqual(actual.range_m(CAM), z, delta=.08)
                self.assertEqual(proof["laser"]["modality"], "f1_laser")
                self.assertEqual(proof["laser"]["primary"]["decision"], "preserved")
                self.assertIs(single.supplement(original, None, object()), original)
        with self.assertRaises(TypeError):
            single.estimate(view, others=[])

    def test_true_displaced_beams_resolve_some_but_not_all_shadows(self):
        view = _sphere(2.4)
        actual, proof = _estimate(view)
        self.assertEqual(actual, foreground.estimate(view))
        self.assertEqual(proof["laser"]["primary"]["decision"], "preserved_after_bypass")
        bypass = proof["laser"]["radial"]["bypass"]
        self.assertGreaterEqual(len(bypass), 10)
        self.assertEqual(len({row["rear"] for row in bypass}), len(bypass))
        self.assertTrue(all(r["margin_px"] >= .28 and r["beam_margin"] >= .009
                            and len(set(r["face"])) == 3 for r in bypass))
        blocked, proof = _estimate(_sphere(1.1), native=object())
        self.assertIsNone(blocked.surface_enu)
        self.assertEqual(blocked.reason, "single:perforated_core")
        self.assertEqual(proof["near"]["near"], "laser_conflict")

    def test_f10_surface_without_any_stereo_pair_or_depth(self):
        view = laser(samples(roof(), (54, 203), (50, 203), 4))
        self.assertIsNone(foreground.estimate(view).surface_enu)
        with patch.object(frustum.visibility, "_side", side_effect=AssertionError("side view")):
            value, proof = _estimate(view, native=object())
        self.assertEqual(value.reason, "frustum_laser")
        self.assertEqual(proof["laser"]["modality"], "frustum_laser")
        self.assertGreaterEqual(value.support, 7)
        for image in (.1, .3, 1.4, 3., 47., np.nan):
            contaminated = replace(view, depth_m=np.full((512, 512), image, np.float32))
            self.assertEqual(single.laser(contaminated), value)

    def test_no_current_or_repeated_directions_cannot_gain_support(self):
        box = _rig(_grid())
        history = _rig(_grid(), age=301_000_000).scans
        for latest in (_rig([]), _rig(_grid(), age=200_000_001), _rig([(250., 250., 2.)]*50),
                       _rig([(250., 250., 2.), (260., 260., 2.)]*50),
                       _rig([(u, 250., 2.) for u in range(220, 291)])):
            out, _ = _estimate(replace(box, scans=history+latest.scans))
            self.assertIsNone(out.surface_enu)
        self.assertIsNotNone(_estimate(_rig(_grid(), age=200_000_000))[0].surface_enu)
        repeated = _rig(_grid()[::-1]*3)
        self.assertEqual(_estimate(repeated)[0], _estimate(box)[0])
        # Arbitrarily many returns on a single physical ray may project
        # to distinct camera pixels. They cannot form a surface.
        scanner = np.array([.0, .08, -1.])
        d = np.array([.04, -.03, 1.])
        points = scanner+np.linspace(1.6, 15., 40)[:, None]*d
        scan = replace(box.scans[0], origin=scanner, points_enu=points)
        self.assertIsNone(_estimate(replace(box, scans=(scan,)))[0].surface_enu)

    def test_slope_clipped_silhouette_mirror_and_real_front_blocker(self):
        for slope in (-.003, .003, 0.):
            wall = [(u+.23, v+.41, 3.7/(1.+slope*(u-250))) for u in range(150, 350, 5)
                    for v in range(170, 345, 6)]
            self.assertIsNone(_estimate(_rig(wall))[0].surface_enu)
        near = _rig(_grid()+[(255., 255., .55)])
        self.assertIsNone(_estimate(near)[0].surface_enu)
        points = [(u+.2, v+.3, 3.6 if u < 68 and 184 < v < 276 else 14.)
                  for u in range(-95, 175, 6) for v in range(91, 354, 6)]
        a = _estimate(_rig(points, (0, 164, 80, 296)))[0]
        b = _estimate(_rig([(511.-u, v, z) for u, v, z in points], (432, 164, 512, 296)))[0]
        self.assertAlmostEqual(a.range_m(CAM), b.range_m(CAM), delta=.12)

    def test_no_interleaved_layer_can_be_healed_by_depth(self):
        for step, period in ((3, 2), (5, 3), (7, 4)):
            for phase in range(period):
                hits = [(u, v, 4.1 if z == 2.5 and
                         (int((u-170)/step)+int((v-170)/step)+phase) % period == 0 else z)
                        for u, v, z in _grid(2.5, 10., step)]
                value, proof = _estimate(_rig(hits), native=object())
                self.assertIsNone(value.surface_enu)
                self.assertEqual(proof["near"]["near"], "laser_conflict")


class SingleNative(unittest.TestCase):
    def test_independent_measured_native_surface_and_colocated_votes(self):
        for depth in (roof(), plane()):
            absent, pa = _estimate(VIEW, native=packet(depth))
            self.assertEqual(absent.reason, "single_native_uncovered")
            self.assertEqual(pa["near"]["modality"], "native_uncovered")
            self.assertGreaterEqual(len(pa["near"]["core_cells"]), 9)
            self.assertGreaterEqual(sum(pa["near"]["cliffs"]), 3)
            shared, pb = _estimate(laser([(122, 122, depth[122, 122])]), native=packet(depth))
            self.assertEqual(shared.reason, "single_native_shared")
            self.assertEqual(absent.surface_enu, shared.surface_enu)
            self.assertEqual(len(pb["near"]["agree"]), 1)
            measured = laser(samples(depth))
            paired, pc = _estimate(measured, native=packet(depth))
            self.assertEqual(paired.reason, "near_paired_laser")
            self.assertEqual(paired, near_pair.supplement(EMPTY, measured, packet(depth)))
            self.assertEqual(pc["near"]["modality"], "paired_laser")

    def test_non_native_packets_limits_noise_repeated_stripes_and_timing(self):
        rng = np.random.default_rng(567)
        original = packet(plane())
        cam = original.camera
        turn = np.array([[0., 0., 1.], [0., 1., 0.], [-1., 0., 0.]])
        for altered in (replace(cam, stamp_ns=cam.stamp_ns-20_000_001),
                        replace(cam, optical_to_enu=cam.optical_to_enu@turn),
                        replace(cam, origin=cam.origin+[.08, 0., 0.]),
                        replace(cam, K=cam.K+np.diag([.02, 0., 0.]))):
            self.assertIsNone(_estimate(VIEW, native=replace(original, camera=altered))[0].surface_enu)
        blank = single.laser(VIEW)
        for limit in (.2999, .30, 1.4, 3., 3.0001, 47., np.inf, np.nan):
            d = np.full((256, 256), limit)
            self.assertEqual(_estimate(VIEW, native=packet(d))[0], blank)
            d[BODY] += rng.normal(0., .00025, d[BODY].shape)
            self.assertEqual(_estimate(VIEW, native=packet(d))[0], blank)
        for d in (1.45*SCALE, roof(np.nan), plane(np.nan), (1.58+.002*(U-128))*SCALE,
                  np.where(U//6 % 2, 1.4, 2.2)*SCALE):
            self.assertEqual(_estimate(VIEW, native=packet(d))[0], blank)

    def test_unavailable_ranges_are_erased_before_every_vote(self):
        rng = np.random.default_rng(581)
        depth = roof()
        depth[:, :17] = np.nan
        depth[:, 211:] = np.nan
        changed = depth.copy()
        invalid = ~(np.isfinite(changed) & (changed >= .3) & (changed <= 3.))
        changed[invalid] = rng.choice([.15, 3.01, 12., 47., np.nan, np.inf], invalid.sum())
        for view in (VIEW, laser(samples(depth))):
            reference = _estimate(view, native=packet(depth))
            self.assertIsNotNone(reference[0].surface_enu)
            self.assertEqual(reference, _estimate(view, native=packet(changed)))

    def test_genuine_crossing_and_competing_depth(self):
        depth = plane()
        for value in (.55, 6.):
            view = laser([(122, 122, value)], offset=(0., 0., 0.))
            actual, proof = _estimate(view, native=packet(depth))
            self.assertIsNone(actual.surface_enu)
            self.assertEqual(proof["near"]["near"], "physical_contradiction")
        other = depth.copy()
        other[:, 128:] = 2.05*SCALE[:, 128:]
        self.assertIsNone(_estimate(VIEW, native=packet(other))[0].surface_enu)
        # One penetrating beam invalidates an otherwise well-supported patch.
        points = samples(depth)+[(123, 123, 6.)]
        view = laser(points, offset=(0., 0., 0.))
        self.assertIsNone(_estimate(view, native=packet(depth))[0].surface_enu)

    def test_displaced_edges_and_off_axis_mirror(self):
        shift = 13
        field = np.roll(plane(), shift, axis=1)
        image = np.full((512, 512, 3), 25, np.uint8)
        image[198:314, 184+2*shift:332+2*shift] = 190
        positive = _estimate(VIEW, image, packet(field))[0]
        self.assertEqual(positive.source, "near_depth")
        for other in (np.roll(field, 8, axis=1), np.fliplr(field)):
            actual, proof = _estimate(VIEW, image, packet(other))
            self.assertIsNone(actual.surface_enu)
            self.assertNotEqual(proof["near"]["near"], "accepted")


if __name__ == "__main__":
    unittest.main()
