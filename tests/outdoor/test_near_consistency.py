"""Analytic sensor-only checks. No evaluation tree, flight API or real exposure."""
from contextlib import redirect_stderr, redirect_stdout
from dataclasses import replace
from hashlib import sha256
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from navigation_core.outdoor import dense, near_backup
from navigation_core.outdoor.contracts import CameraModel, Cloud, Estimate, TargetView
from navigation_core.storage import write_json
from tests.outdoor.test_triview_replay import _fixture, _stream
from tools.outdoor import _near_segments as geo, consensus, infer, near_consistency as diag, sensors


STAMP = 2_000_000_000
CAM = CameraModel(STAMP, 256, 256, sensors.K256, np.zeros(3), np.eye(3), "front")
PHOTO = replace(CAM, width=512, height=512, K=sensors.K512)
BOX = (360., 360., 640., 640.)
V, U = np.indices((256, 256))
SCALE = np.sqrt(1.+((U-127.5)/128.)**2+((V-127.5)/128.)**2)
BODY = (abs(U-127.5) <= 24) & (abs(V-127.5) <= 24)
DEPTH = np.where(BODY, 1.2, 2.)*SCALE
EMPTY = Estimate(None, None, "rgb_sgbm", 0., 0, "surface:weak_bilateral_support")


def _point(u, v, z):
    return [(u-127.5)*z/128., (v-127.5)*z/128., z]


def _scan(points, origin=(0., 0., -1.), age=50):
    return Cloud(STAMP-age*1_000_000, np.asarray(points).reshape(-1, 3), origin)


def _see(surface, scan):
    return geo.observe(surface, CAM, STAMP, scan, BOX)


def _brute(origin, endpoints, s):
    # Direct Moller-Trumbore over the explicitly measured small triangles,
    # independently of the clipped traversal and inverse plane equations.
    y, x = np.nonzero(s.cells)
    a = np.column_stack((x, y))
    corners = a[:, None]+np.array([[0, 0], [1, 0], [0, 1], [1, 1]])
    uv = corners[:, [[0, 1, 3], [0, 3, 2]]].reshape(-1, 3, 2)
    points = CAM.rays(uv)*s.slant[uv[:, :, 1], uv[:, :, 0], None]
    ab, ac = points[:, 1]-points[:, 0], points[:, 2]-points[:, 0]
    offset = origin-points[:, 0]
    q = np.cross(offset, ab)
    out = np.full(len(endpoints), np.inf)
    for i, end in enumerate(endpoints):
        d = end-origin
        p = np.cross(d, ac)
        det = (p*ab).sum(axis=1)
        with np.errstate(divide="ignore", invalid="ignore"):
            u = (offset*p).sum(axis=1)/det
            v = (q*d).sum(axis=1)/det
            t = (ac*q).sum(axis=1)/det
        use = ((u >= 0.) & (v >= 0.) & (u+v <= 1.) & (abs(det) > 1.e-14) & (t > 0.) & (t <= 1.))
        if use.any():
            out[i] = t[use].min()
    return out


class Physical(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.plane = geo.surface(CAM, 1.2*SCALE)
        cls.patch = geo.surface(CAM, DEPTH)

    def test_finite_ray_and_visible_direction_are_independent(self):
        for z, label in ((1.2, "same_surface"), (1.0, "laser_before"),
                         (1.28, "uncertain"), (2.2, "crossed")):
            obs = _see(self.plane, _scan([_point(136, 118, z)]))
            self.assertEqual(geo.COMPARISONS[obs.comparison[0]], label)
            if z == 1.0:
                self.assertFalse(np.isfinite(obs.hits.t[0]))
            if z == 2.2:
                self.assertAlmostEqual(obs.hits.t[0], (1.2+1.)/(2.2+1.), places=6)
                self.assertEqual(geo.SEGMENTS[obs.segment_class[0]], "through")
        # Even outside the optical frame, an actual finite segment may
        # pass through an observed face in the central image.
        obs = _see(self.plane, _scan([[2.8, 0., 2.]], (-2., 0., 0.)))
        self.assertFalse(obs.nearest.any())
        self.assertEqual(geo.SEGMENTS[obs.segment_class[0]], "through")
        self.assertAlmostEqual(obs.hits.t[0], .6, places=6)

    def test_first_of_two_intersections_and_no_bridge_at_a_depth_edge(self):
        s = geo.surface(CAM, np.where(U > 175, 1., 2.)*SCALE)
        origin = np.array([.8, 0., 0.])
        end = np.array([[0., 0., 3.]])
        hit = geo.intersect(s, origin, end)
        self.assertAlmostEqual(hit.t[0], 1./3., places=8)
        self.assertTrue(hit.pixel[0, 0] > 175)
        self.assertFalse(s.cells[:, 175].any())
        self.assertEqual(s.kind[128, 175], geo.EDGE)
        # A grazing segment is uninformative even when it mathematically intersects.
        tangent = _see(self.plane, _scan([[5., 0., 1.25]], (-5., 0., 1.15)))
        self.assertEqual(geo.SEGMENTS[tangent.segment_class[0]], "grazing")

    def test_opposite_face_is_never_a_common_view(self):
        # Both lasers land at the same camera pixel and measured range.
        # One approaches from behind the measured surface.
        front = _see(self.plane, _scan([[0., 0., 1.2]], (0., 0., -1.)))
        back = _see(self.plane, _scan([[0., 0., 1.2]], (0., 0., 2.)))
        self.assertEqual(geo.COMPARISONS[front.comparison[0]], "same_surface")
        self.assertEqual(geo.COMPARISONS[back.comparison[0]], "opposite_face")
        through = _see(self.plane, _scan([[0., 0., .8]], (0., 0., 2.)))
        self.assertEqual(geo.SEGMENTS[through.segment_class[0]], "opposite_face")
        self.assertEqual(geo.COMPARISONS[through.comparison[0]], "opposite_face")
        self.assertFalse(len(diag._controls(self.plane, through)[0]))

    def test_small_mesh_traversal_matches_exhaustive_triangle_intersection(self):
        depth = np.full_like(SCALE, 47.)
        area = np.s_[109:144, 111:148]
        depth[area] = (1.4+.01*np.sin(U[area]/3.)+.02*np.sin(V[area]/8.))*SCALE[area]
        depth[116:124, 118:122] = np.nan
        depth[127:140, 142:146] -= .20
        s = geo.surface(CAM, depth)
        rng = np.random.default_rng(50)
        for origin in (np.zeros(3), np.array([.15, -.21, -.8]), np.array([-.5, .16, .08])):
            ends = rng.normal(0., .27, (160, 3))
            ends[:, 2] += 1.65
            actual = geo.intersect(s, origin, ends)
            expected = _brute(origin, ends, s)
            self.assertGreater(np.isfinite(expected).sum(), 10)
            np.testing.assert_allclose(actual.t, expected, atol=1.e-8, rtol=0.)
            self.assertLess(actual.tested_cells, len(ends)*128)

    def test_invalid_depth_erasure_cutoffs_and_stuck_radius(self):
        valid = np.where(BODY, 1.2*SCALE, np.nan)
        model = geo.surface(CAM, valid)
        for value in (47., .299, 3.001, np.inf, -1.):
            d = geo.surface(CAM, np.where(BODY, valid, value))
            for key in ("slant", "z", "kind", "cells", "faces"):
                np.testing.assert_array_equal(getattr(d, key), getattr(model, key))
        self.assertEqual(model.kind[102, 126], geo.NONE)
        self.assertEqual(model.kind[104, 126], geo.HOLE)
        for d, kind in ((.3, geo.LIMIT), (3., geo.LIMIT), (1.4, geo.WEAK)):
            s = geo.surface(CAM, np.full_like(SCALE, d))
            self.assertEqual(s.kind[128, 128], kind)
            self.assertEqual(_see(s, _scan([[0., 0., 4.]])).segment_class[0], 2)
        s = geo.surface(CAM, np.full_like(SCALE, np.nan))
        self.assertFalse(s.bounds)
        self.assertTrue(np.isinf(_see(s, _scan([[0., 0., 4.]])).hits.t[0]))

    def test_same_projection_can_be_a_real_bypass_or_a_real_crossing(self):
        end = [_point(127.5, 127.5, 2.2)]
        packet = TargetView(CAM, BOX, (), DEPTH)
        for shift, kind in ((0., "through_candidate"), (1.20, "outside_candidate_prism")):
            scan = _scan(end, (shift, 0., -1.))
            view = TargetView(PHOTO, BOX, (scan,))
            old = near_backup.supplement(EMPTY, view, packet)
            self.assertTrue(old.reason.endswith("near_lidar_conflict"))
            obs = _see(self.patch, scan)
            legacy = diag._legacy(view, CAM, packet.depth_m, self.patch, obs)
            self.assertEqual(legacy["raw_conflicts"], 1)
            self.assertEqual(legacy["row_"+kind], 1)

    def test_secondary_beams_pixel_veto_and_timestamp(self):
        cloud = _scan([[0., 0., 1.2], [0., 0., 2.2], [0., 0., 2.2]])
        obs = _see(self.patch, cloud)
        self.assertEqual(obs.row.tolist(), [0])
        view = TargetView(PHOTO, BOX, (cloud,))
        legacy = diag._legacy(view, CAM, DEPTH.astype(np.float32), self.patch, obs)
        self.assertEqual(legacy["conflicting_and_agreeing"], 1)
        self.assertEqual(legacy["row_same_beam_behind_first"], 2)
        self.assertEqual(legacy["opposed_pixels"], 1)
        distinct = replace(cloud, origin=(.12, 0., -1.), points_enu=cloud.points_enu[:2])
        sample = _see(self.patch, distinct)
        self.assertEqual(len(sample.row), 2)
        self.assertEqual(sample.nearest.sum(), 1)
        shadow = diag._legacy(replace(view, scans=(distinct,)), CAM, DEPTH.astype(np.float32),
                              self.patch, sample)
        self.assertEqual(shadow["row_same_pixel_behind_first"], 1)
        for age in (-1, 201):
            scan = _scan([[0., 0., 2.]], age=age)
            obs = _see(self.plane, scan)
            self.assertFalse(obs.aligned)
            self.assertEqual(geo.SEGMENTS[obs.segment_class[0]], "timing")
            self.assertEqual(geo.COMPARISONS[obs.comparison[0]], "timing")
        self.assertFalse(_see(self.plane, _scan([])).nearest.any())

    def test_transformed_origins_and_missing_support_cannot_create_a_vote(self):
        rotation = np.array([[0., 1., 0.], [0., 0., 1.], [1., 0., 0.]])
        centre = np.array([15., 8., 1.])
        cam = replace(CAM, optical_to_enu=rotation, origin=centre)
        scan = _scan([_point(140., 122., 2.2), _point(126., 126., 1.2)], (.1, .05, -1.))
        transformed = replace(scan, origin=centre+rotation @ scan.origin,
                              points_enu=centre+scan.points_enu @ rotation.T)
        expected = _see(self.plane, scan)
        model = geo.surface(cam, 1.2*SCALE)
        got = geo.observe(model, cam, STAMP, transformed, BOX)
        np.testing.assert_array_equal(got.comparison, expected.comparison)
        np.testing.assert_array_equal(got.pixels, expected.pixels)
        late = geo.observe(model, cam, STAMP+20_000_001, transformed, BOX)
        self.assertFalse(late.aligned)
        self.assertTrue((late.comparison[late.nearest] == geo.COMPARISONS.index("timing")).all())
        empty = _see(self.plane, _scan([]))
        band = diag._Band()
        band.add(empty, 0)
        stats = band.result()
        self.assertEqual(stats["counts"]["no_projected_beams"], 1)
        self.assertEqual(stats["counts"]["no_comparable_beams"], 1)
        self.assertEqual(stats["counts"]["no_plane"], 1)
        self.assertEqual(stats["errors"]["normal"], dict(n=0, status="none"))

    def test_history_never_supplies_current_votes_and_perturbations_share_pixels(self):
        rows = [_point(u, v, 1.2) for u in range(56, 200, 12) for v in range(56, 200, 12)]
        obs = _see(self.plane, _scan(rows))
        ids, values = diag._controls(self.plane, obs)
        self.assertGreater(len(ids), 100)
        self.assertTrue(all(len(v) == len(ids) for v in values.values()))
        self.assertLess(np.max(abs(values["nominal"])), 1.e-6)
        self.assertAlmostEqual(np.median(values["offset_z_plus"]), .005, places=6)
        self.assertLess(np.median(values["slant_as_z"]), -.04)
        scans = [_scan([[0., 0., 2.]], age=age) for age in (450, 350, 250, 150)]
        counts = diag._repeat(self.plane, CAM, STAMP, scans+[_scan(rows)], BOX, obs)
        self.assertEqual(counts["older_sweeps"], 3)
        self.assertEqual(counts["through_current_cells"], 0)
        self.assertEqual(counts["through_also_in_two_history"], 0)


class SealedReadOnly(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        temp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(temp.cleanup)
        home = Path(temp.name)
        cls.central, cls.lateral = home/"central"/"sensor", home/"sides"/"sensor"
        cls.inputs = home/"f4"
        for key, group in (("10", "try"), ("21", "hit"), ("39", "empty"), ("42", "try")):
            folder = cls.central/key
            _fixture(folder, cls.lateral, group)
            if key == "10":
                cam, scans = sensors.read_observation(folder)
                point = cam.origin+cam.optical_to_enu[:, 2]*2.2
                local = (point-scans[0].origin).astype(np.float32)
                np.savez(folder/"lidar.npz", **{"s%d"%i: local[None] for i in range(5)})
                np.savez(folder/"depth.npz", perspective=DEPTH.astype(np.float32))
                for name in consensus.ORDER[:2]:
                    write_json(folder/name, dict(diag._read(folder/name), box=list(BOX)))
                write_json(folder/"consensus.json", consensus.aggregate(folder))
        cam, _ = sensors.read_observation(cls.central/"21")
        hit = Estimate(cam.origin+cam.optical_to_enu[:, 2]*5.2, None, "lidar", .73, 9)
        with redirect_stdout(io.StringIO()), \
             patch.object(dense, "estimate", side_effect=[EMPTY, EMPTY, hit, hit, EMPTY, EMPTY]):
            infer.run(cls.central, cls.inputs, ["F4", "F4N"], negative=True, receipt="consensus.json",
                      lateral=cls.lateral)
        folders = sorted(cls.central.iterdir())
        q2, side = sha256(), sha256()
        for folder in folders:
            q2.update(f"{diag._sha((folder/'consensus.json').read_bytes())}  sensor/{folder.name}/consensus.json\n".encode())
        for path in sorted(cls.lateral.glob("*/side.json")):
            side.update(path.read_bytes())
        cls.pins = dict(_COUNT=4, _SENSOR=diag.frozen.sensor_manifest(folders), _Q2=q2.hexdigest(),
                        _SIDE_STREAM=side.hexdigest(), _F4_STREAM=_stream(cls.inputs))

    def run_sealed(self, **pins):
        with patch.multiple(diag.frozen, **dict(self.pins, **pins)), \
             patch.object(infer, "infer", side_effect=AssertionError("no observations purchased")), \
             patch.object(sensors, "stereo_observations", side_effect=AssertionError("no side views")):
            return diag.run(self.central, self.lateral, self.inputs)

    def test_four_complete_stations_anonymous_and_unchanged(self):
        def listing():
            return {p: _sha_path(p) for p in self.inputs.parent.rglob("*") if p.is_file()}
        def _sha_path(p):
            return diag._sha(p.read_bytes())
        original = listing()
        report = self.run_sealed()
        self.assertEqual(report, self.run_sealed())
        self.assertEqual(original, listing())
        self.assertEqual(report["count"], 4)
        self.assertEqual(list(report["cameras"]), ["front"])
        groups = report["cameras"]["front"]["groups"]
        for key in ("preserved", "conflict", "other_trigger", "unboxed"):
            self.assertEqual(groups[key]["counts"]["stations"], 1)
        legacy = groups["conflict"]["f4n_conflicts"]
        self.assertEqual(legacy["core_opposed"], 1)
        self.assertEqual(legacy["row_through_candidate"], 1)
        self.assertEqual(legacy["through_candidate_plane"], 1)
        self.assertEqual(legacy["stations_with_through_candidate"], 1)
        self.assertEqual(groups["conflict"]["exposure_status"], "insufficient")
        self.assertEqual(groups["conflict"]["regions"]["core"]["plane"], "insufficient")
        self.assertEqual(groups["unboxed"]["regions"]["unboxed"]["plane"], "none")
        self.assertEqual(groups["other_trigger"]["counts"]["no_near_pixels"], 1)
        self.assertEqual(groups["conflict"]["historical"]["through_also_in_two_history"], 1)
        encoded = diag._encode(report).decode()
        for secret in ("Synthetic target", "s0", "model_cny", "endpoint", "detector.json",
                       "point_counts", "surface_enu", "instance", "identity", "reference.json"):
            self.assertNotIn(secret, encoded)
        digest = report.pop("report_sha")
        self.assertEqual(digest, diag._sha(diag._encode(report)))

    def test_enforce_sources_then_original_decisions_before_diagnosis(self):
        self.assertEqual(diag.frozen._COUNT, 228)
        with self.assertRaises(ValueError):
            diag.run(self.central, self.lateral, self.inputs)
        for path in (self.inputs/"21.json", self.central/"10"/"lidar.npz",
                     self.central/"39"/"tile1.json", self.central/"42"/"depth.npz",
                     self.lateral/"10-l"/"image.png"):
            saved = path.read_bytes()
            try:
                path.write_bytes(saved+b" ")
                with self.assertRaises(ValueError):
                    self.run_sealed()
            finally:
                path.write_bytes(saved)
        path = self.inputs/"42.json"
        saved = path.read_bytes()
        try:
            packet = diag._read(path)
            packet["estimates"][1]["reason"] = "forged_veto"
            write_json(path, packet)
            with patch.object(geo, "observe", side_effect=AssertionError("too early")):
                with self.assertRaisesRegex(ValueError, "F4N replay"):
                    self.run_sealed(_F4_STREAM=_stream(self.inputs))
        finally:
            path.write_bytes(saved)

    def test_no_exposure_details_printed_on_failure(self):
        stdout, stderr = io.StringIO(), io.StringIO()
        with redirect_stdout(stdout), redirect_stderr(stderr), self.assertRaises(SystemExit):
            diag.main([str(p) for p in (self.central, self.lateral, self.inputs)])
        self.assertFalse(stdout.getvalue())
        self.assertEqual(stderr.getvalue(), "D native sensor consistency check failed\n")


if __name__ == "__main__":
    unittest.main()
