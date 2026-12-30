"""Synthetic calibrated rays and surfaces only. No captures or evaluator input."""
from dataclasses import asdict, replace
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from navigation_core.outdoor import near_backup, relief
from navigation_core.outdoor.contracts import CameraModel, Cloud, Estimate, TargetView
from navigation_core.storage import write_json
from tools.outdoor import infer


STAMP = 4_000_000_000
RGB = CameraModel(STAMP, 512, 512, [[256., 0., 255.5], [0., 256., 255.5], [0., 0., 1.]],
                  [13., -16., 1.2], [[0., 0., 1.], [1., 0., 0.], [0., 1., 0.]], "fixture")
NATIVE = replace(RGB, width=256, height=256, K=[[128., 0., 127.5], [0., 128., 127.5], [0., 0., 1.]])
BOX = tuple(v*1000./256. for v in (80, 80, 176, 176))
VIEW = TargetView(RGB, BOX, ())
EMPTY = Estimate(None, None, "rgb_sgbm", 0., 0, "no_surface")
V, U = np.indices((256, 256))
SCALE = np.sqrt(1. + ((U-127.5)/128.)**2 + ((V-127.5)/128.)**2)
BODY = np.s_[99:157, 92:166]


def packet(d):
    return TargetView(NATIVE, BOX, (), d)


def laser(samples, offset=(0., .08, -1.), age=50_000_000):
    uv, dist = np.asarray(samples)[:, :2], np.asarray(samples)[:, 2]
    xyz = NATIVE.origin+NATIVE.rays(uv)*dist[:, None]
    origin = NATIVE.origin+NATIVE.optical_to_enu@np.asarray(offset)
    return replace(VIEW, scans=(Cloud(STAMP-age, xyz, origin),))


def roof(background=2.68, slope=.82):
    d = background*SCALE
    z = 1.26 + slope*np.sqrt(((U-128)/35.)**2+.6*((V-128)/33.)**2)
    d[BODY] = (z*SCALE)[BODY]
    return d


def plane(background=2.60):
    d = background*SCALE
    d[BODY] = (1.34*SCALE)[BODY]
    return d


def samples(d, x=(100, 161), y=(104, 153), step=6):
    return [(u, v, d[v, u]) for v in range(*y, step) for u in range(*x, step)]


def measured(view, d):
    proof = {}
    result = relief.supplement(EMPTY, view, packet(d) if d is not None else None, evidence=proof)
    json.dumps(proof, allow_nan=False)
    if result.surface_enu is not None and result.source == "lidar":
        assert tuple(view.scans[-1].points_enu[proof["selected_row"]]) == result.surface_enu
    return result, proof


class ReliefTests(unittest.TestCase):
    def test_preserve_all_f4_estimates_before_reading_another_input(self):
        for source in ("lidar", "rgb_parallax", "rgb_sgbm", "other"):
            baseline = Estimate((1., 0., 0.), (1.2, .5, .3), source, .1, 1, "original")
            self.assertIs(relief.supplement(baseline, None, None), baseline)

    def test_nonplanar_surface_alone_must_have_measured_boundaries(self):
        d = roof()
        out, proof = measured(VIEW, d)
        self.assertEqual(out.source, "near_depth")
        self.assertAlmostEqual(out.range_m(RGB), 1.26, delta=.04)
        uv = proof["native_pixel"]
        u, v = uv
        np.testing.assert_allclose(NATIVE.project(out.surface_enu)[0], uv, atol=1.e-6)
        self.assertAlmostEqual(out.range_m(RGB), packet(d).depth_m[v, u], places=6)
        self.assertIs(measured(VIEW, roof(np.nan))[0], EMPTY)
        self.assertIs(measured(VIEW, plane())[0], EMPTY)

    def test_independent_laser_edges_and_relief_survive_false_depth(self):
        d = roof()
        self.assertGreater(np.ptp(d[BODY]), .8)
        points = samples(d, (54, 203), (50, 203), 4)
        view = laser(points)
        result, proof = measured(view, None)
        self.assertEqual(result.reason, "relief_laser")
        self.assertLess(abs(result.range_m(RGB)-1.26), .12)
        self.assertEqual(len(set(map(tuple, proof["supporting_cells"]))), result.support)
        for other in (plane(), d*.3, np.full(d.shape, 1.4), np.full(d.shape, 47.), np.full(d.shape, np.nan)):
            self.assertEqual((result, proof), measured(view, other))
        self.assertEqual(measured(laser(points[::-1]+points*2), None)[0], result)
        fail, rec = measured(laser(points+[(127, 127, .71)]), d)
        self.assertIs(fail, EMPTY)
        self.assertEqual(rec["near"], "laser_conflict")

    def test_true_laser_range_is_not_truncated_at_depth_envelope(self):
        d = plane()*13.
        hits = samples(d, (54, 203), (50, 203), 4)
        view = laser(hits)
        output, _ = measured(view, np.full(U.shape, 1.4))
        self.assertGreater(output.range_m(RGB), 15.)
        self.assertEqual(output, measured(view, None)[0])

    def test_near_laser_verification_requires_real_distributed_directions(self):
        d = roof(np.nan)
        raw = samples(d)
        result, proof = measured(laser(raw), d)
        self.assertEqual(result.reason, "relief_verified_laser")
        self.assertGreaterEqual(result.support, 10)
        self.assertEqual(result, measured(laser(raw[::-1]*3), d)[0])
        self.assertEqual(len(proof["agree"]), len({tuple(p[:2]) for p in proof["agree"]}))
        for few in (raw[:1]*70, raw[:4], [(126+i*.1, 127., d[127, 126]) for i in range(20)]):
            self.assertIs(measured(laser(few), d)[0], EMPTY)

    def test_native_limits_and_invariance_to_every_unreliable_sample(self):
        d = roof(47.)
        view = laser(samples(d))
        true = measured(view, d)
        self.assertIsNotNone(true[0].surface_enu)
        for val in (0., .299, -np.inf, 3.001, 47., np.inf, np.nan):
            self.assertEqual(true, measured(view, np.where(d > 3., val, d)))
        shuffled = np.random.default_rng(910).choice([0., np.nan, 8., 3.001, .298], size=d.shape)
        self.assertEqual(true, measured(view, np.where(d > 3., shuffled, d)))
        special = np.full(U.shape, np.nan)
        special[128, 124:128] = [.29999, .30, 3., 3.00001]
        grid = relief._native_grid(packet(special), {})
        np.testing.assert_array_equal(grid.source[128, 124:128], [0., np.float32(.30), 3., 0.])
        for val in (.299, .30, 3., 3.001, np.nan, np.inf, 47.):
            self.assertIs(measured(view, np.full(U.shape, val))[0], EMPTY)

    def test_wrong_constant_jitter_slope_and_false_boundaries(self):
        rng = np.random.default_rng(33)
        for sigma in (0., .00025, .002, .010):
            fake = 1.4+rng.normal(0., sigma, U.shape)
            isolated = np.full(U.shape, np.nan)
            isolated[BODY] = fake[BODY]
            for d in (fake, isolated):
                self.assertIs(measured(laser(samples(d)), d)[0], EMPTY)
        slope = SCALE/(.66+.0015*(V-128.)+.001*(U-128.))
        fragmented = slope.copy()
        fragmented[(U % 31 == 0) | (V % 37 == 0)] = np.nan
        edge = np.roll(roof(np.nan), 101, axis=1)
        for d in (slope, fragmented, edge, 1.3*SCALE, 2.9*SCALE, plane(47.)):
            self.assertIs(measured(VIEW, d)[0], EMPTY)
        self.assertIs(measured(laser(samples(plane(47.))), plane(47.))[0], EMPTY)
        # An isolated 1-pixel line of higher readings is not a measured bank.
        stripe = roof(np.nan)
        stripe[99:157, [91, 166]] = 2.8
        self.assertIs(measured(VIEW, stripe)[0], EMPTY)

    def test_misaligned_wrong_box_stale_and_preceding_cloud_are_not_substitutes(self):
        d = roof()
        view = laser(samples(d))
        current = packet(d)
        for camera in (replace(NATIVE, name="other"), replace(NATIVE, stamp_ns=STAMP+20_000_001),
                       replace(NATIVE, origin=NATIVE.origin+[.02, 0., 0.]), replace(NATIVE, optical_to_enu=np.eye(3)),
                       replace(NATIVE, K=[[128., 0., 128.5], [0., 128., 127.5], [0., 0., 1.]])):
            self.assertIs(relief.supplement(EMPTY, view, replace(current, camera=camera)), EMPTY)
        for wrong in (replace(current, box=(1, 1, 100, 100)), replace(current, scans=view.scans)):
            self.assertIs(relief.supplement(EMPTY, view, wrong), EMPTY)
        self.assertIs(measured(laser(samples(d), age=200_000_001), d)[0], EMPTY)
        self.assertIsNotNone(measured(laser(samples(d), age=200_000_000), d)[0].surface_enu)
        earlier = laser(samples(d), age=70_000_000)
        bad = laser([(127, 128, 5.)])
        self.assertIs(measured(replace(view, scans=earlier.scans+bad.scans), d)[0], EMPTY)

    def test_offset_beams_bypass_and_true_crossing_are_distinguished(self):
        d = plane()
        points = samples(d, (112, 150), (112, 150), 12)
        # Endpoints appear inside the foreground. At the object's optical
        # depth, the offset ray actually passes just to its left.
        background = [(96, y, 4.) for y in range(110, 149, 7)]
        view = laser(points+background)
        old = near_backup.supplement(EMPTY, view, packet(d))
        self.assertTrue(old.reason.endswith("near_lidar_conflict"))
        out, evidence = measured(view, d)
        self.assertEqual(out.source, "lidar")
        self.assertEqual(evidence["crossed"], 0)
        self.assertEqual(evidence["unverified_far"], len(background))
        self.assertEqual(out, measured(laser(points), d)[0])
        actual = measured(laser(points+background, offset=(0., 0., 0.)), d)[1]
        self.assertEqual(actual["crossed"], len(background))
        conflict, record = measured(laser(points+[(119, 128, 4.)]), d)
        self.assertIs(conflict, EMPTY)
        self.assertGreaterEqual(record["crossed"], 1)
        self.assertEqual(record["near"], "laser_conflict")

    def test_local_disagreement_cannot_become_a_vote_and_systemic_conflict_vetoes(self):
        d = roof()
        pts = samples(d)
        local = [(97, 105, 3.4)]*100
        good, rec = measured(laser(pts+local), d)
        self.assertEqual(good.source, "lidar")
        self.assertEqual(len(rec["oppose"]), 1)
        self.assertTrue(all(i < len(pts) for i in rec["supporting_rows"]))
        for bad in ([(u, v, d[v, u]+.55) for u, v, _ in pts],
                    [(u, v, d[v, u]-.55) for u, v, _ in pts],
                    [(128, 129, .7)]+pts*10, [(127, 128, 5.5)]+pts*10):
            self.assertIs(measured(laser(bad), d)[0], EMPTY)

    def test_two_competing_surfaces_and_misregistered_image(self):
        dual = np.full(U.shape, np.nan)
        dual[93:163, 91:127] = (1.2*SCALE)[93:163, 91:127]
        dual[93:163, 129:165] = (2.2*SCALE)[93:163, 129:165]
        out, rec = measured(VIEW, dual)
        self.assertIs(out, EMPTY)
        self.assertEqual(rec["near"], "competing_layers")
        d = roof(2.75, .45)
        d[BODY] += .011*(U[BODY]-128)
        view = laser(samples(d))
        self.assertIsNotNone(measured(view, d)[0].surface_enu)
        for fake in (d[:, ::-1], np.rot90(d), np.roll(d, 34, axis=1)):
            self.assertIs(measured(view, fake)[0], EMPTY)


class AdditionalGeometry(unittest.TestCase):
    def test_checkerboard_and_striped_laser_layers_do_not_disappear_into_medians(self):
        first = plane(4.)
        second = first.copy()
        second[BODY] = (2.10*SCALE)[BODY]
        for period in (3, 4):
            d = np.where((U//2) % period == 0, second, first)
            pts = samples(d, (54, 203), (50, 203), 2)
            for offset in range(4):
                view = laser([(u+offset, v, w) for u, v, w in pts])
                out, proof = measured(view, None)
                self.assertIs(out, EMPTY)
                self.assertEqual(proof["laser"], "mixed_cell_depths")
                self.assertGreaterEqual(proof["competing_share"], .15)
                self.assertIs(measured(view, plane())[0], EMPTY)
        for step in (1, 2, 3, 4):
            d = np.where((U//step+V//step) % 2 == 0, second, first)
            view = laser(samples(d, (54, 203), (50, 203), step))
            self.assertIs(measured(view, None)[0], EMPTY)

    def test_stuck_range_around_real_relief_is_not_a_measured_boundary(self):
        for sigma in (0., .00025, .002):
            d = 2.45+np.random.default_rng(93).normal(0., sigma, U.shape)
            d[BODY] = (.70*roof(47., .4))[BODY]
            out, proof = measured(VIEW, d)
            self.assertIs(out, EMPTY)
            self.assertEqual(proof["near_cliffs"], [False]*4)

    def test_fixed_elevation_rings_with_camera_offset(self):
        # A plane at 65 cm subtends far fewer laser rings than a plane at
        # 2.2 m because the optical centre is one metre ahead of the scan.
        a, e = np.meshgrid(np.arange(460)*2.*np.pi/460, np.radians(np.linspace(-52., 7., 40)))
        beams = np.stack((np.sin(a)*np.cos(e), -np.sin(e), np.cos(a)*np.cos(e)), axis=-1)
        beams = beams[beams[:, :, 2] > .28]
        o = np.array([0., .08, -1.])
        for z, modality in ((.65, "laser_verified_near"), (2.2, "laser")):
            p = o+(z-o[2])*beams/beams[:, 2:]
            uv = p[:, :2]*128./z + 127.5
            front = np.all(abs(uv-128.) <= 35., axis=1)
            back = z*1.35+.65
            p[~front] = o+(back-o[2])*beams[~front]/beams[~front, 2:]
            scan = Cloud(STAMP-20_000_000, RGB.origin+p@RGB.optical_to_enu.T, RGB.origin+RGB.optical_to_enu@o)
            box = tuple((np.array([-1., -1., 1., 1.])*1.15*35.+128.)*1000./256.)
            d = np.where((abs(U-128) <= 35) & (abs(V-128) <= 35), z, back)*SCALE
            proof = {}
            out = relief.supplement(EMPTY, TargetView(RGB, box, (scan,)), replace(packet(d), box=box),
                                    evidence=proof)
            self.assertEqual(proof["modality"], modality)
            self.assertAlmostEqual(out.range_m(RGB), z, delta=.04)
            np.testing.assert_array_equal(scan.points_enu[proof["selected_row"]], out.surface_enu)

    def test_foreign_ray_endpoint_can_still_cross_camera_patch(self):
        d = plane()
        # The endpoint itself lies outside the box. Its path intersects the
        # real near surface in the middle of the visible foreground.
        offset = .96
        end_z = 4.
        x = offset*(1.-end_z/1.34)
        uv = 127.5 + 128.*x/end_z
        self.assertLess(uv, 80)
        view = laser(samples(d)+[(uv, 127.5, np.hypot(x, end_z))], offset=(offset, 0., 0.))
        out, proof = measured(view, d)
        self.assertIs(out, EMPTY)
        self.assertGreater(proof["crossed"], 0)
        self.assertEqual(proof["near"], "laser_conflict")

    def test_interior_hole_neither_earns_votes_nor_creates_a_crossing(self):
        d = roof()
        d[128, 128] = np.nan
        points = samples(d)
        out, proof = measured(laser(points+[(128, 128, 4.)], offset=(0., 0., 0.)), d)
        self.assertEqual(out.source, "lidar")
        self.assertEqual(proof["crossed"], 0)
        self.assertNotIn(len(points), proof["supporting_rows"])
        self.assertFalse(any((u, v) == (128, 128) for _, _, _, u, v in proof["agree"]))

    def test_tiny_and_clipped_windows_do_not_define_an_artificial_footprint(self):
        d = roof()
        box = tuple(v*1000./256. for v in (124, 124, 132, 132))
        out = relief.supplement(EMPTY, replace(VIEW, box=box), replace(packet(d), box=box))
        self.assertIs(out, EMPTY)
        # Shift a curved surface to the image edge, with no measured backdrop.
        d = roof(np.nan)
        d = np.roll(d, -108, axis=1)
        d[:, 135:] = np.nan
        pts = samples(d, (4, 53), (106, 151), 5)
        view = laser(pts)
        box = tuple(v*1000./256. for v in (0, 80, 65, 176))
        out = relief.supplement(EMPTY, replace(view, box=box), replace(packet(d), box=box))
        self.assertIs(out, EMPTY)

    def test_unbroken_sloping_laser_ground_is_not_a_foreground(self):
        for slope in (0., .001, .0022):
            ground = SCALE/(.65+slope*(V-128.)+.001*(U-128.))
            view = laser(samples(ground, (45, 210), (45, 210), 4))
            self.assertIs(measured(view, ground)[0], EMPTY)
            self.assertIs(measured(view, None)[0], EMPTY)


class Inference(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder = Path(tmp.name)/"sensor"/"fixture"
        self.folder.mkdir(parents=True)
        self.lateral = Path(tmp.name)/"other"/"sensor"
        self.lateral.mkdir(parents=True)
        meta = dict(query="synthetic", camera=0, time_ns=STAMP, depth_ns=STAMP-1_000_000,
                    first_ns=STAMP-150_000_000, last_ns=STAMP+1_000_000,
                    first_body_enu=[0., 0., 0.], last_body_enu=[0., 0., 0.],
                    first_flu_to_enu=np.eye(3).tolist(), last_flu_to_enu=np.eye(3).tolist(),
                    scans_ns=[], point_counts=[])
        write_json(self.folder/"sensor.json", meta)
        np.savez(self.folder/"lidar.npz")
        np.savez(self.folder/"depth.npz", perspective=roof())
        img = np.full((512, 512, 3), 92, np.uint8)
        (self.folder/"image.png").write_bytes(cv2.imencode(".png", img)[1].tobytes())

    def infer(self, box=BOX):
        write_json(self.folder/"detector.json", dict(query="synthetic", box=box, status="ok" if box else "not_found",
                                                     digest="mock", ledger_id=1, elapsed_s=0., cost_cny=0.))
        rows = infer.infer(self.folder, ["F4", "F7"], negative=True, lateral=self.lateral)
        self.assertEqual(len(rows), 2)
        baseline, extra = rows
        self.assertEqual(extra["base_estimate"], {k: baseline[k] for k in asdict(EMPTY)})
        self.assertEqual(set(extra["controls"]), {"none", "far_false", "nan", "near_false", "jitter",
                                                 "keep_near", "shift_local", "shift_all"})
        for name in ("none", "far_false", "nan", "near_false", "jitter"):
            self.assertEqual(extra["controls"][name]["estimate"], extra["bare_estimate"])
        self.assertFalse(extra["controls"]["keep_near"]["changed_vs_actual"])
        json.dumps(rows, allow_nan=False)
        return extra

    def test_negative_controls_for_filled_abstaining_and_no_box_records(self):
        row = self.infer()
        self.assertEqual(row["source"], "near_depth")
        controls = row["controls"]
        self.assertGreater(controls["shift_local"]["shifted_count"], 0)
        self.assertGreater(controls["shift_all"]["shifted_count"], controls["shift_local"]["shifted_count"])
        self.assertTrue(controls["none"]["changed_vs_actual"])
        row = self.infer(None)
        self.assertEqual(row["relief_proof"]["modality"], "no_box")
        np.savez(self.folder/"depth.npz", perspective=np.full((256, 256), np.nan))
        self.assertIsNone(self.infer()["surface_enu"])

    def test_no_depth_read_after_valid_f4(self):
        good = Estimate((11., 3., 4.), None, "rgb_sgbm", .7, 24, "dense_bilateral")
        with patch("navigation_core.outdoor.dense.estimate", return_value=good), \
                patch("tools.outdoor.infer.native_depth", side_effect=AssertionError("unnecessary native read")):
            row = self.infer()
        self.assertEqual(row["base_estimate"], asdict(good))
        self.assertEqual(row["relief_proof"]["modality"], "F4")
