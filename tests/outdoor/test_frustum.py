"""F10. Only synthetic measured directions and temporary unlabelled packets."""
from dataclasses import asdict, replace
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from navigation_core.outdoor import frustum
from navigation_core.outdoor.contracts import Cloud, Estimate, TargetView
from tests.outdoor.test_relief import BODY, SCALE, U, laser, plane, roof, samples
from tests.outdoor.test_visibility import CAM, EMPTY, TEX, capture
from tools.outdoor import frustum_profile, infer


def _rig(hits, box=(214, 214, 294, 294), age=40_000_000, origin=(0., .08, -1.)):
    table = np.asarray(hits, float).reshape(-1, 3)
    xyz = np.column_stack([(table[:, :2]-255.5)*table[:, 2:]/256., table[:, 2]])
    scan = Cloud(CAM.stamp_ns-age, xyz, origin)
    return TargetView(CAM, tuple(np.array(box)*1000./512.), (scan,))


def _grid(front=2.5, back=11., step=6):
    return [(u+.22, v+.35, front if 225 < u < 280 and 225 < v < 280 else back)
            for u in range(170, 334, step) for v in range(170, 334, step)]


def _sparse():
    outer = [(u+.2, v+.3, 14.) for u in range(217, 287, 7) for v in range(217, 287, 7)
             if abs(u-255) > 9 or abs(v-255) > 9]
    actual = [(250.25, 250.25, 2.56), (259.25, 251.25, 2.56), (254.25, 260.25, 2.56)]
    return _rig(outer+actual, (241, 240, 269, 268))


def _probe(view, image=None, sides=()):
    detail = {}
    result = frustum.supplement(EMPTY, view, image, sides, evidence=detail)
    json.dumps(detail, allow_nan=False)
    if result.surface_enu is not None:
        scan = view.scans[-1]
        assert result.source == "lidar" and result.support >= 3
        assert detail["scan_ns"] == scan.stamp_ns
        assert result.surface_enu == tuple(scan.points_enu[detail["selected_row"]])
        uv, z = view.camera.project(result.surface_enu)
        a, b = np.asarray(view.box).reshape(2, 2)*.512
        assert z > 0. and np.all((uv >= a) & (uv < b))
        np.testing.assert_allclose(uv, detail["pixel"])
        beam = np.asarray(result.surface_enu)-scan.origin
        np.testing.assert_allclose(beam/np.linalg.norm(beam), detail["direction_enu"])
    return result, detail


class Sheets(unittest.TestCase):
    def test_preserve_valid_f4_f9_and_empty_perception(self):
        for source in ("lidar", "rgb_parallax", "rgb_sgbm", "near_depth", "other"):
            old = Estimate((1., 2., 3.), (1., 4., 6.), source, .1, 1, "prior")
            self.assertIs(frustum.supplement(old, None, object(), object()), old)
        for view in (replace(_rig([]), scans=()), _rig([]), _rig(_grid(), age=200_000_001),
                     _rig([(250, 254, 2.)]*70), _rig([(254, 255, 2.), (256, 255, 2.)]*60),
                     _rig([(u, 256., 3.) for u in range(210, 280)])):
            self.assertIs(_probe(view)[0], EMPTY)
        self.assertIsNotNone(_probe(_rig(_grid(), age=200_000_000))[0].surface_enu)

    def test_measured_boundaries_cover_real_slant_and_ignore_every_depth_field(self):
        for front in (1.3, 6., 19., 30.):
            points = _grid(front, 48.)
            view = _rig(points)
            base, evidence = _probe(view)
            self.assertAlmostEqual(base.range_m(CAM), front, delta=.06)
            for d in (.20, 1.4, 3., 47., np.nan, np.inf):
                field = np.full((512, 512), d, np.float32)
                self.assertEqual(_probe(replace(view, depth_m=field)), (base, evidence))
            self.assertEqual(_probe(_rig(points[::-1]*2))[0], base)

    def test_oblique_continuous_background_and_interior_planar_object(self):
        for slope in (0., .003, -.003):
            wall = [(u+.23, v+.41, 3.7/(1.+slope*(u-250))) for u in range(150, 350, 5)
                    for v in range(170, 345, 6)]
            self.assertIs(_probe(_rig(wall), TEX)[0], EMPTY)
        # No background cannot be counted as a measured cliff.
        isolated = [t for t in _grid() if t[2] < 3.]
        self.assertIs(_probe(_rig(isolated), TEX)[0], EMPTY)

    def test_sparse_triangle_needs_independent_observations(self):
        view = _sparse()
        image, sides = capture(((255, 255, 18, 64., 0.),))[1:]
        valid, evidence = _probe(view, image, sides)
        self.assertEqual(valid.support, 3)
        self.assertTrue(evidence["components"][0]["bilateral"])
        self.assertIs(_probe(view)[0], EMPTY)
        self.assertIs(_probe(view, TEX)[0], EMPTY)
        blank = np.full_like(TEX, 130)
        self.assertIs(_probe(view, blank, sides)[0], EMPTY)
        self.assertIs(_probe(view, image, sides[:1])[0], EMPTY)
        wrong = [(cam, sides[1-i][1]) for i, (cam, _) in enumerate(sides)]
        self.assertIs(_probe(view, image, wrong)[0], EMPTY)
        distinct = blank.copy()
        distinct[248:263, 248:263] = [10, 20, 240]
        self.assertEqual(_probe(view, distinct)[0].support, 3)

    def test_sparse_false_color_edges_and_consistent_grayscale_texture(self):
        view = _sparse()
        rng = np.random.default_rng(235)
        for _ in range(96):
            noise = rng.integers(0, 256, (512, 512, 3), dtype=np.uint8)
            self.assertIs(_probe(view, noise)[0], EMPTY)
        for size in (5, 13, 45, 120, 256):
            for _ in range(4):
                small = rng.integers(0, 256, (size, size, 3), dtype=np.uint8)
                smooth = cv2.resize(small, (512, 512), interpolation=cv2.INTER_CUBIC)
                self.assertIs(_probe(view, smooth)[0], EMPTY)
        y, x = np.indices((512, 512))
        for direction in (x-255, y-255, x+y-510, x-y):
            for step in (3, 8, 16, 32):
                for profile in (128+step*direction, 255*((direction+7)//step % 2)):
                    gray = np.clip(profile, 0, 255).astype(np.uint8)
                    self.assertIs(_probe(view, cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR))[0], EMPTY)
        image = np.full_like(TEX, 92)
        image[248:275, 248:263] = [10, 20, 240]  # Only the upper transitions are observed.
        self.assertIs(_probe(view, image)[0], EMPTY)
        for size in (1, 2):
            image.fill(92)
            for u, v in ((250, 250), (259, 251), (254, 260)):
                image[v:v+size, u:u+size] = 255
            self.assertIs(_probe(view, image)[0], EMPTY)
        # With no distinct color regions, bilateral measured parallax can
        # independently corroborate each of the three current endpoints.
        image, sides = capture(((255, 255, 18, 64., 0.),))[1:]
        def neutral(frame):
            return cv2.cvtColor(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), cv2.COLOR_GRAY2BGR)
        value, evidence = _probe(view, neutral(image), [(cam, neutral(img)) for cam, img in sides])
        self.assertEqual(value.support, 3)
        self.assertTrue(evidence["components"][0]["bilateral"])
        self.assertEqual(evidence["components"][0]["color_hits"], 0)

    def test_rigid_pose_mirrors_and_clipped_box_use_off_image_returns(self):
        points = [(u+.2, v+.3, 3.6 if u < 68 and 184 < v < 276 else 14.)
                  for u in range(-95, 175, 6) for v in range(91, 354, 6)]
        box = (0, 164, 80, 296)
        first = _rig(points, box)
        value, detail = _probe(first)
        self.assertEqual(detail["decision"], "accepted")
        v = _rig([(511.-u, v, z) for u, v, z in points], (432, 164, 512, 296))
        self.assertAlmostEqual(value.range_m(CAM), _probe(v)[0].range_m(CAM), delta=.09)
        before = first.scans[0]
        r = np.array([[0., 0., 1.], [1., 0., 0.], [0., 1., 0.]])
        t = np.array([15., 4., -8.])
        cam = replace(CAM, origin=t, optical_to_enu=r)
        moved = replace(before, points_enu=before.points_enu@r.T+t, origin=before.origin@r.T+t)
        other = _probe(replace(first, camera=cam, scans=(moved,)))[0]
        self.assertAlmostEqual(other.range_m(cam), value.range_m(CAM), delta=.01)

    def test_crossing_beam_duplicate_and_same_projection(self):
        view = _rig(_grid())
        current = view.scans[-1]
        # Duplicate a farther endpoint on each physical laser ray. The eye
        # has a different origin and the second projections can leave the box.
        copies = current.origin+2.*(current.points_enu-current.origin)
        merged = np.vstack([copies[::-1], current.points_enu, copies, current.points_enu])
        repeat = replace(view, scans=(replace(current, points_enu=merged),))
        self.assertEqual(_probe(repeat)[0], _probe(view)[0])
        same = [(u, v, z+4.) for u, v, z in _grid()]
        self.assertEqual(_probe(_rig(_grid()+same))[0], _probe(view)[0])
        # A very near current hit forbids measuring a farther surface through it.
        self.assertIs(_probe(_rig(_grid()+[(255., 255., .55)]))[0], EMPTY)

    def test_detector_localization_and_history_cannot_win_a_tie(self):
        # Moving a detector across the image cannot move the source beams.
        off = _rig(_grid(), (300., 189., 357., 265.))
        self.assertIs(_probe(off, TEX)[0], EMPTY)
        current = _rig(_grid())
        old = _rig([(x+2., y+2., z) for x, y, z in _grid()], age=220_000_000)
        history = replace(current, scans=old.scans+current.scans)
        base, after = _probe(current)[0], _probe(history)[0]
        self.assertEqual(after.surface_enu, base.surface_enu)
        self.assertGreater(after.confidence, base.confidence)
        # A repeated beam in an older sweep is the same direction.
        same = replace(current.scans[0], stamp_ns=old.scans[0].stamp_ns)
        self.assertEqual(_probe(replace(current, scans=(same, *current.scans)))[0], base)

    def test_old_frames_never_create_or_connect_current_surfaces(self):
        view = _rig(_grid())
        earlier = _rig([(u+1.7, v+1.5, z) for u, v, z in _grid()], age=160_000_000).scans[0]
        merged = replace(view, scans=(earlier, view.scans[0]))
        value, evidence = _probe(merged)
        self.assertEqual(value.surface_enu, _probe(view)[0].surface_enu)
        self.assertGreater(max(c.get("prior_count", 0) for c in evidence["components"]), 0)
        moved = replace(earlier, origin=earlier.origin+.1)
        self.assertEqual(_probe(replace(view, scans=(moved, view.scans[0])))[0], _probe(view)[0])
        stale = replace(earlier, stamp_ns=CAM.stamp_ns-1_000_000_001)
        self.assertEqual(_probe(replace(view, scans=(stale, view.scans[0]))), _probe(view))
        for latest in ([], _grid(11., 11.), [(250, 253, 2.5)]*10, _grid()+[(255., 255., .55)]):
            self.assertIs(_probe(replace(merged, scans=(earlier, _rig(latest).scans[0])))[0], EMPTY)

    def test_two_rivals_bridge_and_parallel_interleaved_surfaces(self):
        hits = [(u+.2, v+.3, (4. if u < 256 else 8.) if
                 180 < u < 330 and 195 < v < 297 and not 249 < u < 262 else 35.)
                for u in range(101, 410, 6) for v in range(91, 354, 6)]
        self.assertIs(_probe(_rig(hits, (165, 185, 346, 310)))[0], EMPTY)
        # A vertex-only bridge must never merge the sheets or give a duplicate vote.
        triangles = np.array([[0, 1, 2], [1, 2, 3], [3, 4, 5], [4, 5, 6]])
        a, b = list(frustum._components(triangles))
        np.testing.assert_array_equal(a, [0, 1, 2])
        np.testing.assert_array_equal(b, [4, 5, 6])
        d = plane(4.)
        d[BODY] = 2.10*SCALE[BODY]
        for frac in (2, 3, 4):
            mixed = np.where(((U//2) % frac) == 0, d, plane(4.))
            points = samples(mixed, (54, 203), (50, 203), 2)
            scans = tuple(laser([(x+j, y, z) for x, y, z in points], age=(340-140*j)*1_000_000).scans[0]
                          for j in range(3))
            self.assertIs(_probe(replace(laser(points), scans=scans))[0], EMPTY)

    def test_interleaved_isolated_returns_outside_the_winning_fragment(self):
        for step, period in ((5, 3), (7, 4)):
            p = _grid(2.5, 10., step)
            for phase in range(period):
                for mode in ("x", "y", "diagonal", "blocks"):
                    hits = []
                    for u, v, z in p:
                        a, b = int((u-170)/step), int((v-170)/step)
                        t = {"x": a, "y": b, "diagonal": a+b, "blocks": a//2+b//2}[mode]
                        hits.append((u, v, 4.1 if z == 2.5 and (t+phase) % period == 0 else z))
                    value, evidence = _probe(_rig(hits), TEX)
                    self.assertIs(value, EMPTY, (step, phase, mode))
                    self.assertEqual(evidence["decision"], "perforated_core")


class Replay(unittest.TestCase):
    def _infer(self, view, field, *, missing=False):
        cam = view.camera
        image = np.full_like(TEX, 80)
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            det = dict(box=None if missing else list(view.box), digest="synthetic", ledger_id=[1],
                       query="synthetic", status="no_consensus" if missing else "ok", elapsed_s=0., cost_cny=0.)
            meta = dict(query="synthetic", camera=0, first_ns=cam.stamp_ns-600_000_000,
                        last_ns=cam.stamp_ns, depth_ns=cam.stamp_ns)
            (root/"consensus.json").write_text(json.dumps(det))
            (root/"sensor.json").write_text(json.dumps(meta))
            with patch.object(infer, "read_observation", return_value=(cam, view.scans)), \
                    patch("cv2.imread", return_value=image), \
                    patch("tools.outdoor.sensors.stereo_observations", return_value=([], [])), \
                    patch.object(infer, "native_depth", return_value=field):
                rows = infer.infer(root, ["F4", "F9", "F10"], negative=True, receipt="consensus.json", lateral=root)
        json.dumps(rows, allow_nan=False)
        f4, f9, row = rows
        for key in Estimate.__annotations__:
            self.assertEqual(row["base_estimate"][key], f4[key])
            self.assertEqual(row["f9_estimate"][key], f9[key])
        self.assertEqual(f9["controls"], row["f9_controls"])
        self.assertEqual(f9["relief_proof"], row["relief_proof"])
        self.assertEqual(len(row["controls"]), 11)
        self.assertEqual(row["frustum_controls"]["no_scan"]["estimate"], row["f9_estimate"])
        self.assertGreaterEqual(row["frustum_ms"], 0.)
        self.assertFalse(row["controls"]["keep_near"]["changed_vs_actual"])
        self.assertFalse(row["controls"]["far_false"]["changed_vs_bare"])
        return row

    def test_protected_estimate_unboxed_input_and_measured_backup(self):
        with patch("navigation_core.outdoor.dense.estimate", return_value=EMPTY):
            row = self._infer(_rig(_grid()), np.full((256, 256), 47., np.float32))
            self.assertEqual(row["source"], "lidar")
            self.assertEqual(row["reason"], "frustum_laser")
            self.assertIsNone(row["f9_estimate"]["surface_enu"])
            self.assertTrue(all(not check["changed_vs_actual"] for check in row["controls"].values()))
            for value in (.18, 3.01, np.nan, 47.):
                changed = self._infer(_rig(_grid()), np.full((256, 256), value, np.float32))
                self.assertEqual(changed["frustum_proof"], row["frustum_proof"])
            missing = self._infer(_rig(_grid()), None, missing=True)
            self.assertIsNone(missing["range_m"])
            self.assertEqual(missing["frustum_proof"]["decision"], "no_box")
            d = roof()
            current = laser(samples(d))
            paired = self._infer(current, d)
            self.assertEqual(paired["reason"], "near_paired_laser")
            self.assertEqual(paired["frustum_proof"]["decision"], "preserved")
        # Original F4 is executed without a mock on a sufficiently strong
        # current laser foreground, with the missing side packets unchanged.
        actual = self._infer(_rig(_grid()), None)
        self.assertIsNotNone(actual["base_estimate"]["surface_enu"])
        self.assertEqual(actual["frustum_proof"]["decision"], "preserved")

    def test_anonymous_profile_contract(self):
        with tempfile.TemporaryDirectory() as tmp:
            key = "never_export_me"
            root = Path(tmp)
            sensor = root/"sensor"
            folder = sensor/key
            pred = root/"pred"
            folder.mkdir(parents=True)
            pred.mkdir()
            view = _rig(_grid())
            meta = dict(query=key, camera=0, first_ns=CAM.stamp_ns-600_000_000, last_ns=CAM.stamp_ns)
            (folder/"sensor.json").write_text(json.dumps(meta))
            (folder/"consensus.json").write_text(json.dumps(dict(box=view.box)))
            r = dict(asdict(EMPTY), mode="F4", stamp_ns=CAM.stamp_ns, box=view.box)
            (pred/(key+".json")).write_text(json.dumps(dict(estimates=[r, dict(r, mode="F9")])))
            (folder/"image.png").write_bytes(b"unread")
            with patch.object(frustum_profile, "read_observation", return_value=(CAM, view.scans)), \
                    patch("tools.outdoor.sensors.stereo_observations", return_value=([], [])), \
                    patch("cv2.imdecode", return_value=TEX):
                for flags in ({}, dict(f9=pred, lateral=sensor)):
                    doc = frustum_profile.profile(sensor, pred, expected=1, **flags)
                    self.assertNotIn(key, json.dumps(doc, allow_nan=False))
                    self.assertEqual(doc["all"]["cases"], 1)
                    self.assertTrue(all(type(n) is int for n in doc["all"].values()))
                self.assertEqual(doc["all"]["decision_accepted"], 1)
                with self.assertRaises(ValueError):
                    frustum_profile.profile(sensor, pred, expected=2)
