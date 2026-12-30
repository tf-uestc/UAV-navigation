"""Q3 unit fixtures. No real cases, annotations, model calls, or cloud inputs."""
from dataclasses import replace
from hashlib import sha256
import json
from pathlib import Path
import tempfile
import unittest

import cv2
import numpy as np

from navigation_core.outdoor.association import select
from navigation_core.outdoor.contracts import CameraModel
from navigation_core.storage import write_json


K = np.array([[256., 0., 255.5], [0., 256., 255.5], [0., 0., 1.]])
CAM = CameraModel(100, 512, 512, K, np.zeros(3), np.eye(3), "front")
INSTRUCTIONS = dict(model="fixed-model", prompt_sha256="f"*64, query="same text")
OTHER = [640, 310, 830, 560]


def receipt(box=None, **extra):
    return dict(**INSTRUCTIONS, box=box, status="ok" if box else "not_found", **extra)


def proposals(q0=None, q1=None, q2=None):
    return dict(Q0=receipt(q0), Q1=receipt(q1), Q2=receipt(q2, support=["scale2.json"] if q2 else []))


def scene(x=114, y=301, w=44, h=56, shift=16., angle=0., texture="object"):
    """Warp the primary plane to each camera using its own extrinsics."""
    rng = np.random.default_rng(156)
    image = np.full((512, 512, 3), 50, np.uint8)
    if texture == "object":
        image[y:y+h, x:x+w] = rng.integers(65, 255, (h, w, 3), dtype=np.uint8)
    elif texture == "wall":
        image[:] = rng.integers(0, 255, image.shape, dtype=np.uint8)
    elif texture == "periodic":
        image[:] = np.tile(rng.integers(0, 255, (8, 8, 3), dtype=np.uint8), (64, 64, 1))
    target = [v * 1000. / 512 for v in (x, y, x+w, y+h)]
    sides = []
    for sign in (-1, 1):
        t = angle * sign
        rotation = np.array([[np.cos(t), 0., np.sin(t)], [0., 1., 0.],
                             [-np.sin(t), 0., np.cos(t)]])
        other = replace(CAM, stamp_ns=120+sign, origin=[.64*sign, 0., 0.],
                        optical_to_enu=rotation)
        translation = np.eye(3)
        translation[0, 2] = -sign * shift / K[0, 0]
        transform = K @ rotation.T @ translation @ np.linalg.inv(K)
        color = cv2.warpPerspective(image, transform, (512, 512))
        corners = np.array([[x, y], [x+w, y], [x+w, y+h], [x, y+h]], float) - .5
        uv = cv2.perspectiveTransform(corners[None, :, :], transform)[0] + .5
        box = np.r_[uv.min(axis=0), uv.max(axis=0)].clip(0, 512) * 1000 / 512
        sides.append((other, color, receipt(box.tolist(), side=sign)))
    return image, target, sides


class AssociationTests(unittest.TestCase):
    def test_bilateral_reprojection_off_axis_and_different_disparities(self):
        for kw in (dict(), dict(x=376, y=43, shift=4), dict(x=218, y=190, shift=120),
                   dict(x=303, y=381, shift=11.75, angle=.003)):
            with self.subTest(**kw):
                image, target, sides = scene(**kw)
                out = select(CAM, image, proposals(), sides[::-1])
                self.assertEqual(out["source"], "bilateral_reprojection", out)
                np.testing.assert_allclose(out["box"], target, atol=1.)
                self.assertGreaterEqual(out["evidence"]["visible"], 12)
                self.assertEqual(out["status"], "ok")

    def test_actual_detection_wins_and_duplicate_vote_does_not_count(self):
        image, target, sides = scene()
        for key, center in (("Q0", proposals(target, OTHER, OTHER)),
                            ("Q1", proposals(OTHER, target, OTHER)),
                            ("Q2", proposals(target, target, target))):
            out = select(CAM, image, center, sides)
            self.assertEqual(out["source"], key, out)
            self.assertEqual(out["box"], target)
        center = proposals(target, OTHER, [target[0]-1] + target[1:])
        out = select(CAM, image, center, sides)
        self.assertEqual(out["reason"], "ambiguous_central")
        self.assertEqual(out["box"], center["Q2"]["box"])

    def test_conflicting_central_votes_are_not_overridden_by_synthesis(self):
        image, target, sides = scene()
        center = proposals(OTHER, OTHER, OTHER)
        center["Q2"]["support"] = ["detector.json", "scale2.json"]
        out = select(CAM, image, center, sides)
        self.assertEqual(out["reason"], "central_conflict")
        self.assertEqual(out["box"], OTHER)
        self.assertEqual(select(CAM, image, proposals(None, OTHER, OTHER), sides)["source"],
                         "bilateral_reprojection")

    def test_missing_side_keeps_q2_including_abstention(self):
        image, target, sides = scene()
        for single in ([], sides[:1], [sides[0], sides[1][:2] + (receipt(side=1),)]):
            for box in (OTHER, None):
                out = select(CAM, image, proposals(target, None, box), single)
                self.assertEqual(out["reason"], "missing_side_detection")
                self.assertEqual(out["box"], box)

    def test_vertical_mismatch_and_inconsistent_detector_size(self):
        for changed, tag in (([0, 100, 0, 100], "incompatible_epipolar_geometry"),
                             ([0, 0, -60, 0], "incompatible_side_sizes")):
            image, _, sides = scene()
            rec = sides[0][2]
            rec["box"] = (np.array(rec["box"]) + changed).tolist()
            out = select(CAM, image, proposals(), sides)
            self.assertEqual(out["reason"], tag)
            self.assertIsNone(out["box"])

    def test_occlusion_partial_and_full(self):
        for fraction in (.55, 1.):
            image, _, sides = scene()
            width, height = int(22*fraction), int(28*fraction)
            image[329-height:329+height, 136-width:136+width] = 0
            out = select(CAM, image, proposals(), sides)
            self.assertIsNone(out["box"], out)
            self.assertIn(out["reason"], ("central_occlusion", "insufficient_interior_visibility"))

    def test_ambiguous_untextured_and_background_only_pairs_abstain(self):
        for kw in (dict(shift=0.), dict(shift=-15.), dict(texture="flat"),
                   dict(texture="periodic"), dict(texture="wall"), dict(x=12),
                   dict(texture="wall", w=8, h=8), dict(texture="wall", w=20, h=20)):
            with self.subTest(**kw):
                image, _, sides = scene(**kw)
                out = select(CAM, image, proposals(), sides)
                self.assertIsNone(out["box"], out)
                self.assertEqual(out["status"], "no_consensus")
                self.assertIsNone(out["selected"])

    def test_evidence_must_agree_with_actual_disparity(self):
        image, _, sides = scene(w=86)
        sides[0][2]["box"] = (np.array(sides[0][2]["box"]) + [56, 0, 56, 0]).tolist()
        out = select(CAM, image, proposals(), sides)
        self.assertIsNone(out["box"])
        self.assertEqual(out["reason"], "box_track_disagreement")

    def test_detects_query_calibration_box_and_shape_errors(self):
        for mutation in (dict(query="other"), dict(model="different"), dict(side=1),
                         dict(box=[0, 0, float("nan"), 50]), dict(status="not_found")):
            image, _, sides = scene()
            sides[0][2].update(mutation)
            with self.assertRaises(ValueError):
                select(CAM, image, proposals(), sides)
        image, _, sides = scene()
        sides[0] = (CAM,) + sides[0][1:]
        with self.assertRaises(ValueError):
            select(CAM, image, proposals(), sides)
        with self.assertRaises(ValueError):
            select(CAM, image[:, ::2], proposals(), [])


def _packet(path, value):
    write_json(path, value)
    return sha256(path.read_bytes()).hexdigest()


def _photo(folder, image):
    success, data = cv2.imencode(".png", image)
    assert success
    (folder / "image.png").write_bytes(data.tobytes())
    return sha256(data.tobytes()).hexdigest()


def _pose(sign):
    t = 100 if not sign else 200 + sign*10
    body = [0., -.64*sign, 0.]
    rotation = np.eye(3).tolist()
    return dict(camera=0, time_ns=t, first_ns=t-1, last_ns=t+1, first_body_enu=body,
                last_body_enu=body, first_flu_to_enu=rotation, last_flu_to_enu=rotation)


def _raw(i, box, digest=None):
    from tools.outdoor.grounding import MODEL, PROMPT
    rec = receipt(box)
    rec.update(model=MODEL, prompt_sha256=sha256(PROMPT.encode()).hexdigest(),
               ledger_id=i, cost_cny=.02, elapsed_s=.5, reply=json.dumps({"box": box}),
               digest=digest or sha256(str(i).encode()).hexdigest())
    return rec


class OfflineReceiptTests(unittest.TestCase):
    def setUp(self):
        from tools.outdoor.consensus import ORDER, aggregate
        from tools.outdoor.grounding import API, envelope, payload_for
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        base = Path(tmp.name)
        folder = self.folder = base / "primary" / "sensor" / "arbitrary"
        lateral = self.lateral = base / "stereo" / "sensor"
        folder.mkdir(parents=True)
        image, target, sides = scene()
        original = _photo(folder, image)
        meta = _packet(folder / "sensor.json", dict(_pose(0), query=INSTRUCTIONS["query"]))
        for i, name in enumerate(ORDER):
            # One repeated cached tile. Only five central charges.
            _packet(folder / name, _raw(min(i+1, 5), None))
        _packet(folder / "consensus.json", aggregate(folder))
        for other, bgr, rec in sides:
            sign = rec["side"]
            side = lateral / (folder.name + ("-l" if sign == -1 else "-r"))
            side.mkdir(parents=True)
            png = _photo(side, bgr)
            _packet(side / "side.json", dict(_pose(sign), side=sign, sensor_id=folder.name,
                                             central_sha=meta, png_sha=png, exposure_sha=original))
            scaled = cv2.resize(bgr, (1024, 1024), interpolation=cv2.INTER_CUBIC)
            digest = envelope(API, payload_for(scaled, INSTRUCTIONS["query"]))
            raw = _raw(10+sign, rec["box"], digest)
            self.side_file = side / "detector-scale2.json"
            _packet(self.side_file, dict(raw, side=sign, image_sha256=png,
                                        exposure_sha=original, input_size=[1024, 1024]))

    def test_aggregate_and_immutable_replay(self):
        from tools.outdoor.associate import aggregate, run
        out = aggregate(self.folder, self.lateral)
        self.assertEqual(out["source"], "bilateral_reprojection")
        self.assertEqual(out["ledger_id"], [1, 2, 3, 4, 5, 9, 11])
        self.assertEqual((out["cost_cny"], out["elapsed_s"], out["calls"]), (.14, 3.5, 7))
        self.assertEqual(len(out["components"][0]["components"]), 6)
        path = self.folder / "association.json"
        self.assertFalse(path.exists())
        for _ in range(2):
            run(self.folder.parent, self.lateral)
            self.assertEqual(out, json.loads(path.read_bytes()))
        _packet(path, dict(out, status="changed"))
        with self.assertRaisesRegex(ValueError, "frozen association"):
            run(self.folder.parent, self.lateral)

    def test_tampered_component_reply_or_conflict(self):
        from tools.outdoor.associate import aggregate
        path = self.side_file
        rec = json.loads(path.read_bytes())
        for changes in (dict(reply='{"box":null}'), dict(ledger_id=2), dict(model="changed"),
                        dict(image_sha256="e"*64), dict(exposure_sha="e"*64), dict(side=-1),
                        dict(input_size=[512, 512]), dict(digest="d"*64), dict(query="other")):
            with self.subTest(**changes):
                _packet(path, dict(rec, **changes))
                with self.assertRaises(ValueError):
                    aggregate(self.folder, self.lateral)

    def test_replays_central_vote_instead_of_trusting_digest_only(self):
        from tools.outdoor.associate import aggregate
        path = self.folder / "consensus.json"
        old = json.loads(path.read_bytes())
        _packet(path, dict(old, box=OTHER, status="ok"))
        with self.assertRaisesRegex(ValueError, "central consensus"):
            aggregate(self.folder, self.lateral)
        _packet(path, old)
        _packet(self.folder / "tile0.json", _raw(3, OTHER))
        with self.assertRaisesRegex(ValueError, "central consensus"):
            aggregate(self.folder, self.lateral)

    def test_mismatched_rig_and_exposure(self):
        from tools.outdoor.associate import aggregate
        path = self.side_file.parent / "side.json"
        old = json.loads(path.read_bytes())
        for edit in (dict(first_ns=90), dict(sensor_id="wrong"),
                     dict(last_body_enu=[1., 2., 3.]), dict(central_sha="0"*64)):
            _packet(path, dict(old, **edit))
            with self.assertRaises(ValueError):
                aggregate(self.folder, self.lateral)
        _packet(path, old)
        _photo(self.folder, np.zeros((512, 512, 3), np.uint8))
        with self.assertRaises(ValueError):
            aggregate(self.folder, self.lateral)


if __name__ == "__main__":
    unittest.main()
