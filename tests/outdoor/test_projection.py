"""Temporary sensor fixtures only. No report ever uses these constructed observations."""
import base64
import hashlib
import json
from pathlib import Path
import tempfile
import unittest
from xml.etree import ElementTree as ET

import cv2
import numpy as np

from tools.outdoor.judge import score
from tools.outdoor.projection import main, run


NS = 1_810_000_001_000_000_123
KEY = "abcdef0123456789"
SVG = "{http://www.w3.org/2000/svg}"
HREF = "{http://www.w3.org/1999/xlink}href"


def write(path, record):
    path.write_bytes(json.dumps(record).encode("utf-8"))


def read(path):
    return json.loads(path.read_bytes())


def png(path, image):
    success, data = cv2.imencode(".png", image)
    assert success
    path.write_bytes(data.tobytes())


def local(u, v, slant):
    # Independent front-camera FLU fixture. Eye is [1,0,0], laser [0,0,-.08].
    beam = np.array([1., (255.5 - u) / 256., (255.5 - v) / 256.])
    return np.array([1., 0., .08]) + beam * (slant / np.linalg.norm(beam))


class ProjectionTests(unittest.TestCase):
    def setUp(self):
        workspace = tempfile.TemporaryDirectory()
        self.addCleanup(workspace.cleanup)
        self.root = Path(workspace.name) / "临时 test"
        self.packet = self.root / "sensor" / KEY
        self.evaluation = self.root / "evaluation" / KEY
        self.out = self.root / "visual"
        self.primary = self.root / "first" / "rows.json"
        self.secondary = self.root / "second" / "rows.json"
        for folder in (self.packet, self.evaluation, self.primary.parent, self.secondary.parent):
            folder.mkdir(parents=True)
        self.meta = dict(camera=0, time_ns=NS, first_ns=NS-2_000_000_000, last_ns=NS+1,
                         query='gate <blue> & "red"', first_body_enu=[0., 0., 0.],
                         last_body_enu=[0., 0., 0.], first_flu_to_enu=np.eye(3).tolist(),
                         last_flu_to_enu=np.eye(3).tolist(), scans_ns=[NS-250_000_000, NS-50_000_000],
                         point_counts=[3, 6])
        self.det = dict(status="ok", box=[375, 375, 625, 625], digest="test",
                        query=self.meta["query"], ledger_id=123)
        self.mask = np.zeros((512, 512), dtype=np.uint8)
        self.mask[200:312, 200:312] = 255
        self.gt = dict(reference_verified=True, measurable_surface=True, surface_m=10.,
                       ref_slant_m=10., ref_uv=[255.5, 255.5], tight_px=[200, 200, 312, 312],
                       mask_repeat_pixels=112**2, camera_enu=[1., 0., 0.],
                       axes_enu=[[0., 0., 1.], [-1., 0., 0.], [0., -1., 0.]], anchor=[0., 11., 0.])
        old = [local(254., 250., 10.), local(25., 100., 14.), local(255.5, 255.5, 10.)]
        latest = [local(255.5, 255.5, 10.), local(240.5, 244.5, 8.), local(271.5, 266.5, 14.),
                  local(22., 44., 10.), [-2., 0., .08], local(600., 270., 12.)]
        np.savez_compressed(self.packet / "lidar.npz", s0=np.float32(old), s1=np.float32(latest))
        png(self.packet / "image.png", np.full((512, 512, 3), [40, 90, 180], dtype=np.uint8))
        self.save()

    def row(self, mode, distance):
        plan = dict(id=KEY, group="D", object=0, condition=1, intended_range=10.,
                    channel=0, planned_negative=False)
        estimate = dict(mode=mode, camera=0, box=self.det["box"], detector=self.det["status"],
                        digest=self.det["digest"], ledger_id=self.det["ledger_id"],
                        source="lidar", support=3 if distance else 0, confidence=.72 if distance else 0.,
                        surface_enu=[1. + distance, 0., 0.] if distance else None, range_m=distance,
                        center_enu=None, reason="" if distance else "missing_support")
        return score(plan, self.gt, self.mask, estimate)

    def save(self):
        write(self.packet / "sensor.json", self.meta)
        write(self.packet / "detector.json", self.det)
        write(self.evaluation / "reference.json", self.gt)
        png(self.evaluation / "mask.png", self.mask)
        write(self.primary, [self.row("R3", 10.), self.row("R1", 14.), self.row("R2", None)])
        write(self.secondary, [self.row("F1", 10.)])

    def export(self, **kwargs):
        files = run(self.root, self.out, [self.primary], [KEY], **kwargs)
        self.assertEqual(files, [self.out / f"{KEY}.svg"])
        return read(self.out / f"{KEY}.json")

    def test_raw_coordinates_counts_and_judge_errors(self):
        report = self.export(points=True)
        self.assertEqual(report["camera"]["time_ns"], str(NS))
        self.assertEqual(report["scans"][0]["time_ns"], str(NS - 250_000_000))
        self.assertEqual(report["camera"]["origin_enu"], [1., 0., 0.])
        self.assertTrue(report["latest_fresh"])
        latest = report["latest"]
        self.assertEqual((latest["in_frame"], latest["in_box"]), (4, 3))
        self.assertEqual((latest["closer"], latest["within_05"], latest["farther"]), (1, 1, 1))
        window = report["window"]
        self.assertEqual((window["in_frame"], window["in_box"], window["within_05"]), (7, 5, 3))
        self.assertEqual(window["mask_overlap_only"], 5)
        rows = report["scores"]
        self.assertEqual(rows[0]["raw_scan_row"], [1, 0])
        self.assertEqual(rows[0]["signed_m"], 0.)
        self.assertEqual(rows[0]["uv"], [255.5, 255.5])
        self.assertTrue(rows[0]["hit05"])
        self.assertEqual(rows[1]["signed_m"], 4.)
        self.assertEqual(rows[1]["ae_m"], 4.)
        self.assertEqual(rows[2]["failure"], "no_range")
        self.assertIsNone(rows[2]["ae_m"])
        self.assertTrue(report["detail"]["marker_visible"])
        layer = read(self.out / report["points_file"])
        self.assertEqual(layer["data"][3], [1, 0, 255.5, 255.5, 10., 2])
        self.assertEqual([p[-1] for p in layer["data"][3:]], [2, 1, 3, 0])

    def test_original_pngs_svg_layout_xml_escaping_and_english(self):
        report = self.export(lang="en")
        svg = (self.out / f"{KEY}.svg").read_bytes()
        self.assertEqual(hashlib.sha256(svg).hexdigest(), report["svg_sha256"])
        doc = ET.fromstring(svg)
        self.assertEqual(len(doc.findall(f"./{SVG}svg")), 6)
        self.assertIn('gate <blue> & "red"', "".join(doc.itertext()))
        self.assertIn("Outside tolerance", "".join(doc.itertext()))
        self.assertIn("No range", "".join(doc.itertext()))
        originals = {"raw": self.packet / "image.png", "mask": self.evaluation / "mask.png"}
        for image in doc.iter(SVG + "image"):
            data = base64.b64decode(image.attrib[HREF].split(",")[1])
            self.assertEqual(data, originals[image.attrib["id"]].read_bytes())
        ids = {e.attrib["id"] for e in doc.iter() if "id" in e.attrib}
        for element in doc.iter(SVG + "use"):
            self.assertIn(element.attrib[HREF][1:], ids)
        self.assertNotIn("<script", svg.decode("utf-8"))
        self.assertFalse((self.out / f"{KEY}.points.json").exists())

    def test_multiple_files_focus_selection_and_mode_filter(self):
        main([str(self.root), str(self.out), str(self.primary), str(self.secondary),
              "--id", KEY, "--mode", "R1", "--mode", "F1", "--focus", "2:F1"])
        report = read(self.out / f"{KEY}.json")
        self.assertEqual([r["mode"] for r in report["scores"]], ["R1", "F1"])
        self.assertEqual(report["focus_index"], 1)
        self.assertEqual(len(report["score_files"]), 2)
        self.assertIn("实际判分结果", (self.out / f"{KEY}.svg").read_text(encoding="utf-8"))
        run(self.root, self.out, [self.primary, self.secondary], [KEY], modes=["F1"])
        self.assertEqual(read(self.out / f"{KEY}.json")["scores"][0]["file"], 2)

    def test_box_without_any_interior_hits(self):
        self.meta.update(scans_ns=[NS-60_000_000], point_counts=[2])
        np.savez_compressed(self.packet / "lidar.npz",
                            s0=np.float32([local(10., 20., 9.), local(400., 255., 15.)]))
        self.save()
        write(self.primary, [self.row("R2", None)])
        report = self.export()
        self.assertEqual(report["window"]["in_frame"], 2)
        self.assertEqual(report["window"]["in_box"], 0)
        self.assertIn("框内无激光回波支撑", (self.out / f"{KEY}.svg").read_text(encoding="utf-8"))

    def test_mask_is_diagnostic_only_and_does_not_change_point_layer(self):
        first = self.export(points=True)
        self.mask.fill(0)
        self.mask[200:312, 200:225] = 255
        self.gt.update(tight_px=[200, 200, 225, 312], mask_repeat_pixels=112*25)
        self.save()
        other = self.export(points=True)
        self.assertEqual(first["points_sha256"], other["points_sha256"])
        self.assertEqual(other["window"]["mask_overlap_only"], 0)
        self.assertEqual(other["scores"][0]["failure"], "wrong_box")
        self.assertEqual(other["scores"][0]["range_m"], 10.)
        self.assertIsNone(other["scores"][0]["signed_m"])

    def test_no_box_and_no_reference_no_fabricated_measurement(self):
        self.det.update(box=None, status="not_found")
        self.save()
        write(self.primary, [self.row("R3", None)])
        missing = self.export()
        self.assertEqual(missing["window"]["in_box"], 0)
        self.assertEqual(missing["scores"][0]["failure"], "no_box")
        self.assertFalse(missing["detail"]["marker_visible"])
        self.det.update(box=[375, 375, 625, 625], status="ok")
        self.gt.update(reference_verified=False)
        self.save()
        report = self.export()
        self.assertEqual(report["scores"][0]["failure"], "no_ground_truth")
        self.assertIsNone(report["reference"]["surface_m"])
        self.assertEqual(report["window"]["no_reference"], 5)
        self.assertEqual(report["window"]["within_05"], 0)

    def test_stale_and_empty_scans_can_be_inspected_without_claiming_support(self):
        self.meta["scans_ns"] = [NS-500_000_000, NS-300_000_000]
        self.save()
        write(self.primary, [self.row("R3", None)])
        report = self.export()
        self.assertFalse(report["latest_fresh"])
        self.assertEqual(report["latest"]["in_frame"], 4)
        self.meta.update(scans_ns=[], point_counts=[])
        np.savez_compressed(self.packet / "lidar.npz")
        self.save()
        write(self.primary, [self.row("R3", None)])
        report = self.export(points=True)
        self.assertEqual(report["window"]["in_box"], 0)
        self.assertIsNone(report["latest"]["median_in_box_m"])
        self.assertEqual(read(self.out / report["points_file"])["data"], [])

    def test_wrong_id_revisit_receipt_mask_and_error_fail_closed(self):
        original = read(self.primary)
        for override in (dict(id="other"), dict(use_second=True), dict(final_channel=2),
                         dict(digest="different"), dict(ledger_id=456), dict(box=[0, 0, 2, 2]),
                         dict(reference_m=9.), dict(signed_m=1.), dict(ae_m=2.),
                         dict(range_m=8.), dict(hit05=False)):
            write(self.primary, [dict(original[0], **override)])
            with self.subTest(override=override), self.assertRaises(ValueError):
                self.export()
        write(self.primary, original)
        png(self.evaluation / "mask.png", np.zeros_like(self.mask))
        with self.assertRaisesRegex(ValueError, "mask"):
            self.export()

    def test_duplicate_or_ambiguous_method_requires_explicit_pairing(self):
        write(self.secondary, [self.row("R3", 10.)])
        with self.assertRaisesRegex(ValueError, "focus"):
            run(self.root, self.out, [self.primary, self.secondary], [KEY], focus="R3")
        with self.assertRaises(ValueError):
            self.export(modes=["unavailable"])
        with self.assertRaises(ValueError):
            run(self.root, self.packet, [self.primary], [KEY])
        with self.assertRaises(ValueError):
            run(self.root, self.out, [self.primary], ["../other"])


if __name__ == "__main__":
    unittest.main()
