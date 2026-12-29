import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
import xml.etree.ElementTree as ET

from tools.experiments.ego_fix import report


class PortableStudy(unittest.TestCase):
    def setUp(self):
        self.data = json.loads((report.PUBLISH/"metrics.json").read_bytes())

    def test_offline_render_and_no_source_references(self):
        with TemporaryDirectory() as tmp:
            out = Path(tmp)
            report.render(self.data,out,"README.md")
            html = (out/"index.html").read_text(encoding="utf8")
            raw = html.split('<script id="evidence" type="application/json">')[1].split("</script>")[0]
            self.assertEqual(json.loads(raw),self.data)
            self.assertNotIn("__EVIDENCE__",html)
            self.assertNotIn("fetch(",html)
            self.assertIn("connect-src 'none'",html)
            self.assertNotIn("start_position",raw)
            for name in ("acceleration","registration"):
                svg = ET.parse(out/"figures"/(name+".svg")).getroot()
                self.assertEqual(svg.get("viewBox"),"0 0 1200 720")
                self.assertGreater(len(svg.findall(".//{*}polyline")),8)

    def test_new_study_cannot_inherit_interpretation(self):
        self.data["history"]["counts"]["planner_timeout"]-=1
        with TemporaryDirectory() as tmp, self.assertRaisesRegex(ValueError,"interpretation"):
            report.render(self.data,Path(tmp),"interpretation.md")

    def test_single_length_example_is_measured(self):
        before, after = self.data["series"]["curve_pair"]
        self.assertLess(max(v for t,v in before["sampled"]),1.2)
        self.assertGreater(max(v for t,v in before["line"]),1.2)
        self.assertAlmostEqual(max(v for t,v in before["line"]),1.230517,places=5)
        self.assertAlmostEqual(max(v for t,v in after["line"]),.554274,places=5)
        self.assertGreater(after["line"][-1][0],before["line"][-1][0])

    def test_relative_series_not_adjusted_to_finish(self):
        from math import dist
        _,x,y,ox,oy,nx,ny = self.data["series"]["track"][-1]
        example = self.data["history"]["example"]
        self.assertAlmostEqual(dist((x,y),(ox,oy)),example["old_end_xy_m"],places=5)
        self.assertAlmostEqual(dist((x,y),(nx,ny)),example["translated_end_xy_m"],places=5)

    def test_include_valid_original_decisions(self):
        case = self.data["cases"]
        self.assertEqual(len(case),8)
        self.assertEqual({r["job"] for r in case if r["would_settle"] and r["old_task_success"]},
                         {"P1-02","P1-30"})
        self.assertTrue(all(not r.get("target") for r in case))
