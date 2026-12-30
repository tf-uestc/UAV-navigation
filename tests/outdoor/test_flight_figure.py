"""Standalone flight plots from synthetic scorer fixtures and sealed light archives."""
import copy
import hashlib
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from xml.etree import ElementTree

from tools.outdoor import flight_bundle as archive, flight_figure as plot, flight_score
if __package__:
    from .test_flight_score import fixture
else:
    from test_flight_score import fixture


class SingleFlight(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.run = self.root/"runs/r001"
        self.run.mkdir(parents=True)
        self.fig = self.root/"plot.svg"

    def make(self, **kw):
        self.route, self.trace, self.events, self.meta, self.save = fixture(self.run,**kw)
        return self.rescore()

    def rescore(self):
        self.save()
        score = flight_score.score(self.route,self.meta["mode"],self.run)
        (self.run/"score_review.json").write_bytes(archive.canonical(score))
        return score

    def test_existing_score_real_curve_reproducible_no_web_or_large_payload(self):
        score = self.make()
        summary = self.root/"result.json"
        m = plot.render(self.run,self.fig,summary=summary)
        self.assertEqual(m["passed"], score["passed"])
        self.assertEqual(m["cruise_stops"],0)
        self.assertEqual(len(m["switches"]),1)
        self.assertAlmostEqual(m["final_error_m"],0)
        self.assertAlmostEqual(m["speed_peak_mps"],.5)
        self.assertAlmostEqual(m["position_peak_mps"],.5)
        self.assertTrue(m["map"]["north_up"])
        self.assertEqual(m["svg_sha"],hashlib.sha256(self.fig.read_bytes()).hexdigest())
        self.assertEqual(json.loads(summary.read_bytes())["svg_sha"],m["svg_sha"])
        svg = ElementTree.fromstring(self.fig.read_bytes())
        self.assertEqual(svg.get("viewBox"),"0 0 1600 1132")
        for e in svg.iter():
            self.assertNotIn(e.tag.split("}")[-1],("script","image","foreignObject","metadata"))
        again = self.root/"again.svg"
        plot.render(self.run,again,score={"records":[score]},run_id="r001")
        self.assertEqual(self.fig.read_bytes(),again.read_bytes())
        self.assertLess(m["svg_bytes"],60_000)
        with self.assertRaises(ValueError):
            plot.render(self.run,self.fig)

    def test_stop_and_dynamic_transition(self):
        self.make(mode="E0",pause=12)
        result = plot.render(self.run,self.fig)
        self.assertGreater(result["cruise_stops"],0)
        self.assertEqual(len(result["switches"]),2)
        self.assertTrue(all(s["end_s"]-s["start_s"] >= .5 for s in result["stops"]))
        self.assertIn("#fbe5e8",self.fig.read_text(encoding="utf8"))
        self.make(kind="dynamic")
        next_fig = self.root/"redirect.svg"
        result = plot.render(self.run,next_fig)
        self.assertTrue(result["retarget_s"] > 0)
        self.assertNotEqual(result["gates"][-1]["point"],result["original_targets"][-1])
        self.assertIn("原目标",next_fig.read_text(encoding="utf8"))

    def test_fault_is_not_an_arrival_or_a_cruise_stop(self):
        scored = self.make(fault="emergency_stop")
        m = plot.render(self.run,self.fig)
        self.assertEqual(m["passed"],scored["fault_response"]["verified"])
        self.assertFalse(m["completed"])
        self.assertEqual(m["cruise_stops"],0)
        self.assertEqual([e["event"] for e in m["events"]],
                         ["rolling_inject","rolling_brake","rolling_stopped"])
        self.assertIn("急停", self.fig.read_text(encoding="utf8"))

    def test_video_uses_only_bound_observation(self):
        self.make()
        goal = self.route["vertices"][0]
        self.route.update(kind="video", vertices=[])
        self.meta.update(stage="video", manifest_sha=archive.digest([self.route]))
        self.events.append(dict(event="demo_observation", goal=goal, s=9.99))
        (self.run/"manifest.json").write_bytes(archive.canonical([self.route]))
        (self.run/"route.json").write_bytes(archive.canonical(self.route))
        self.rescore()
        m = plot.render(self.run,self.fig)
        self.assertEqual(m["gates"][0]["point"],tuple(goal))
        next(e for e in self.events if e["event"]=="demo_observation")["goal"]=[7.,0.,10.]
        self.rescore()
        with self.assertRaisesRegex(ValueError,"unbound video goal"):
            plot.render(self.run,self.root/"wrong.svg")

    def test_spikes_and_duplicate_timestamp_use_exact_differences(self):
        self.make()
        self.trace[31]["ned"][1] += .8
        self.trace[41]["velocity_ned"][1] = 5.
        self.trace[51]["sim_ns"] = self.trace[50]["sim_ns"]
        s = self.rescore()
        m = plot.render(self.run,self.fig)
        self.assertEqual(m["repeated"],1)
        self.assertEqual(m["speed_peak_mps"],5.)
        self.assertGreater(m["position_peak_mps"],8.)
        self.assertAlmostEqual(m["position_peak_mps"],s["metrics"]["position_speed_mps"]["max"])
        points = [(i/1000, v) for i,v in enumerate([3.,6.,-8.,1.,2.,8.,2.,4.])]
        self.assertEqual(list(plot.envelope(points)),[points[i] for i in (0,2,5,7)])

    def test_refuse_stale_score_and_inconsistent_path_or_time(self):
        score = self.make()
        changed = copy.deepcopy(score)
        changed["metrics"]["path_m"] += 1.
        with self.assertRaisesRegex(ValueError,"path_m"):
            plot.render(self.run,self.fig,score=changed)
        with self.assertRaises(ValueError):
            plot.render(self.run,self.fig,run_id="another")
        self.trace[20]["sim_ns"] = self.trace[17]["sim_ns"]
        self.save()
        with self.assertRaisesRegex(ValueError,"SHA mismatch"):
            plot.render(self.run,self.fig)
        self.rescore()
        with self.assertRaisesRegex(ValueError,"reversed"):
            plot.render(self.run,self.fig)
        self.assertFalse(self.fig.exists())

    def test_verified_review_has_same_measurements_and_explicit_sparse_label(self):
        original = self.make()
        raw = plot.render(self.run,self.fig)
        sealed = self.root/"sealed"
        receipt = archive.pack(self.run/"manifest.json",self.run.parent,sealed,only=["r001"])
        local = self.root/"local"
        local.mkdir()
        for k in ("review.tar.gz","receipt.json"):
            (local/k).write_bytes((sealed/k).read_bytes())
        preview = self.root/"preview.svg"
        report = plot.render(local,preview,run_id="r001",receipt_sha=archive.digest(receipt))
        self.assertIn("全量轨迹与稀疏事件",preview.read_text(encoding="utf8"))
        self.assertTrue(report["externally_pinned"])
        for k in ("inputs","score_sha","switches","path_m","position_peak_mps","gates","stops"):
            self.assertEqual(raw[k],report[k])
        with self.assertRaises(ValueError):
            plot.load(local,score=dict(original, passed=False))
        with self.assertRaises(ValueError):
            plot.load(local,receipt_sha="0"*64)
        with (local/"review.tar.gz").open("ab") as f:
            f.write(b"x")
        with self.assertRaises(ValueError):
            plot.load(local)


if __name__ == "__main__":
    unittest.main()
