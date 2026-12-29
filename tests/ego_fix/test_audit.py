import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from navigation_core.storage import write_json
from tools.experiments.ego_fix import audit


class AuditTests(unittest.TestCase):
    def test_translation_only_uses_prescribed_origin(self):
        # Nonzero origins catch accidental fitting to the world trace.
        events = [dict(event="registered", origin=[2,1,0], translation=[31,8,0],
                       transform=[[0,-1,0],[1,0,0],[0,0,1]])]
        track = [dict(local_enu=[x+2,1,0],ned=[10,30+x+.1,0]) for x in (0,3,6)]
        q = audit.frame("anonymous",events,track)
        self.assertAlmostEqual(q["old_deg"],90.)
        self.assertGreater(q["old_xy_rms_m"],5.)
        self.assertAlmostEqual(q["translated_xy_rms_m"],.1)
        self.assertAlmostEqual(q["displacement_only_rms_m"],0.)
        self.assertAlmostEqual(q["max_displacement_m"],6.)

    def make(self, path, *, step=.1, duplicate=False, result="ok"):
        path.mkdir()
        row = dict(result=result, distance=.20, vx=0., requests=1,
                   elapsed_s=.1, duration=1., speed=.1, accel=0., xy=.4, z=1.)
        write_json(path/"summary.json", dict(real_planner=True, controller=False, rendered=False,
                                             rows=[row],counts={result:1}))
        curve = dict(event="bench_curve", xyz=[[step*i,0.,1.] for i in range(4)],
                     degree=3, knots=list(range(-3,5)), **row)
        (path/"events.jsonl").write_text((json.dumps(curve)+"\n")*(2 if duplicate else 1))

    def test_audit_recomputes_curve(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            self.make(root/"base")
            self.make(root/"new")
            result = audit.check_grid(root,root,"base","new","paired.csv")
            self.assertAlmostEqual(result["after"]["velocity_bound"],.1)
            self.assertEqual(len(audit.csvrows(root/"paired.csv")),1)

    def test_do_not_trust_summary_alone(self):
        for kwargs in (dict(step=1.3),dict(duplicate=True),dict(result="planner_timeout")):
            with TemporaryDirectory() as tmp:
                root = Path(tmp)
                self.make(root/"base")
                self.make(root/"new", **kwargs)
                with self.assertRaises(ValueError):
                    audit.check_grid(root,root,"base","new","paired.csv")

    def test_no_partial_heading_summary(self):
        with self.assertRaises(RuntimeError):
            audit.summarize([(19.,0.)]*20)
        self.assertAlmostEqual(math.remainder(359.9,360.),-.1)

    def test_measure_peak_between_legacy_samples(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            self.make(root/"base")
            self.make(root/"new")
            path = root/"base"/"events.jsonl"
            line = json.loads(path.read_bytes())
            line.update(xyz=[[v*1.4*.025**2,0.,1.] for v in (0,0,0,1,2)],
                        knots=[(i-3)*.025 for i in range(9)])
            path.write_text(json.dumps(line)+"\n")
            result = audit.check_grid(root,root,"base","new","paired.csv")
            missed, = result["before"]["between_samples"]
            self.assertAlmostEqual(missed["sampled"],0.)
            self.assertAlmostEqual(missed["peak"],1.4)
            self.assertFalse(result["after"]["between_samples"])
