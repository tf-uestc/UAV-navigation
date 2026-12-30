from hashlib import sha256
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from tools.outdoor import range_analysis as ra


class Paired(unittest.TestCase):
    def setUp(self):
        folder = TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        plan, self.data = [], []
        for i in range(9):
            k = str(i)
            item = dict(id=k, intended_range=5, group="D", object=i//3, channel=i%3,
                        planned_negative=False, condition=i%3)
            plan.append(item)
            folder = self.root/"evaluation"/k
            folder.mkdir(parents=True)
            ref = dict(mask_repeat_pixels=90, surface_m=5., measurable_surface=True,
                       reference_verified=True, tight_px=[10,10,25,17])
            (folder/"reference.json").write_text(json.dumps(ref))
            for name in ra.REQUIRED:
                self.data.append(dict(item, **{"class":"observable"}, initial_m=5.,
                    mode=name, matched=True, returned=True, valid=True, detected=True,
                    hit05=True, iou=.8, coverage=.9, box=[20,20,50,34], mask_px=90,
                    final_class="observable", reference_m=5., range_m=5.5,
                    surface_enu=[5.5,0,0], ae_m=.5, signed_m=.5, direction_deg=0.,
                    visible_xyz_m=.5, ledger_id=i+1, detector="ok", digest="hash",
                    failure=None, initial_detector="ok", initial_ledger_id=i+1,
                    base="R3", source="lidar"))
        self.plan = self.root/"plan.json"
        self.plan.write_text(json.dumps(plan))
        frozen = patch.dict(ra.judge.FROZEN, D=sha256(self.plan.read_bytes()).hexdigest())
        frozen.start()
        self.addCleanup(frozen.stop)
        self.out = self.root/"summary"

    def build(self):
        data = self.root/"rows.json"
        data.write_text(json.dumps(self.data))
        return ra.report(self.root,self.out,[(k,data,k) for k in ra.REQUIRED])

    def test_shared_draws_and_threshold(self):
        report = self.build()
        self.assertEqual(report["summary"]["R1"]["hit05"],9)
        self.assertFalse(report["summary"]["R1"]["descriptive_thresholds"])
        self.assertEqual(report["pairs"][0]["delta_ci"]["mae"],[0.,0.])
        self.assertEqual(report["pairs"][0]["changes"]["valid"]["kept"],9)
        self.assertRaises(FileExistsError,self.build)

    def test_unmeasured_is_not_perfect(self):
        for r in self.data:
            if r["mode"] == "R1":
                r.update(returned=False, valid=False, hit05=False, surface_enu=None,
                         range_m=None, failure="no_range", ae_m=None)
        result = self.build()
        stats = result["summary"]["R1"]
        self.assertIsNone(stats["mae"])
        self.assertIsNone(stats["ci"]["mae"])
        self.assertEqual(stats["no_range"],9)
        self.assertEqual(result["pairs"][0]["changes"]["valid"]["loss"],9)

    def test_refuse_incomplete_or_double_count(self):
        row = self.data.pop()
        self.assertRaises(ValueError,self.build)
        self.data.extend([row,row])
        self.assertRaises(ValueError,self.build)
        self.assertFalse(self.out.exists())

    def test_bind_baseline_calls_and_errors(self):
        for name, key, value in (("R6","initial_ledger_id",101),("R7","digest","other"),
                                  ("R1","reference_m",4.8),("R0","initial_m",5.1),
                                  ("R5","hit05",False),("R4","ae_m",.2)):
            r = next(row for row in self.data if row["mode"] == name)
            old, r[key] = r[key], value
            self.assertRaises(ValueError,self.build)
            r[key] = old

    def test_initial_not_final_distance_stratum(self):
        r = next(row for row in self.data if row["mode"] == "R6")
        r.update(second_look=True, range_m=2.5, reference_m=2.)
        report = self.build()
        table = [s for s in report["strata"] if s["dimension"]=="distance" and s["method"]=="R6"]
        self.assertEqual([(s["level"],s["N"]) for s in table],[("3–6",9)])

    def test_tampered_plan(self):
        self.plan.write_bytes(self.plan.read_bytes()+b" ")
        self.assertRaises(ValueError,self.build)

    def test_paired_error_and_coverage_change_are_separate(self):
        a = next(row for row in self.data if row["mode"] == "R0")
        a.update(returned=False, valid=False, hit05=False, surface_enu=None,
                 range_m=None, failure="no_range", ae_m=None)
        b = next(row for row in self.data if row["mode"] == "R1")
        b.update(range_m=6.4, ae_m=1.4, signed_m=1.4, hit05=False, failure="large_error")
        pair = self.build()["pairs"][0]
        self.assertEqual(pair["both_valid"],8)
        self.assertEqual(pair["common_mae_delta_m"],0.)
        self.assertEqual(pair["common_mae_delta_ci"],[0.,0.])
        self.assertAlmostEqual(pair["own_mae_delta_m"],.1)
        self.assertGreater(pair["delta_ci"]["mae"][1],0.)

    def test_bind_external_pin_and_static_observation(self):
        row = next(row for row in self.data if row["mode"] == "R3")
        row.update(second_look=True)
        self.assertRaises(ValueError,self.build)
        row.update(second_look=False)
        data = self.root/"rows.json"
        data.write_text(json.dumps(self.data))
        self.assertRaises(ValueError,ra.report,self.root,self.out,
                          [(k,data,k) for k in ra.REQUIRED],pins={})
        self.assertFalse(self.out.exists())
