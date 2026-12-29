"""Post-run checks with synthetic data only."""
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

SCRIPTS=Path(__file__).resolve().parents[2]/"tools/experiments/pano90"
sys.path.insert(0,str(SCRIPTS))
from stats import paired, exact, wilson, details, dispatch, METRICS
from audit import relative_heading, table, save
from benchmarks.common.state import append
from verify_download import verify
sys.path.remove(str(SCRIPTS))


class AuditTests(unittest.TestCase):
    def test_exact_small_samples(self):
        self.assertEqual(exact(0,0),1)
        self.assertEqual(exact(5,5),1)
        self.assertEqual(exact(0,6),.03125)
        self.assertEqual(exact(6,0),exact(0,6))
        self.assertAlmostEqual(wilson(0,51)[1],.070047,places=5)
        self.assertAlmostEqual(wilson(51,51)[0],1-wilson(0,51)[1])

    def test_pairs_exclude_incomplete(self):
        def row(ep,p,sr):
            item={k:"0" for k in METRICS}
            item.update(episode_id=str(ep),policy=p,sr=str(sr),cause="stop",first_view="",folder="",
                        name="cart",start_m="31",angle="22",size="small")
            return item
        data=[row(9,"A",1),row(10,"D",0),row(9,"D",1),row(10,"A",1),row(6,"D",1)]
        pairs,stats=paired(data)
        self.assertEqual([r["episode"] for r in pairs],["9","10"])
        self.assertEqual(stats["pairs"]["A_only"],1)
        self.assertEqual(stats["pairs"]["both"],1)
        self.assertEqual(stats["D_minus_A"]["sr"]["mean"],-.5)
        self.assertEqual(stats,paired(data[::-1])[1])

    def test_direction_relative_to_start(self):
        task=dict(start_pose=dict(start_quaternionr=[0,0,0,1],start_position=[0,0,0]),
                  pose=[[10,0,0],[0,2,0]])
        self.assertAlmostEqual(relative_heading(task),90)
        task["start_pose"]["start_quaternionr"]=[0,0,1,0]
        self.assertAlmostEqual(relative_heading(task),-90)

    def test_budget_and_zero_denominator(self):
        fields=METRICS+("scan_steps","api_seconds","input_tokens","output_tokens","cached","entered",
                        "rear_first","observations","feedback")
        row={k:"0" for k in fields}
        row.update(cause="step_limit",steps="150",turns="60",scan_steps="30",first_view="")
        r=details([row])
        self.assertEqual(r["turn_budget"],.4)
        self.assertEqual(r["sweep_fraction"],.2)
        self.assertEqual(r["no_detection"],1)
        self.assertIsNone(r["stop_given_entry"])
        self.assertIsNone(r["success_s"])

    def test_scheduler_projection(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d)
            rows=[dict(slot="1",duration=str(t),n="1",ended="9",state="COMPLETED") for t in [4,1,1,3]]
            table(root/"attempts.csv",rows)
            # Two consecutive wall-clock reads can be identical on Windows.
            # The four one-worker attempts occupy 9 s in this synthetic log.
            with patch("benchmarks.common.state.time") as clock:
                clock.time.side_effect=(0.,9.)
                append(root/"events.jsonl",event="session",capacity=3)
                append(root/"events.jsonl",event="end")
            info,_=dispatch(root,rows,1.14)
            self.assertEqual(info["dispatch_s"],9.)
            self.assertEqual(info["per_hour"],1600.)
            self.assertEqual(info["projected_batch_s"],7)
            self.assertEqual(info["projected_dynamic_s"],4)
            self.assertAlmostEqual(info["projected_saving_cny"],3*1.14/3600)

    def test_missing_or_duplicate_records_cannot_pass(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d)
            save(root/"remote-files.json",{})
            table(root/"trials.csv",[dict(policy="A",episode_id="1")]*102)
            with self.assertRaisesRegex(RuntimeError,"51 unique"):
                verify(root)
            # A 31-task sample with a historical ID cannot pass even when its size is right.
            table(root/"trials.csv",[dict(policy=p,episode_id=str(i)) for p in "AD" for i in range(31)])
            with self.assertRaisesRegex(RuntimeError,"31 unique"):
                verify(root,supplement=True)
