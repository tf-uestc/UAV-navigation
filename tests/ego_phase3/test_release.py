import json
from pathlib import Path
import tempfile
import unittest

from tools.experiments.ego_phase3 import archive,cohort,figures,measures,publish
from tools.experiments.ego_report.archive import packet


class TestRelease(unittest.TestCase):
    def test_separate_history_and_live_jobs(self):
        meta=[{"file":"part-001.tar.xz","jobs":{j["id"]:"digest"for j in cohort.jobs()}}]
        frames={"one":{"file":"F3-02-005-v0.jpg"}}
        approved=archive.nameset(meta,frames,False)
        self.assertIn("cases/frames/F3-02-005-v0.jpg",approved)
        self.assertNotIn("summary/collisions.csv",approved)
        self.assertFalse(any(x.startswith(("private/","logs/","deploy/")) for x in approved))
        with self.assertRaises(ValueError):
            archive.nameset(meta,{"x":{"file":"../private/key"}},False)
        del meta[0]["jobs"]["F1-00"]
        with self.assertRaises(ValueError):
            archive.nameset(meta,frames,False)

    def test_public_convenience_exports_do_not_forward_replies(self):
        row=dict(episode=1,arm="L3",prompt="P3",private_value="X",job_id="L3-01",request_id="id",reply="text")
        public=publish.pick(row,publish.PUBLIC_FIELDS)
        self.assertEqual(public,dict(episode=1,arm="L3",prompt="P3",job_id="L3-01"))
        with tempfile.TemporaryDirectory() as folder:
            dest=Path(folder)/"sample.html"
            test={"label":"one </script><script>bad()</script>"}
            publish.html(test,dest)
            self.assertEqual(packet(dest.read_bytes()),test)
            self.assertNotIn("<script>bad()",dest.read_text(encoding="utf8"))

    def test_exploratory_interaction_does_not_pool_arms(self):
        rows=[]
        for k in measures.ORDER:
            for i in cohort.TASKS:
                score=int(k=="L1" and i!=25 or k=="F1" and i==25)
                rows.append(dict(arm=k,sr=score,spl=score,episode=i,osr=score,collision=0,
                                 planner_end=1-score,unknown_end=1-score,timeout_end=0,unknown_plans=1-score,
                                 failure="success" if score else "planner",name=figures.NAMES[i],detail="test",
                                 reason="stop" if score else "planner_exhausted",path_m=50.,wall_s=100.))
        tests,pairs=measures.contrasts(rows)
        self.assertEqual(len(pairs),120)
        self.assertEqual(len(tests),8)
        self.assertEqual(tests[0]["lost"],[25])
        self.assertEqual(tests[0]["wins"],14)
        self.assertEqual(tests[0]["n"],15)
        self.assertAlmostEqual(tests[0]["delta_sr"],13/15)
        self.assertLess(tests[0]["p_holm"],.05)
        self.assertEqual(tests[1]["p_holm"],1)
        self.assertTrue(all("p_exact" not in x for x in tests[4:]))
        self.assertEqual(len(tests[0]["prevented_end_to_success"]),14)
        self.assertEqual(tests[0]["planner_end_more"],[25])
