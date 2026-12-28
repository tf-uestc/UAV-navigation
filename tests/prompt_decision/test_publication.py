"""The numeric packet should be verifiable even without any UAV-ON imagery."""
import contextlib
import io
from pathlib import Path
import shutil
from tempfile import TemporaryDirectory
import unittest

from tools.experiments.prompt_decision.common import table
from tools.experiments.prompt_decision.online_plan import schedule
from tools.experiments.prompt_decision.release import DATA, check, rows

PUBLIC = Path(__file__).resolve().parents[2]/"docs/prompt-decision"


class PublicationTests(unittest.TestCase):
    def test_plan_counts(self):
        plan = schedule(list(range(51)))
        self.assertEqual(sum(r["pair_1"]=="A4" for r in plan),26)
        self.assertEqual(sum(r["stage"]=="smoke" for r in plan),3)
        for col in ["trio_1","trio_2","trio_3"]:
            for arm in ["P1","P3","A4"]:
                self.assertEqual(sum(r[col]==arm for r in plan),17)

    def test_no_duplicate_task(self):
        with self.assertRaises(ValueError):
            schedule([0]*51)

    def test_published_numbers(self):
        with contextlib.redirect_stdout(io.StringIO()):
            check(PUBLIC)

    def test_modified_entry_is_not_credited(self):
        with TemporaryDirectory() as scratch:
            dest = Path(scratch)
            for f in DATA:
                (dest/f).parent.mkdir(parents=True,exist_ok=True)
                shutil.copyfile(PUBLIC/f,dest/f)
            p = dest/"tables/states.csv"
            batch = rows(p)
            r = next(x for x in batch if x["intent"]=="LOOK")
            r["evidence5"],r["near5"]="1","1"
            table(p,batch)
            with self.assertRaisesRegex(ValueError,"bad credit"):
                check(dest)


if __name__=="__main__":
    unittest.main()
