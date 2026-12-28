import unittest
from unittest.mock import patch
from pathlib import Path
from tempfile import TemporaryDirectory

from tools.experiments.prompt_decision.prepare import public_input, split
from tools.experiments.prompt_decision.common import save
from tools.experiments.prompt_decision.freeze import ranking
from tools.experiments.prompt_decision.evaluate import decision, legacy_reply, pixel_audit
from tools.experiments.prompt_decision.metrics import interval, LABELS, arm_order


class TestScoring(unittest.TestCase):
    def test_whitelist(self):
        with TemporaryDirectory() as td:
            folder = Path(td)
            save(folder/"views.json", dict(task=dict(subject="lighthouse", landmark=None, label="hidden"),
                 success=True, pose=[1, 2, 3], origin=[2,3,4,5], frames=[
                   dict(id="view%d"%i, direction="front", pose=[0,0,0]) for i in range(4)]))
            save(folder/"choices.json",[dict(id="X", x=0, y=3, bearing=2, path_m=4, gain=60,
                                                pose=[7,8,9], truth=True, reward=50, route=[[2,3]])])
            with patch("tools.experiments.prompt_decision.prepare.photo", return_value=dict(type="image")):
                obj, pictures = public_input(folder)
            self.assertEqual(obj, dict(subject="lighthouse", location=[2,3],
                    candidates=[dict(id="X", x=0, y=3, bearing=2, path_m=4, gain=60)]))
            self.assertNotIn("pose",str(pictures))

    def test_task_exclusion(self):
        rows = {}
        for i in range(30):
            rows["%02d-000"%i] = dict(sites=3, success=0, proxy=0, initial_null=1, persistent=i<10)
            rows["%02d-001"%i] = dict(sites=i%5, success=i%2, proxy=0, initial_null=0)
        for i in range(183):
            rows["%02d-%03d"%(30+i%18, i)] = dict(sites=4,success=1,proxy=1,initial_null=0)
        groups = split(list(rows),rows)
        self.assertEqual(groups,split(list(reversed(rows)),rows))
        self.assertFalse(set(groups["main"]) & set(groups["extra"]+groups["tune"]))
        self.assertFalse(set(x[:2] for x in groups["main"]) & set(x[:2] for x in groups["tune"]))
        self.assertEqual(len(set(groups["main"]+groups["extra"])),200)
        self.assertEqual(len(groups["pilot"]),12)
        self.assertEqual(sum(rows[k]["persistent"] for k in groups["pilot"]),5)

    def test_no_extra_credit(self):
        legacy = dict(obj=legacy_reply('[{"site":null,"target":null}]'),fault=None)
        self.assertEqual(decision("A4", legacy, {"A"})["intent"],"AUTO")
        self.assertEqual(decision("A4", legacy, set())["intent"],"HALT")
        legacy["fault"]="unknown site"
        self.assertEqual(decision("A4", legacy, {"A","B"})["intent"],"HALT")

    def test_score_clash_is_explicit(self):
        obj = dict(scores={"A":.2,"B":.4}, site="A", uncertain=False, target=None, reason="", landmarks=[])
        record = dict(obj=obj)
        self.assertEqual(decision("P3",record,{"A","B"})["site"],"B")
        self.assertEqual(decision("P3",record,{"A","B"},threshold=.41)["intent"],"LOOK")
        self.assertEqual(obj["site"],"A")

    def test_known_axis(self):
        # Optical forward is +north, right +east, down -up.
        v=dict(frames=[dict(pose=[0.,0.,1.,0.],optical_to_world=[[1,0,0],[0,0,1],[0,-1,0]])])
        b=dict(view=0,box=[730,230,770,270])
        self.assertEqual(pixel_audit(v,{"pose":[[10,5,-6]]},b),(1,1))
        self.assertEqual(pixel_audit(v,{"pose":[[-10,5,-6]]},b),(0,0))
        self.assertEqual(pixel_audit(v,{"pose":[[10,0,-1]]},b),(1,0))

    def test_cluster_resampling(self):
        rows=[]
        for a in LABELS:
            for k in ("00-001","00-002","01-001"):
                d = {f:0 for f in ("evidence3","evidence10","first_ok","supported_move","near5","severe",
                                    "calls","cost_cny","seconds","look","nominal_evidence")}
                rows.append(dict(key=k,arm=a,evidence5=int(k.startswith("00") and a=="P1"),**d))
        z=interval(rows,500)[0]
        self.assertEqual(z["more"],2)
        self.assertEqual(z["task_mean_delta"],.5)
        self.assertAlmostEqual(z["delta"],2/3)
        self.assertEqual((z["low"],z["high"]),(0,1))
        with self.assertRaises(ValueError):
            interval(rows[:-1],10)

    def test_ranking(self):
        stat = dict(invalid=0,supported=3,far_or_missing=1,retries=1)
        self.assertLess(ranking([stat]),ranking([dict(stat,supported=2)]))
        s = dict(evidence5=1,severe=1,calls=7)
        self.assertEqual(arm_order(dict(P1=s,P2=dict(s,calls=6),P3=dict(s,evidence5=2))),["P3","P2","P1"])
