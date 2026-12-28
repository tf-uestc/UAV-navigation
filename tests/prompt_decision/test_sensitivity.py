"""Counterfactual diagnostics must not invent a choice or use altered score membership."""
from copy import deepcopy
import unittest

from tools.experiments.prompt_decision.sensitivity import optional_landmarks, score_rank, transitions


class SensitivityTests(unittest.TestCase):
    def setUp(self):
        self.obj = dict(site="B", target=None, reason="shore")
        self.grid = {"A":{"first_supported":1}, "B":{"first_supported":0}, "C":{"first_supported":1}}
        self.scores = {"A":.45,"B":.94,"C":.9}

    def test_omitted_list_is_the_only_imputation(self):
        keep = deepcopy(self.obj)
        self.assertEqual(optional_landmarks(self.obj,self.grid,"P1"), dict(self.obj,landmarks=[]))
        self.assertEqual(self.obj,keep)
        for key in keep:
            self.assertIsNone(optional_landmarks({k:v for k,v in keep.items() if k!=key},self.grid,"P1"))
        for x in [dict(landmarks=None),dict(landmarks=[]),dict(site="D"),dict(target={"view":3}), dict(site=None)]:
            self.assertIsNone(optional_landmarks(dict(self.obj,**x),self.grid,"P1"))

    def test_other_contracts_stay_strict(self):
        self.assertIsNone(optional_landmarks(self.obj,self.grid,"P2"))
        self.assertIsNone(optional_landmarks(self.obj,self.grid,"P3"))
        obj=dict(self.obj,scores=self.scores,uncertain=False)
        self.assertEqual(optional_landmarks(obj,self.grid,"P3"),dict(obj,landmarks=[]))

    def test_scores_survive_guard(self):
        self.assertEqual(score_rank(self.grid,self.scores,False),"B")
        self.assertEqual(score_rank(self.grid,self.scores,True),"C")
        self.assertEqual(score_rank(self.grid,dict(self.scores,A=.9),True),"A")
        self.assertEqual(score_rank(self.grid,self.scores,False),"B")

    def test_no_supported_point(self):
        self.assertIsNone(score_rank({"B":self.grid["B"]},{"B":.9},True))
        self.assertIsNone(score_rank({}, {},False))
        with self.assertRaises(ValueError):
            score_rank(self.grid,{"A":.4},True)

    def test_matched_transitions(self):
        u=dict(intent="SELECT",evidence5=1)
        v=dict(intent="LOOK",evidence5=0)
        rows=transitions({"01-000":dict(A4=u,P1=v,P2=u,P3=u),"02-000":dict(A4=v,P1=u,P2=v,P3=v)},"main")
        self.assertEqual(sum(x["n"] for x in rows),6)
        self.assertEqual(sum(x["n"] for x in rows if x["historical_supported"] and not x["proposed_supported"]),1)
        self.assertEqual(sum(x["n"] for x in rows if not x["historical_supported"] and x["proposed_supported"]),1)

if __name__=="__main__":
    unittest.main()
