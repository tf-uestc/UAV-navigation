"""Synthetic views and a private test wallet. All network calls disabled."""
from contextlib import redirect_stdout
import io
import json
import unittest
from unittest.mock import patch

import numpy as np

from navigation_core.outdoor import focus, relook
from tools.outdoor import consensus, focus_search as cmd
from tests.outdoor import test_relook_operator as setup
from tests.outdoor.test_relook import localized


A = [105,115,195,205]
B = [455,445,555,545]
WHITE = np.full((512,512,3), 255, dtype=np.uint8)


def model_box(w, b):
    return None if b is None else [int(round(x)) for x in localized(w,b)]


def obs(w, b, key):
    return relook.observe(w,dict(box=model_box(w,b), ledger_id=key, digest=str(key),
                                status="ok" if b else "not_found"))


def cases(boxes, picture=WHITE):
    old = list(boxes)+[None]*(6-len(boxes))
    votes = [obs(w, b, j+1) for j,(w,b) in enumerate(zip(relook.ORIGINAL,old))]
    base = consensus.choose([model_box(w,b) for w,b in zip(relook.ORIGINAL,old)])
    design, windows = focus.plan(base, votes, picture)
    return base, votes, design, windows


class Decision(unittest.TestCase):
    @staticmethod
    def check(old, guesses, mutate=None, image=WHITE):
        q2, votes, design, windows = cases(old, image)
        fresh = [obs(w,b,i+7) for i,(w,b) in enumerate(zip(windows,guesses))]
        if mutate:
            mutate(fresh)
        return focus.decide(q2,votes,fresh,design)

    def test_protected_and_strong_conflict(self):
        # Two equivalent full-frame coordinates and a disjoint pair of tiles.
        self.assertEqual(cases([A,A,A])[2]["reason"],"protected")
        self.assertEqual(cases([A,A,B,B])[2]["reason"],"multiple")
        self.assertEqual(self.check([A,A,A],[])["box"],A)
        self.assertEqual(self.check([],[])["change"],"no_window")

    def test_exploration_from_raw_pixels_only(self):
        image = WHITE.copy()
        image[189:283,120:204,2] = 0
        a = cases([],image)
        self.assertEqual(a[2:], cases([],image.copy())[2:])
        self.assertGreaterEqual(len(a[3]),2)
        self.assertLessEqual(len(a[3]),4)
        self.assertTrue(all(w.family.startswith("probe") and w.size==1024 for w in a[3]))
        with self.assertRaises(ValueError):
            cases([],image[...,0])

    def test_inverse_crop_and_direct_support(self):
        q2, votes, design, windows = cases([None,None,A])
        self.assertIsNone(q2["box"])
        self.assertEqual(len(windows),2)
        self.assertNotEqual(windows[0].rect,windows[1].rect)
        self.assertTrue(windows[1].mirror)
        selected = self.check([None,None,A],[A,A])
        self.assertEqual(selected["change"],"new")
        self.assertIn(selected["box"], [obs(w,A,i+7)["box"] for i,w in enumerate(windows)]+[votes[2]["box"]])
        self.assertTrue(np.allclose(selected["box"],A,atol=.5))
        self.assertEqual(len(selected["support"]),3)
        self.assertEqual(self.check([A],[A,A])["change"],"confirmed")

    def test_null_ties_and_cut_votes(self):
        for pair in ([None,None],[A,None],[None,A]):
            self.assertIsNone(self.check([None,None,A],pair)["box"])
        def cut(p):
            p[0]["cut"]=True
        self.assertIsNone(self.check([None,None,A],[A,A],cut)["box"])
        self.assertIsNone(focus._medoid([dict(box=A),dict(box=[106,115,196,205])]))

    def test_deduplication_and_partial_window(self):
        def duplicate(p):
            p[1].update(digest=p[0]["digest"],ledger_id=p[0]["ledger_id"])
        self.assertEqual(self.check([A],[A,A],duplicate)["change"],"duplicate")
        def conflict(p):
            p[1]["ledger_id"]=p[0]["ledger_id"]
        with self.assertRaises(ValueError):
            self.check([A],[A,A],conflict)
        with self.assertRaises(ValueError):
            self.check([A],[A])
        def shifted(p):
            p[0]["name"]="changed"
        with self.assertRaises(ValueError):
            self.check([A],[A,A],shifted)

    def test_foreign_q2(self):
        q, old, _, _ = cases([A])
        with self.assertRaises(ValueError):
            focus.plan(dict(q, box=B),old,WHITE)

    def test_context_rejects_single_challenger_when_original_confirmed(self):
        self.assertEqual(self.check([A,None,B],[A,A,B,B])["box"],A)
        recovery = self.check([A,None,B],[None,None,B,B])
        self.assertEqual(recovery["change"],"recheck")
        self.assertTrue(np.allclose(recovery["box"],B,atol=.5))

    def test_conflict_must_survive_second_pair_tie(self):
        image = WHITE.copy()
        image[54:113,67:139,2]=0
        image[330:377,370:415,0]=35
        guesses = [A,A]+[[(376+b)/.512,344/.512,(424+b)/.512,392/.512] for b in (0,2)]
        result = self.check([None,None,A],guesses,image=image)
        self.assertEqual(result["change"],"incompatible_pairs")
        self.assertIsNone(result["box"])


class Pipeline(unittest.TestCase):
    def setUp(self):
        self.fixture = setup.Operator()
        self.fixture.setUp()
        self.addCleanup(self.fixture.doCleanups)
        self.roster, self.packet = self.fixture.roster, self.fixture.packet
        self.root, self.work, self.calls = self.fixture.root, self.fixture.work, self.fixture.calls

    def run_trial(self, count, op, **kwargs):
        with patch.multiple(cmd,COUNT=count,Q2=self.roster()), redirect_stdout(io.StringIO()):
            return cmd.run(self.root,self.work,action=op,**kwargs)

    def test_pilot_and_sealed_resume(self):
        all_dirs = [self.packet(i,stable=i%2==1) for i in range(9)]
        with self.assertRaises(ValueError):
            cmd.run(self.root,self.work,action="prepare")
        pin = self.run_trial(9,"prepare")
        self.assertFalse(self.calls)
        with self.assertRaises(ValueError):
            self.run_trial(9,"execute",pin="0"*64)
        self.assertFalse(self.calls)
        a = self.run_trial(9,"execute",pin=pin,pilot=True,workers=2)
        self.assertFalse((all_dirs[8]/"q12.json").exists())
        self.assertEqual(a["processed"],8)
        self.assertEqual(a,self.run_trial(9,"verify",pin=pin,pilot=True))
        b = self.run_trial(9,"execute",pin=pin)
        self.assertEqual(b,self.run_trial(9,"verify",pin=pin))
        self.assertEqual(len(self.calls), b["requests"])
        self.assertEqual(b["processed"],9)
        self.assertEqual(b["triggered"],5)
        self.assertLessEqual(len(self.calls),20)
        old = len(self.calls)
        (all_dirs[7]/"q12.json").write_bytes(b"{}")
        with self.assertRaises(ValueError):
            self.run_trial(9,"verify",pin=pin)
        self.assertEqual(len(self.calls),old)

    def test_interrupted_not_billed_twice(self):
        f = self.packet()
        self.fixture.fail = True
        pin = self.run_trial(1,"prepare")
        a = self.run_trial(1,"execute",pin=pin)
        self.assertEqual(a["changes"],{"incomplete":1})
        self.assertEqual(a,self.run_trial(1,"verify",pin=pin))
        self.assertGreater(a["additional_pending_units"],0)
        self.assertEqual(len(self.calls),1)
        self.assertEqual(json.loads((f/"q12.json").read_bytes())["box"],
                         json.loads((f/"consensus.json").read_bytes())["box"])
