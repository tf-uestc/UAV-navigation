"""Synthetic receipts only. The operator fixture rejects all network access."""
from contextlib import redirect_stdout
import io
import json
import unittest

from navigation_core.outdoor import contrast as core, relook
from tools.outdoor import contrast_search as cmd
from tests.outdoor import test_relook_operator as setup


A = [120, 100, 250, 200]
B = [580, 230, 710, 330]


def observe(index, box):
    window = (relook.ORIGINAL+core.PAIR)[index]
    rec = dict(digest=str(index), ledger_id=index+100, box=box, status="ok" if box else "not_found")
    return relook.observe(window, rec)


def mirror(box):
    return [1000-box[2], box[1], 1000-box[0], box[3]]


class Pair(unittest.TestCase):
    def choice(self, old, new, baseline=None):
        return core.decide(dict(box=baseline, selected=None, support=[], status="ok" if baseline else "none"),
                           [observe(i, v) for i,v in enumerate(old+[None]*(6-len(old)))], new)

    def test_consistent_full_exposure_and_flip(self):
        first, second = observe(6,A), observe(7,mirror(A))
        self.assertEqual(first["box"],second["box"])
        self.assertEqual(self.choice([], [first,second])["box"], A)
        self.assertEqual(self.choice([A], [first,second], A)["change"], "preserved")
        self.assertEqual(self.choice([B,B], [first,second], B)["change"], "competing_instance")
        self.assertEqual(self.choice([B,B], [first,second])["change"], "separate_cluster")
        self.assertEqual(self.choice([B], [first,second], B)["box"], B)
        same = dict(second,digest=first["digest"],ledger_id=first["ledger_id"])
        self.assertEqual(self.choice([], [first,same])["change"], "shared_request")
        with self.assertRaises(ValueError):
            self.choice([], [first,dict(same,digest="wrong")])

    def test_ambiguous_or_absent_votes_cannot_force_a_box(self):
        a = observe(6,A)
        for v,r in [(None,"incomplete"),(observe(7,None),"negative"),
                    (observe(7,mirror(B)),"disagree"),(observe(7,[0,44,150,120]),"image_edge"),
                    (observe(7,mirror([152,100,282,200])),"weak_pair")]:
            self.assertEqual(self.choice([], [a,v])["change"],r)
            self.assertIsNone(self.choice([], [a,v])["box"])
        with self.assertRaises(ValueError):
            self.choice([], [observe(7,A),a])


class Pipeline(unittest.TestCase):
    setUp = setup.Operator.setUp
    roster = setup.Operator.roster
    packet = setup.Operator.packet
    bill = setup.Operator.bill
    synthetic_detect = setup.Operator.synthetic_detect

    def task(self, **flags):
        with redirect_stdout(io.StringIO()):
            return cmd.run(self.root, self.work, consensus_sha=self.roster(), **flags)

    def test_frozen_first_eight_resume_and_tampered_mirror(self):
        folders = [self.packet(i,stable=i%2==0) for i in range(9)]
        pin = self.task()
        self.assertFalse(self.calls)
        with self.assertRaises(ValueError):
            self.task(execute=True, manifest_sha="f"*64)
        self.assertFalse(self.calls)
        pilot = self.task(execute=True,manifest_sha=pin,pilot=True,workers=2)
        self.assertEqual((len(self.calls),pilot["processed"],pilot["requests"]),(16,8,16))
        self.assertFalse((folders[8]/"q10.json").exists())
        self.assertEqual(pilot,self.task(verify=True, manifest_sha=pin,pilot=True))
        report = self.task(execute=True,manifest_sha=pin)
        self.assertEqual((report["processed"],report["requests"]),(9,18))
        self.assertEqual(report["changes"],{"negative":9})
        self.assertEqual(report,self.task(verify=True, manifest_sha=pin))
        self.assertEqual(len(self.calls),18)
        f = folders[0]/"q10-reflected.json"
        self.assertIsNone(json.loads(f.read_bytes())["box"])
        f.write_bytes(b"{}")
        with self.assertRaises(ValueError):
            self.task(verify=True, manifest_sha=pin)
        self.assertEqual(len(self.calls),18)

    def test_interrupted_request_is_held_and_cannot_vote(self):
        folder = self.packet(0)
        pin = self.task()
        self.fail = True
        report = self.task(execute=True, manifest_sha=pin)
        self.assertEqual(report["changes"],{"incomplete":1})
        self.assertGreater(report["additional_pending_units"],0)
        self.assertEqual(report,self.task(verify=True,manifest_sha=pin))
        old,new = [json.loads((folder/n).read_bytes()) for n in ("consensus.json","q10.json")]
        self.assertEqual(old["box"],new["box"])
        self.assertEqual(len(self.calls),2)
