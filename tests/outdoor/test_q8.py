import json
from hashlib import sha256
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from navigation_core.outdoor.extent import ORIGINAL, rerank
from tools.outdoor import q8, consensus


def envelopes(boxes):
    out = []
    for i,(w,b) in enumerate(zip(ORIGINAL,boxes)):
        local = None
        if b is not None:
            x,y,r,_ = w.rect
            local = [(v*512-origin*1000)/(r-x) for v,origin in zip(b,(x,y,x,y))]
        out.append(dict(box=local,status="not_found" if b is None else "ok",
                        ledger_id=20+i,digest=sha256(w.name.encode()).hexdigest(),
                        query="fixture",model="model",prompt_sha256="placeholder",
                        cost_cny=.001,elapsed_s=.25))
    return out


def rank(boxes):
    receipts = envelopes(boxes)
    old = consensus.choose([r["box"] for r in receipts])
    return old, rerank(old["box"], old["selected"], receipts)


A = [410,410,570,570]
B = [390,390,610,610]
C = [5,5,105,105]
D = [900,900,970,970]


class Reorder(unittest.TestCase):
    def test_empty_and_singleton(self):
        for boxes in ([None]*6,[None,None,None,A,None,None],[A,None,None,None,None,None]):
            old,new = rank(boxes)
            self.assertEqual(new["box"],old["box"])

    def test_three_direct_full_votes_can_choose_larger_actual_response(self):
        boxes = [A,A,B,[390,390,600,600],None,None]
        old,new = rank(boxes)
        self.assertEqual(old["box"], A)
        self.assertEqual(new["box"], ORIGINAL[2].project(envelopes(boxes)[2]["box"])[0])
        self.assertEqual(len(new["evidence"][new["selected"]]["strong"]),4)
        self.assertEqual(new["change"],"replaced")

    def test_mirrored_arithmetic(self):
        def mirror(b):
            return [1000-b[2],b[1],1000-b[0],b[3]] if b else None
        boxes = [A,A,B,[390,390,600,600],None,None]
        _,left = rank(boxes)
        _,right = rank([mirror(boxes[i]) for i in (0,1,3,2,5,4)])
        for a,b in zip(right["box"],mirror(left["box"])):
            self.assertAlmostEqual(a,b)

    def test_same_area_but_distinct_candidates_keep_old(self):
        old,new = rank([A,A,[390,390,600,600],[380,380,590,590],None,None])
        self.assertEqual(new["change"],"ambiguous")
        self.assertEqual(new["box"],old["box"])

    def test_two_independent_conflicting_groups(self):
        old,new = rank([C,D,C,None,None,D])
        self.assertEqual(new["box"],old["box"])
        x,y = [370,380,450,460],[530,530,612,610]
        old,new = rank([x,y,x,y,x,y])
        self.assertEqual(new["change"],"competing_groups")
        self.assertEqual(new["box"],old["box"])

    def test_a_box_cannot_bridge_neighbours(self):
        x,y = [370,444,495,548],[505,444,630,548]
        bridge = [370,444,630,548]
        old,new = rank([x,x,y,y,bridge,bridge])
        self.assertTrue(new["evidence"]["tile2.json"]["split"])
        self.assertFalse(new["evidence"]["tile3.json"]["eligible"])
        self.assertEqual(old["box"], new["box"])

    def test_truncation_cannot_create_decision(self):
        a = [240,240,800,800]
        parts = [[240,240,656.25,656.25],[343.75,240,800,656.25],
                 [240,343.75,656.25,800],[343.75,343.75,800,800]]
        old,new = rank([a,None]+parts)
        lead = new["evidence"]["detector.json"]
        self.assertEqual(len(lead["weak"]),4)
        self.assertEqual(lead["partial"],.25)
        self.assertFalse(lead["eligible"])
        self.assertEqual(old["box"], new["box"])

    def test_one_response_at_different_windows_is_not_two_votes(self):
        votes = envelopes([A,A,B,B,None,None])
        votes[4] = votes[5].copy()
        self.assertEqual(rerank(A,"detector.json",votes)["change"],"reused_receipt")
        votes[4]["ledger_id"] = 24
        self.assertRaises(ValueError, rerank,A,"detector.json",votes)

    def test_refuse_invented_lead_and_missing_or_bad_source(self):
        votes = envelopes([A,A,B,B,None,None])
        self.assertRaises(ValueError, rerank,B,"detector.json",votes)
        self.assertRaises(ValueError, rerank,A,"detector.json",votes[:5])
        votes[0]["box"] = [0,0,1,float("nan")]
        self.assertRaises(ValueError, rerank,A,"detector.json",votes)

    def test_freeze_and_replay(self):
        with TemporaryDirectory() as tmp:
            sensor = Path(tmp)/"sensor"
            d = sensor/"aabb"
            d.mkdir(parents=True)
            (d/"sensor.json").write_text(json.dumps(dict(query="fixture")))
            for w,r in zip(ORIGINAL,envelopes([A,A,B,B,None,None])):
                (d/w.name).write_text(json.dumps(r))
            base = d/"consensus.json"
            base.write_text(json.dumps(consensus.aggregate(d)))
            pin = sha256((sha256(base.read_bytes()).hexdigest()+"  sensor/aabb/consensus.json\n").encode()).hexdigest()
            self.assertRaises(ValueError,q8.run,sensor,"wrong")
            self.assertFalse((d/"q8.json").exists())
            stats = q8.run(sensor,pin)
            self.assertEqual(stats["method_cny"],.006)
            self.assertEqual(stats["additional_bills"],0)
            self.assertEqual(stats,q8.run(sensor,pin,True))
            (d/"q8.json").write_text("{}")
            self.assertRaises(ValueError,q8.run,sensor,pin,True)
            (d/"tile1.json").write_bytes((d/"tile1.json").read_bytes()+b" ")
            self.assertRaises(ValueError,q8.run,sensor,pin)
