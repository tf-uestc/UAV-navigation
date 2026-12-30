from hashlib import sha256
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
from tools.outdoor.native_consensus import checked_inputs
from tools.outdoor.consensus import choose
from tools.outdoor.native_consensus import NATIVE,select


class NativeConsensus(unittest.TestCase):
    def test_expected_q2_and_q4_streams_and_receipts_required(self):
        h=lambda data:sha256(data).hexdigest()
        with tempfile.TemporaryDirectory() as t, \
                patch("tools.outdoor.highres_fixture.rig_plan",return_value=[{"sensor_id":"a"}]), \
                patch("tools.outdoor.highres_fixture._plan",return_value=b"plan"):
            root=Path(t)/"sensor"
            aux=Path(t)/"aux"
            (root/"a").mkdir(parents=True)
            aux.mkdir()
            (root/"a"/"consensus.json").write_bytes(b"q2")
            (root/"a"/"q4.json").write_bytes(b"q4")
            reg=json.dumps(dict(schema="native-registration-v1",plan_sha=h(b"plan"),capture_sha="trial",
                                aligned=[],rejected=["a"])).encode()
            (aux/"eligibility.json").write_bytes(reg)
            report=dict(assigned=1,full_pixels=True,pilot=0,capture_sha="trial",plan_sha=h(b"plan"),
                        eligibility_sha=h(reg),detector=dict(ledger_verified=True,registered=0,
                        pixel_replays=0,outcomes=1,q4_stream_sha=h(b"q4")))
            raw=json.dumps(report).encode()
            review=Path(t)/"audit.json"
            review.write_bytes(raw)
            ck=h((h(b"q2")+"  sensor/a/consensus.json\n").encode())
            def check():
                return checked_inputs(root,aux,review,audit_sha=h(raw),consensus_sha=ck)
            self.assertEqual(check()[1],{"a"})
            for path in (review,aux/"eligibility.json",root/"a"/"q4.json",root/"a"/"consensus.json"):
                old=path.read_bytes()
                path.write_bytes(old+b" ")
                with self.assertRaises(ValueError):
                    check()
                path.write_bytes(old)

    def test_no_native_keeps_q2(self):
        boxes=[[50,60,300,400],[400,200,650,300],None,None,None,None]
        for k,v in choose(boxes).items():
            self.assertEqual(select(boxes,None)[k],v)

    def test_never_promote_a_lone_native_or_cut_crop(self):
        values=[None]*6
        b=[100,100,300,300]
        self.assertIsNone(select(values,b)["box"])
        values[2]=[500,400,1000,800]
        self.assertIsNone(select(values,[328,263,656,525])["box"])

    def test_native_can_confirm_a_real_tile(self):
        boxes=[None,None,[160,160,320,320],None,None,None]
        chosen=select(boxes,[105,105,210,210])
        self.assertEqual(chosen["box"],[105,105,210,210])
        self.assertEqual(chosen["support"],["tile0.json",NATIVE])

    def test_central_tie_and_opposed_strong_group(self):
        b=[100,100,200,200]
        a=[700,700,900,900]
        q=select([None,b,None,None,None,None],b)
        self.assertEqual(q["selected"],"scale2.json")
        strong=select([a,a,[153,153,305,305],None,None,[543,543,848,848]],b)
        self.assertEqual(strong["box"],a)

    def test_uncalibrated_boxes_rejected(self):
        for invalid in ([1,50,-2,0],[0,1,800,float("nan")],[True,1,40,80],["1",0,1,2]):
            with self.assertRaises(ValueError):
                select([None]*6,invalid)
