import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from navigation_core.outdoor.contracts import CameraModel,Cloud
from navigation_core.outdoor.ranging import estimate
from tools.outdoor.infer import infer,laser_with_depth
from tools.outdoor.judge import score,metrics,best_laser,classification
from tools.outdoor.sensors import K512,view_for,near_view

T=1798639100000000000


def camera():
    return CameraModel(T,512,512,K512,[0.,0.,0.],np.eye(3),"x")


class R7Integration(unittest.TestCase):
    def test_dont_duplicate_depth(self):
        cam=camera()
        v=view_for(cam,(),[494,494,506,506])
        d=np.ones((256,256),np.float32)*10.
        d[127:129,127:129]=1.2
        no=laser_with_depth(v,"R3",d,T)
        self.assertIsNone(no.surface_enu)
        yes=laser_with_depth(view_for(cam,(),[200,200,800,800]),"R3",np.ones_like(d),T)
        self.assertEqual(yes.source,"near_depth")
        self.assertIsNone(laser_with_depth(view_for(cam,(),[200,200,800,800]),"R3",np.ones_like(d),T+20_000_001).surface_enu)

    def test_missing_or_broken_depth(self):
        cloud=Cloud(T,np.array([[0.,0.,12.]]),[0.,0.,0.])
        with tempfile.TemporaryDirectory() as name:
            d=Path(name)
            (d/"sensor.json").write_text(json.dumps(dict(camera=0,query="q",time_ns=T,first_ns=T-1,
                                                        last_ns=T+1,depth_ns=T)))
            data=dict(query="q",box=[300,300,700,700],ledger_id=1,elapsed_s=0.,cost_cny=.1,
                      digest="d",status="ok")
            (d/"detector.json").write_text(json.dumps(data))
            with patch("tools.outdoor.infer.read_observation",return_value=(camera(),(cloud,))):
                for bad in [None,b"broken"]:
                    if bad:
                        (d/"depth.npz").write_bytes(bad)
                    rows=infer(d,["R0","R1","R7"],"R1",True)
                    self.assertIsNone(rows[0]["range_m"])
                    for r in rows[1:]:
                        self.assertEqual(r["range_m"],12.)
                    self.assertTrue(all(not c["changed_vs_laser"] for c in rows[-1]["controls"].values()))
                with patch("tools.outdoor.infer.native_depth",side_effect=AssertionError("unexpected read")):
                    self.assertEqual(infer(d,["R7"],"R1")[0]["range_m"],12.)


class Score(unittest.TestCase):
    def setUp(self):
        self.gt=dict(camera_enu=[0.,0.,0.],axes_enu=np.eye(3).tolist(),mask_repeat_pixels=100,ref_uv=[256,256],
                     surface_m=12.,ref_slant_m=12.,anchor=[0,0,-12],reference_verified=True,
                     tight_px=[251,251,261,261],measurable_surface=True)
        self.mask=np.zeros((512,512),np.uint8)
        self.mask[251:261,251:261]=1
        self.row=dict(id="q",group="D",object=4,condition=2,channel=0,planned_negative=False,intended_range=12)
        self.m=dict(mode="R1",surface_enu=[0.,0.,12.],box=[490,490,510,510],range_m=12.)

    def test_keep_wrong_associations_misses_and_outliers(self):
        extra=[{},dict(box=None,range_m=None,surface_enu=None),dict(range_m=None,surface_enu=None),
               dict(box=[250,250,950,950]),dict(range_m=45.,surface_enu=[0.,0.,45.])]
        rec=metrics([score(dict(self.row,id=str(n)),self.gt,self.mask,dict(self.m,**s)) for n,s in enumerate(extra)])
        self.assertEqual((rec["N"],rec["matched"],rec["M"],rec["hit05"],rec["wrong_outputs"]),(5,3,2,1,1))
        self.assertEqual(rec["mae"],16.5)

    def test_boundaries_and_isolation(self):
        for n,k in [(0,"absent"),(1,"weak"),(63,"weak"),(64,"observable")]:
            self.assertEqual(classification(dict(self.gt,mask_repeat_pixels=n)),k)
        self.assertEqual(classification(dict(self.gt,surface_m=20.)),"observable")
        self.assertEqual(classification(dict(self.gt,surface_m=20.001)),"far")
        self.assertEqual(classification(dict(self.gt,reference_verified=False)),"unverified")
        with self.assertRaises(ValueError):
            best_laser([dict(group="H")])

    def test_missed_second_look_cannot_reduce_denominator(self):
        v=score(self.row,{},None,dict(mode="R6"),original={"class":"observable","reference_m":12.})
        self.assertEqual(metrics([v])["N"],1)
        self.assertEqual(metrics([v])["M"],0)
