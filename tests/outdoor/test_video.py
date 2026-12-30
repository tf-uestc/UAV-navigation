"""Recognition may propose a standoff only from registered, causal sensor data."""
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
import tempfile
import unittest
import numpy as np

from adapters.airsim.geometry import Registration
from navigation_core.outdoor.contracts import Estimate
from tools.outdoor.video import assemble,observation,Demo


class Demonstration(unittest.TestCase):
    def setUp(self):
        self.s=SimpleNamespace(stamp=990,sim_stamp=990,attitude=np.eye(3),body=np.array([1.,2.,3.]),
                               points=np.array([[7.,2.,-1.],[10.,1.,-3.],[3.,4.,5.]]))
        self.p=(np.array([1.,2.,3.]),np.eye(3))
        self.reg=Registration(np.zeros(3),0.,np.array([10.,20.,4.]),np.pi/2)
        self.cam,self.cloud,self.meta=assemble(self.reg,self.p,[self.s],.39,1000)
        self.result=Estimate((8.,31.,6.),None,"lidar",.67,8)

    def test_actual_mount_distinct_from_eye(self):
        np.testing.assert_allclose(self.cloud[0].origin,[8.,21.,7.39])
        np.testing.assert_allclose(self.cam.origin,[8.,22.,7.])
        np.testing.assert_allclose(self.cloud[0].points_enu[0],[6.,28.,6.39])
        np.testing.assert_allclose(observation(self.cam,self.meta["body"],self.result),[8.,27.,7.])

    def test_no_goal_without_supported_measurement(self):
        for args in (dict(source="near_depth"),dict(confidence=.2),dict(support=1),
                     dict(surface_enu=(8.,24.,6.)),dict(surface_enu=(8.,19.,7.)),
                     dict(surface_enu=(8.,43.,7.)),dict(surface_enu=None,reason="unknown")):
            with self.assertRaises(ValueError):
                observation(self.cam,self.meta["body"],replace(self.result,**args))
        for t in (950,200001001):
            with self.assertRaises(ValueError):
                assemble(self.reg,self.p,[self.s],.39,t)
        self.s.sim_stamp+=10
        with self.assertRaises(ValueError):
            assemble(self.reg,self.p,[self.s],.39,1000)

    def test_reject_scripted_approach(self):
        with tempfile.TemporaryDirectory() as d:
            with self.assertRaises(ValueError):
                Demo(dict(kind="video",split="D",query="cart",vertices=[[5.,0.,3.]]),Path(d),None)
