"""Geometry-only tests of the independent dense fallback."""
from dataclasses import replace
import unittest
import numpy as np

from navigation_core.outdoor import dense
from navigation_core.outdoor.contracts import CameraModel, TargetView, Cloud, Estimate
from navigation_core.outdoor._ranging_geometry import reject


def example(d=16,blank=False):
    # Shared static plane with known discrete disparity from the two baselines.
    pat=np.random.RandomState(7).randint(0,255,(192,320,3),dtype=np.uint8)
    if blank:
        pat[:]=127
    k=np.array([[160.,0.,159.5],[0.,160.,95.5],[0.,0.,1.]])
    c=CameraModel(1_000_000_000,320,192,k,np.zeros(3),np.eye(3),"forward")
    views=[(replace(c,origin=np.array([s*.6,0.,0.]),stamp_ns=c.stamp_ns+1),
             np.roll(pat,-s*d,axis=1)) for s in (-1,1)]
    return TargetView(c,(380,330,620,670),()),pat,views


class DenseTests(unittest.TestCase):
    def test_plane_missing_lidar(self):
        for d in (5,16,59):
            view,image,sides=example(d)
            value=dense.complete(view,image,sides,reject("empty"))
            self.assertEqual(value.source,"rgb_sgbm")
            self.assertGreater(value.support,8)
            self.assertAlmostEqual(value.range_m(view.camera),96/d,delta=.09)

    def test_dense_verified_lidar(self):
        view,image,sides=example()
        p=np.array([[x,y,6.] for x in (-.20,.18) for y in (-.12,.08)])
        view=replace(view,scans=(Cloud(view.camera.stamp_ns-1,p,np.zeros(3)),))
        val=dense.complete(view,image,sides,reject("ambiguous"))
        self.assertEqual(val.source,"lidar")
        self.assertIn(val.surface_enu,[tuple(map(float,x)) for x in view.scans[0].points_enu])

    def test_measured_obstruction(self):
        view,image,sides=example()
        view=replace(view,scans=(Cloud(view.camera.stamp_ns-1,np.array([[0.,0.,1.]]),np.zeros(3)),))
        self.assertIsNone(dense.complete(view,image,sides,reject("empty")).surface_enu)

    def test_only_current_return_selected(self):
        view,image,sides=example()
        p=np.array([[x,y,6.] for x in (-.20,0.) for y in (-.12,0.)])
        fresh=Cloud(view.camera.stamp_ns-1,np.array([[.31,.02,6.]]),np.zeros(3))
        view=replace(view,scans=(Cloud(view.camera.stamp_ns-180000000,p,np.zeros(3)),fresh))
        val=dense.complete(view,image,sides,reject("ambiguous"))
        self.assertEqual(val.source,"lidar")
        self.assertEqual(val.surface_enu,tuple(map(float,fresh.points_enu[0])))

    def test_one_sided_occlusion(self):
        for radius in (4,8,12,17,23):
            view,image,sides=example()
            sides[0][1][96-radius:97+radius,176-radius:177+radius]=0
            val=dense.complete(view,image,sides,reject("missing"))
            if val.surface_enu is None:
                continue
            uv,_=view.camera.project(val.surface_enu)
            u,v=np.rint(uv).astype(int)
            _,joint,texture=dense._depths(view.camera,image,sides)
            self.assertTrue(joint[v,u] and texture[v,u])
            self.assertGreaterEqual((joint & texture)[v-1:v+2,u-1:u+2].sum(),5)

    def test_never_replaces_baseline(self):
        b=Estimate((1.,2.,3.),None,"lidar",.8,16)
        self.assertIs(dense.complete(None,None,None,b),b)

    def test_unverifiable_geometry(self):
        view,image,sides=example()
        for wrong in (sides[:1],sides*2,sides[:1]*2,[
                (replace(sides[0][0],origin=np.array([-.6,.22,0.])),sides[0][1]),sides[1]]):
            self.assertIsNone(dense.complete(view,image,wrong,reject("empty")).surface_enu)
        view,image,sides=example(blank=True)
        self.assertIsNone(dense.complete(view,image,sides,reject("empty")).surface_enu)

    def test_opposing_disparities(self):
        view,image,sides=example()
        self.assertIsNone(dense.complete(view,image,[sides[0],example(27)[2][1]],reject("empty")).surface_enu)
