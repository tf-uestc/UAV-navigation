"""Geometry and causal inputs of the CPU-only closed-loop harness."""
import math
from pathlib import Path
import tempfile
import unittest

import numpy as np

from adapters.airsim.preview import preview
from navigation_core.exploration.grid import rasterize
from tools.experiments.adaptive.round2 import synthetic as sim


class TestPlanar(unittest.TestCase):
    def setUp(self):
        self.wall = np.array([[2.,-1.,4.,1.]])
        self.pos = [0.,0.,10.,0.]

    def test_slab_parallel(self):
        d = sim.hit(self.wall,self.pos,np.array([[1.,0.],[-1.,0.],[0.,1.]]))
        self.assertEqual(d[0],2.)
        self.assertTrue(np.isinf(d[1:]).all())
        d = sim.hit(self.wall,[3.,-2.],np.array([[0.,1.]]),.5)
        self.assertEqual(d[0],.5)

    def test_controller_preview_equivalence(self):
        boxes,yaw,_ = sim.scene(123,"aisles")
        p = self.pos[:3]+[yaw]
        for goal in ([0.,5.],[0.,-5.],[5.,0.],[-5.,0.]):
            seq, nominal = preview(p,[goal])
            q,n,_,_,contact = sim.motion(p,seq,None,boxes)
            if not contact:
                np.testing.assert_allclose(nominal[-1][:3],q[:3],atol=1e-8)
                self.assertAlmostEqual(math.remainder(q[3]-nominal[-1][3],2*math.pi),0.)
                self.assertEqual(n,len(seq))

    def test_rear_invisible_until_rotated(self):
        points = np.array([[-10.,0.],[3.,0.],[1.,0.],[36.,20.]])
        test = sim.visible(self.wall,self.pos,points)
        self.assertEqual(test.tolist(),[False,False,True,False])
        q,n,m,near,contact = sim.motion(self.pos,["rotl"]*6,(.1,.07),self.wall)
        self.assertEqual((n,m,near,contact),(6,0,False,False))
        self.assertTrue(sim.visible(self.wall,q,points)[0])

    def test_collision_between_endpoints(self):
        q,n,m,near,contact = sim.motion(self.pos,["forward"],None,self.wall)
        self.assertTrue(near and contact)
        self.assertEqual((n,m),(1,0))
        self.assertEqual(q,self.pos)

    def test_one_disturbance_per_plan(self):
        wall = self.wall+20
        q,_,_,_,_ = sim.motion(self.pos,["forward"]*2,(math.pi/2,.1),wall)
        self.assertAlmostEqual(q[0],10*math.cos(.1))
        self.assertAlmostEqual(q[1],10*math.sin(.1)+.4)
        self.assertAlmostEqual(q[3],.1)

    def test_no_rear_leakage(self):
        with tempfile.TemporaryDirectory() as root:
            f = Path(root)/"obs"
            sim.sensor(self.wall,self.pos,f)
            free,wall = rasterize([f],self.pos,False,mark_origin=False)
            self.assertTrue(wall[100,104])
            self.assertFalse(free[100,90])
            self.assertFalse(free[100,110])

    def test_reproducible_seeds(self):
        for family in sim.FAMILIES:
            a = sim.scene(1,family)
            b = sim.scene(1,family)
            self.assertTrue(np.array_equal(a[0],b[0]))
            self.assertEqual(a[1:],b[1:])
            self.assertTrue((a[0][:,2:]>a[0][:,:2]).all())
            self.assertTrue(len(sim.ground(a[0]))>500)


if __name__ == "__main__":
    unittest.main()
