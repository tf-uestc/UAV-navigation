"""Protocols, negative controls, geometry and grouping for retrospective diagnostics."""
import math
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from navigation_core.geometry.projection import unproject
from navigation_core.exploration.routes import KnownRoutes
from tools.experiments.adaptive.round2 import opportunity, rear, stops, summarize, vision, witness


class TestProjection(unittest.TestCase):
    def test_inverse(self):
        k = [64., 0., 63.5, 0., 64., 63.5, 0., 0., 1.]
        for convention in ["range", "planar"]:
            frame = dict(pose=[3,1,-2,.1], depth_type=convention,
                         optical_to_world=[[0,0,1],[-1,0,0],[0,-1,0]])
            p = unproject(frame, k, 17., 82., np.asarray(5.))
            a, b, length, _ = stops.optical(p, frame, k)
            self.assertEqual((a,b), (17,82))
            self.assertAlmostEqual(length, 5.)
            self.assertIsNone(stops.optical(np.array([2,0,0]),frame,k))

    def test_missing_and_border(self):
        d = np.zeros((3,3))
        d.ravel()[:4] = 4.
        d[1,1] = np.nan
        d[1,2] = np.inf
        d[2,2] = 10
        self.assertIsNone(stops.measure(d,1,1,4,10))
        d[1,1] = 4.
        self.assertIsNone(stops.measure(d,0,1,4,10))
        self.assertEqual(stops.measure(d,1,1,4,10)["valid"],5)
        self.assertIsNone(stops.measure(d,1,1,10,10))

    def test_signed_residual(self):
        depth = np.full((4,4), 5.)
        for x, code in [(1.625, "support"),(-1.625,"support"),(-2,"conflict"),(2,"occluded")]:
            self.assertEqual(stops.measure(depth,2,2,5+x,10)["code"],code)

    def test_angle_and_iou(self):
        self.assertAlmostEqual(stops.bearing_change(np.zeros(3),[0,1,0],[1,0,0]),90.)
        self.assertEqual(stops.intersect([0,0,2,2],[1,1,2,2]),.25)
        self.assertEqual(stops.intersect([0,0,2,2],[2,2,3,3]),0.)

    def test_prior_only(self):
        folders = [Path("step-%03d" % i) for i in range(8)]
        t = dict(x=1,y=0,z=0,observer=[0,0,0])
        with patch.object(stops, "read", return_value=dict(origin=[0,0,0],target=t)), patch.object(
                stops,"visible",return_value=None):
            rows = list(stops.historical(folders,t,[0,0,0]))
        self.assertEqual([r["step"] for r in rows],[p.name for p in folders[-4:]])
        self.assertTrue(all(r["matched"] and not r["independent"] for r in rows))


class TestRear(unittest.TestCase):
    def test_exclude_current_fifth_and_labels(self):
        f = [dict(id="view%d"%i, stamp=i) for i in range(4)]
        v = dict(frames=f+[None], K=[1], max_depth=10, task="forbidden")
        cap = [dict(view=r["id"],body=[1,2,3,4],stamp=r["stamp"],action_index=42) for r in f]
        with patch.object(rear, "read", side_effect=[v,dict(captures=cap+[None])]):
            data, idx = rear.inputs(Path(),4)
        self.assertEqual(idx,42)
        self.assertEqual(data,dict(origin=[1,2,3,4], K=[1], max_depth=10, frames=f))

    def test_reject_incomplete_turn(self):
        with patch.object(rear,"read",return_value=[None]+[dict(action="rotl")]*5+[dict(action="rotr")]):
            with self.assertRaisesRegex(ValueError,"turn commands"):
                rear.controls(Path("episode/step"), [0]*4,[0,0,0,math.pi/2],0,6)

    def test_bound_never_grants_motion(self):
        g = KnownRoutes.__new__(KnownRoutes)
        g.res, g.mid, g.origin = .5, 100, np.zeros(2)
        g.free = np.zeros((201,201),bool)
        g.clear = np.full_like(g.free,4.,dtype=float)
        o = [0,0,0,.7]
        r = opportunity.conditions(g,o,1)
        self.assertEqual((r["possible"],r["affordable"]),(24,0))
        self.assertFalse(g.free.any())
        g.clear[100,100] = 1.99
        self.assertEqual(opportunity.conditions(g,o,30)["reason"],"origin")
        g.clear[:,:] = 3.
        self.assertEqual(opportunity.conditions(g,o,30)["reason"],"endpoints")
        g.clear[:,:] = 4.
        g.clear[97:104,97:104] = 1.
        g.clear[100,100] = 4.
        self.assertEqual(opportunity.conditions(g,o,30)["reason"],"segment")

    def test_weight_one_per_task(self):
        data = [dict(key="1",x=0)]*20+[dict(key="2",x=1)]
        r = summarize.cluster(data, lambda d:d["x"])
        self.assertEqual((r["n"],r["tasks"],r["estimate"]),(21,2,.5))
        self.assertEqual(r, summarize.cluster(data[::-1],lambda d:d["x"]))
        self.assertIsNone(summarize.cluster([],lambda d:1)["estimate"])


class TestIndependentViews(unittest.TestCase):
    def test_distance_filter(self):
        plans = [dict(group="A4", history=[[0,0,0]]), dict(group="D4", history=[[1,0,0]])]
        self.assertEqual(witness.permitted("D4", [1.5,0,0], plans).tolist(), [True,False])
        self.assertFalse(witness.permitted("A4", [1.5,0,0], plans).any())

    def test_first_segment_and_turn(self):
        p = witness.path_points([[0,0,1],[5,0,1],[5,-5,1]])
        self.assertEqual(p.shape, (20,3))
        self.assertEqual(p[0].tolist(), [.5,0,1])
        self.assertEqual(p[10].tolist(), [5,-.5,1])
        self.assertEqual(p[-1].tolist(), [5,-5,1])

    def test_invalid_and_occluded(self):
        frame = dict(id="view0", pose=[0,0,0,0], depth_type="range", optical_to_world=np.eye(3))
        with tempfile.TemporaryDirectory() as tmp:
            np.savez(Path(tmp)/"view0.npz", depth=np.full((5,5),4.))
            points = np.array([[0,0,-3],[0,0,4],[0,0,3],[0,0,5],[0,0,41],[20,0,3]])
            ids, residual = witness.residuals(points, frame,[4,0,2,0,4,2],100,Path(tmp))
            self.assertEqual(ids.tolist(),[1,2,3])
            self.assertEqual(residual.tolist(),[0.,1.,-1.])


class TestOfflineStimuli(unittest.TestCase):
    def test_balanced_and_shifted(self):
        cases = [dict(key=i,box=[450,280,510,360]) for i in range(14)]
        jobs = list(vision.schedule(cases))
        self.assertEqual(len(jobs),112)
        self.assertEqual(jobs,list(vision.schedule(cases[::-1])))
        self.assertEqual(sum(r["control"] for _,r in jobs),28)
        self.assertEqual(sum(r["arm"]=="F" for _,r in jobs[::2]),28)
        self.assertTrue(all(stops.intersect(r["box"],i["box"])==0 for i,r in jobs if r["control"]))

    def test_edge_crops(self):
        for box in [[0,0,2,2],[1,1,999,999],[950,880,1000,1000]]:
            buf = np.zeros((512,512,3),np.uint8)
            self.assertEqual(vision.crop(buf,box).shape,buf.shape)
        self.assertEqual(vision.parse('{"answer":"yes"}'),"yes")
        self.assertEqual(vision.parse('{"answer":"yes","other":1}'),"invalid")

    def test_input_cannot_escape(self):
        with tempfile.TemporaryDirectory() as folder:
            with self.assertRaises(ValueError):
                vision.stimulus(dict(folder="..",step="x",file="x"),Path(folder))


if __name__ == "__main__":
    unittest.main()
