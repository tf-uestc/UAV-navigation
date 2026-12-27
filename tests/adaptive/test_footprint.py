"""The endpoint check is only a veto, including for missing cells at corners."""
import unittest

import numpy as np

from adapters.airsim.preview import preview
from navigation_core.exploration.adaptive import abstention
from navigation_core.exploration.footprint import FootprintRecovery,landing_support
from navigation_core.exploration.routes import KnownRoutes


class TestLandings(unittest.TestCase):
    def setUp(self):
        g = KnownRoutes.__new__(KnownRoutes)
        g.mid,g.res,g.origin = 30,.5,np.zeros(2)
        g.seen = np.ones((61,61),bool)
        g.free = g.seen.copy()
        g.wall = ~g.free
        g.clear = np.full_like(g.free,10.,dtype=float)
        self.g = g
        self.p = [0.,0.,10.,0.]
        self.c,self.poses = preview(self.p,[[10.,0.]])

    def test_both_strides(self):
        self.assertEqual(landing_support(self.g,self.c,self.poses),[0,0])
        self.g.seen[29,41]=False
        self.g.wall[31,49]=True
        self.assertEqual(landing_support(self.g,self.c,self.poses),[1,1])

    def test_edge(self):
        c,p=preview(self.p,[[15.,0.]])
        self.assertEqual(landing_support(self.g,c,p),[0,0,9])
        with self.assertRaises(ValueError):
            landing_support(self.g,[],p)

    def test_veto(self):
        self.g.seen[31,51]=False
        agent=FootprintRecovery(preview)
        sites=[dict(x=10.,y=0.,id="A"),dict(x=0.,y=5.,id="B")]
        result=agent.plan(self.p,self.g,sites,*abstention(),60,30)
        self.assertEqual(result["candidates"][0]["reason"],"unsupported_landing")
        self.assertEqual(result["action"]["site"],"B")
        self.assertEqual(agent.vetoes,1)

    def test_no_positive_override(self):
        self.g.free[:]=False
        self.g.wall[:]=True
        r=FootprintRecovery(preview).plan(self.p,self.g,[],*abstention(),60,30)
        self.assertEqual(r["action"]["kind"],"look")
        self.assertFalse(any(c["feasible"] for c in r["candidates"]))


if __name__=="__main__":
    unittest.main()
