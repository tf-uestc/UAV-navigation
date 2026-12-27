"""Full and bounded search must select exactly the same commanded route."""
import unittest
from unittest.mock import patch

import numpy as np

from adapters.airsim.preview import preview
from navigation_core.exploration.adaptive import abstention
from navigation_core.exploration.bounded import BoundedRecovery
from navigation_core.exploration.robust import RobustRecovery
from navigation_core.exploration.routes import KnownRoutes


def grid():
    g = KnownRoutes.__new__(KnownRoutes)
    g.mid,g.res,g.origin = 50,.5,np.zeros(2)
    g.free = np.ones((101,101),bool)
    g.seen = g.free.copy()
    g.wall = ~g.free
    g.clear = np.full((101,101),9.)
    return g


class TestBound(unittest.TestCase):
    def call(self, method, g, constrained):
        sites = [dict(id="A",x=10.,y=0.),dict(id="B",x=0.,y=10.),dict(id="C",x=-10.,y=0.)]
        return method(preview,guarded=constrained).plan([0.,0.,10.,0.],g,sites,*abstention(),100,28)

    def test_perfect_baseline(self):
        for b in (False,True):
            x = self.call(BoundedRecovery,grid(),b)["robust"]
            self.assertTrue(x["candidates"][x["selected"]]["original"])
            self.assertEqual(sum(c["checked"] for c in x["candidates"]),16)
            self.assertTrue(any(c["passing"] is None for c in x["candidates"]))

    def test_zero_still_wins_exact_tie(self):
        with patch("navigation_core.exploration.bounded.check_segments",return_value=(False,"unknown",0.)):
            x = self.call(BoundedRecovery,grid(),False)["robust"]
            self.assertTrue(x["candidates"][x["selected"]]["original"])
            self.assertEqual(x["candidates"][x["selected"]]["passing"],0)

    def test_mixed_and_obstructed(self):
        for step in [4,9,13,18]:
            g = grid()
            g.wall[49,50+step] = True
            g.free[49,50+step] = False
            g.seen[51,50-step:] = False
            g.free &= g.seen
            for flag in (False,True):
                a = self.call(RobustRecovery,g,flag)
                b = self.call(BoundedRecovery,g,flag)
                self.assertEqual(a["action"],b["action"])
                self.assertEqual(a["events"],b["events"])
                i = a["robust"]["selected"]
                self.assertEqual(i,b["robust"]["selected"])
                for ref,fast in zip(a["robust"]["candidates"],b["robust"]["candidates"]):
                    self.assertLessEqual(ref["passing"],fast["upper"])
                    if fast["passing"] is not None:
                        self.assertEqual(ref["passing"],fast["passing"])


if __name__ == "__main__":
    unittest.main()
