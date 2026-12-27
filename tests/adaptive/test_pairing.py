"""Invariants for paired diagnostics, declaration of missing data and exact design checks."""
import math
import unittest

import numpy as np

from tools.experiments.adaptive.round2 import power, summarize, guard


class TestPlanning(unittest.TestCase):
    def test_binomial_oracle(self):
        for n in (0,1,10,51):
            for p in (0.,.17,.5,.85,1.):
                exact = [math.comb(n,k)*p**k*(1-p)**(n-k) for k in range(n+1)]
                np.testing.assert_allclose(power.binomial(n,p),exact,rtol=1e-12)

    def test_rejection_region(self):
        pairs = list(power.tests(51))
        self.assertEqual(len(pairs),1378)
        for r in pairs:
            k=r["wins"]+r["losses"]
            self.assertEqual(r["reject"], min(r["wins"],r["losses"])<=power.critical(k))
        for losses,minimum in [(0,6),(1,8),(2,10),(3,12)]:
            self.assertEqual(min(r["wins"] for r in pairs if r["losses"]==losses and r["reject"]),minimum)

    def test_no_reverse_effect(self):
        prob = sum(mass*power.conditional(i,power.critical(i),1.)
                   for i,mass in enumerate(power.binomial(51,.1)))
        self.assertAlmostEqual(prob,1-sum(power.binomial(51,.1)[:6]))

    def test_missing_distance_ignored(self):
        rows = [dict(key="0",base_margin=1.e38,margin=1.e38),dict(key="1",base_margin=4.,margin=5.)]
        cleaned = list(guard.clean(rows))
        self.assertIsNone(cleaned[0]["base_margin"])
        self.assertIsNone(cleaned[0]["margin"])
        self.assertEqual(summarize.cluster(cleaned,lambda r:r["margin"])["estimate"],5.)
        self.assertGreater(rows[0]["margin"],1.e30)


if __name__=="__main__":
    unittest.main()
