import unittest
from adapters.airsim.rolling import tracking_limit, tracking_timeout


class TrackingClocks(unittest.TestCase):
    def test_independent_guard_boundaries(self):
        base=1798649000123456789
        limit=tracking_limit(20.)
        self.assertEqual(limit,120_000_000_000)
        self.assertEqual(tracking_limit(.8),32_000_000_000)
        with self.assertRaises(ValueError):
            tracking_limit(float("nan"))
        def check(sim=limit,wall=180_000_000_000,stall=12_000_000_000,previous=0):
            return tracking_timeout(base+sim,base+previous,base,limit,wall,stall)
        self.assertIsNone(check())
        self.assertIsNone(check(sim=69_904_491_000,wall=120_084_789_000))
        self.assertEqual(check(sim=limit+1),"tracking_sim_timeout")
        self.assertEqual(check(wall=180_000_000_001),"tracking_wall_timeout")
        self.assertEqual(check(stall=12_000_000_001,sim=0),"no_progress_timeout")
        self.assertEqual(check(previous=limit+1),"rolling_clock_reset")
        self.assertEqual(check(stall=-1),"monotonic_reset")
