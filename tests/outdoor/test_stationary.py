import math
import unittest

from adapters.airsim.motion import observe_settling

STILL = (0., 0., 1., math.pi-.01)
BASE = 1_700_000_000_000_000_000


def record(samples, i, pose=STILL):
    return observe_settling(samples, BASE+i*50_000_000, pose)


class StationaryChecks(unittest.TestCase):
    def test_measured_time_and_yaw_wrap(self):
        rows=[]
        for i in range(180):
            self.assertIsNone(record(rows, i))
        result=record(rows, 180, (0.,0.,1.,-math.pi+.01))
        self.assertEqual(result["last_ns"]-result["window_ns"],1_500_000_000)
        self.assertAlmostEqual(result["max_yaw_rad"],.02)
        self.assertEqual(result["distinct"],31)

    def test_reset_waits_for_full_window(self):
        rows=[]
        for i in range(180):
            record(rows,i)
        for i in range(180,210):
            self.assertIsNone(record(rows,i,(0.,0.,.76,STILL[3])))
        self.assertIsNotNone(record(rows,210,(0.,0.,.76,STILL[3])))

    def test_gap_and_sparse_records(self):
        rows=[]
        for i in list(range(160))+list(range(170,185)):
            self.assertIsNone(record(rows,i))
        rows=[]
        for i in range(46):
            record(rows,4*i)
        self.assertIsNone(record(rows,184,(0.,0.,1.,0.)))

    def test_no_fabricated_samples(self):
        rows=[]
        record(rows,5)
        self.assertIsNone(record(rows,5))
        self.assertEqual(len(rows),1)
        for when,p in [(4,STILL),(5,[1.]*4),(6,[math.nan]*4)]:
            with self.assertRaises(RuntimeError):
                record(rows,when,p)
