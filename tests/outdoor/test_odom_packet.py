import math
import unittest
from types import SimpleNamespace as N
from adapters.airsim.ego import OutdoorSamples


def packet(stamp=100,p=2.,w=.1,c=0.):
    point=lambda x:N(x=x,y=0.,z=0.)
    return N(header=N(stamp=N(to_nsec=lambda:stamp)),
             pose=N(pose=N(position=point(p),orientation=N(x=0.,y=0.,z=0.,w=1.)),covariance=[c]*36),
             twist=N(twist=N(linear=point(1.),angular=point(w)),covariance=[0.]*36))


class Replays(unittest.TestCase):
    def test_suppress_only_an_unchanged_fresh_packet(self):
        gate=OutdoorSamples()
        center=object()
        records=[]
        def keep(item=packet(),now=104,wall=112,origin=center):
            return not gate.duplicate(item,origin,now,wall,lambda _,**x:records.append(x))
        self.assertTrue(keep())
        gate.sent(packet(),center,110)
        self.assertFalse(keep())
        self.assertTrue(records[-1]["coalesced"])
        self.assertTrue(keep(packet(p=2.0000000001)))
        self.assertTrue(keep(packet(w=.101)))
        self.assertTrue(keep(packet(c=.1)))
        self.assertTrue(keep(packet(p=math.nan)))
        self.assertTrue(keep(packet(101)))
        self.assertTrue(keep(packet(99)))
        self.assertTrue(keep(now=99))
        self.assertTrue(keep(now=250000100))
        self.assertTrue(keep(wall=250000110))
        self.assertTrue(keep(origin=object()))
        self.assertEqual(gate.last[2],110)
