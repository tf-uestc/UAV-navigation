import math
import unittest

from adapters.airsim.rolling import approach_cap, terminal_action


class TerminalGuard(unittest.TestCase):
    def test_only_track_approved_approach(self):
        self.assertEqual(terminal_action(.166,.44,.435,1.24,.005,.045),"track_terminal")
        self.assertEqual(terminal_action(.135,.28,.271,.9,.016,.055),"track_terminal")

    def test_fallback_at_boundary_or_when_authority_is_short(self):
        for i,x in ((0,.1),(0,.181),(1,.501),(1,.04),(2,-.01),(2,.1),
                    (3,.75),(4,.04),(5,.161),(5,float("nan"))):
            sample=[.168,.44,.435,1.24,.005,.045]
            sample[i]=x
            self.assertNotEqual(terminal_action(*sample),"track_terminal")


class ApproachCap(unittest.TestCase):
    def test_lagged_px4_does_not_loosen_entry_gate(self):
        cap = approach_cap([.52,0,0], [.602,0,0], [.484,0,0], 1.65, 0., .05)
        self.assertLess(cap["limit_mps"], .41)
        self.assertGreater(cap["limit_mps"], .38)
        self.assertEqual(terminal_action(.179801, .51596, .51468, 1.0747, 0., .0471),
                         "velocity_margin")

    def test_monotone_no_acceleration_or_direction_change(self):
        prev = 0.
        for cm in range(11, 201):
            v = [.36,.48,0]
            cap = approach_cap([.006*cm,.008*cm,0], v, v, 1., .03, .16)
            norm = .60 if cap is None else cap["limit_mps"]
            self.assertLessEqual(prev, norm)
            self.assertLessEqual(norm, .60)
            self.assertGreaterEqual(norm, .18999)
            if cap is not None:
                self.assertAlmostEqual(math.hypot(*v)*cap["scale"], norm)
            prev = norm
        self.assertEqual(prev, .60)

    def test_outside_domain_never_adjust(self):
        for i,x in ((0,[.10,0,0]), (0,[1.3,0,0]), (1,[.04,0,0]), (1,[-.4,0,0]),
                    (1,[.1,.35,0]), (1,[float("nan"),0,0]), (2,[.1,0,0]),
                    (2,[-.58,0,0]), (2,[.2,0,.5]), (3,.75), (3,float("inf")),
                    (4,.031), (4,-.01), (5,.161)):
            args = [[.42,0,0],[.55,0,0],[.54,0,0],1.5,.003,.02]
            self.assertIsNotNone(approach_cap(*args))
            args[i] = x
            self.assertIsNone(approach_cap(*args), (i,x))
