import unittest
from adapters.airsim.rolling import terminal_action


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
