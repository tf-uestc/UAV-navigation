"""Map perturbations and the offline-only training/evaluation separation."""
import copy
import unittest
from unittest.mock import patch

import numpy as np

from adapters.airsim.preview import preview
from navigation_core.exploration.adaptive import Adaptive, abstention
from navigation_core.exploration.robust import RobustRecovery, planar, perturbations
from navigation_core.exploration.routes import KnownRoutes
from run import parser, make_plan


def world():
    grid = KnownRoutes.__new__(KnownRoutes)
    grid.origin = np.zeros(2)
    grid.mid, grid.res = 50, .5
    grid.seen = np.ones((101,101),bool)
    grid.free = grid.seen.copy()
    grid.wall = ~grid.free
    grid.clear = np.full(grid.free.shape, 8.)
    return grid


ORIGIN = [0.,0.,10.,0.]
SITES = [{"x":10., "y":0., "id":"A"}, {"x":0., "y":10., "id":"B"}]


def plan(agent, grid=None, sites=SITES, d=None, remaining=150, calls=30):
    return agent.plan(ORIGIN,grid or world(),sites,d or abstention()[0],None,[],remaining,calls)


class TestRobust(unittest.TestCase):
    def test_rotation_does_not_change_length(self):
        path = planar([[2,2,0],[2,2,0],[5,6,0]])
        samples = list(perturbations(path,.25,3,8))
        self.assertEqual(len(samples),16)
        for s in samples:
            self.assertAlmostEqual(np.linalg.norm(s[0]-path[0]),.25)
            self.assertAlmostEqual(np.linalg.norm(s[1]-s[0]),5.)

    def test_adhere_to_original_on_tie(self):
        base = plan(Adaptive("B9","discrete",preview))
        test = plan(RobustRecovery(preview))
        self.assertEqual(base["action"],test["action"])
        self.assertTrue(test["robust"]["candidates"][test["robust"]["selected"]]["original"])

    def test_short_prefix_when_strictly_better(self):
        with patch("navigation_core.exploration.robust.support_count",
                   side_effect=lambda g,p,*a,**kw:16 if p[-1,0]<6 else 10):
            row = plan(RobustRecovery(preview),sites=SITES[:1])
            self.assertEqual(preview(ORIGIN,row["action"]["route"])[0],["forward"])
            self.assertIn("short_recovery",row["events"])
            self.assertIn("verified_prefix",row["events"])
            self.assertEqual(row["robust"]["candidates"][0]["commands"],["forward","forward"])

    def test_guard_preserves_gain(self):
        with patch("navigation_core.exploration.robust.support_count", side_effect=[10,16]), patch(
                "navigation_core.exploration.robust.gain", side_effect=[.4,.3]):
            r = plan(RobustRecovery(preview,guarded=True),sites=SITES[:1])
            self.assertEqual(r["variant"],"B11")
            self.assertEqual(r["robust"]["selected"],0)
            self.assertFalse(r["robust"]["candidates"][1]["eligible"])

    def test_guard_preserves_actions(self):
        with patch("navigation_core.exploration.robust.support_count", side_effect=[10,16]):
            r = plan(RobustRecovery(preview,guarded=True,allow_short=False))
            self.assertEqual(r["robust"]["selected"],0)
            self.assertFalse(r["robust"]["candidates"][1]["eligible"])

    def test_guard_accepts_improvement(self):
        with patch("navigation_core.exploration.robust.support_count", side_effect=[10,16]), patch(
                "navigation_core.exploration.robust.gain", side_effect=[.4,.4]):
            r = plan(RobustRecovery(preview,guarded=True),sites=SITES[:1])
            self.assertEqual(r["robust"]["selected"],1)
            self.assertTrue(r["robust"]["candidates"][1]["eligible"])

    def test_no_short_revisit(self):
        agent = RobustRecovery(preview)
        agent.history.append([5.,0.,10.,0.])
        result = plan(agent,sites=SITES[:1])
        self.assertTrue(all(not r["shortened"] for r in result["robust"]["candidates"]))

    def test_budget_reserve(self):
        self.assertEqual(plan(RobustRecovery(preview),calls=1)["action"]["kind"],"halt")
        self.assertEqual(plan(RobustRecovery(preview),remaining=1)["action"]["kind"],"halt")

    def test_no_unknown_revival(self):
        grid = world()
        grid.free[:]=False
        grid.seen[:]=False
        grid.free[50,50]=grid.seen[50,50]=True
        log = plan(RobustRecovery(preview),grid)
        self.assertEqual(log["action"]["kind"],"look")
        self.assertNotIn("robust",log)

    def test_valid_choice_unchanged(self):
        before=copy.deepcopy(SITES)
        log = plan(RobustRecovery(preview),d={"site":"B"})
        self.assertEqual(log["action"]["reason"],"original")
        self.assertNotIn("robust",log)
        self.assertEqual(SITES,before)

    def test_cli_discrete_only(self):
        args=parser().parse_args("--platform airsim --scene CabinLake --mode official4 --variant B10 --dry-run".split())
        make_plan(args)
        self.assertEqual(args.variant,"B10")
        args=parser().parse_args("--platform gazebo --scene two_room_backpacks --variant B10 --dry-run".split())
        with self.assertRaises(ValueError):
            make_plan(args)
