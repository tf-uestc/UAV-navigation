import contextlib
import io
import json
import math
from pathlib import Path
from types import SimpleNamespace
import unittest

from benchmarks.uav_on.continuous_score import evaluate, aggregate
from navigation_core.continuous import Generation, Review, stage, NoPlan
from navigation_core.interfaces import EndEpisode
from navigation_core.perception.candidate_scores import select, addition
from adapters.airsim.ego import trajectory
from run import main


class Interface(unittest.TestCase):
    def command(self, flags):
        with contextlib.redirect_stdout(io.StringIO()) as out, contextlib.redirect_stderr(io.StringIO()):
            main(("--dry-run "+flags).split())
            return json.loads(out.getvalue())

    def test_combinations(self):
        a = "--platform airsim --scene CabinLake "
        self.assertEqual(self.command(a)["unit"], "fixed actions")
        for motion, controller in [("ego", "px4_sitl"), ("waypoint", "simpleflight"), ("waypoint", "px4_sitl")]:
            cfg = self.command(a+"--motion "+motion+" --controller "+controller)
            self.assertEqual(cfg["budget"]["calls"], 0)
            self.assertIsNone(cfg["max_actions"])
        self.command("--platform gazebo --scene two_room_backpacks --motion ego --controller px4_sitl")
        for flags in ("--controller px4_sitl", "--motion ego --variant B8", "--motion ego --max-actions 5",
                      "--motion ego --controller simpleflight", "--motion waypoint --workers 3",
                      "--motion ego --port 50000", "--motion ego --call-limit 40"):
            with self.assertRaises(SystemExit):
                self.command(a+flags)
        with self.assertRaises(SystemExit):
            self.command("--platform real --motion ego --localization fast_livo --camera d435i --check-only")

    def test_scores(self):
        d = dict(site=None, scores={"A": .23, "B": .3}, uncertain=True)
        select(d, {"A", "B"}, "scores")
        self.assertEqual(d["site"], "B")
        self.assertTrue(d["low_evidence"])
        d["scores"]["B"] = math.nan
        with self.assertRaises(ValueError):
            select(d, {"A", "B"}, "scores")
        self.assertEqual(addition("legacy", {"A"}), "")
        self.assertIn("previous", addition("clarify", {"A"}, True))

    def test_ownership(self):
        g = Generation()
        old = g.replace()
        pose = [0]*4
        self.assertTrue(g.valid(old, pose, pose, .01))
        self.assertFalse(g.valid(old, pose, [1, 0, 0, 0], .02))
        self.assertFalse(g.valid(old, pose, pose, 111))
        g.replace()
        self.assertFalse(g.valid(old, pose, pose, .01))

    def test_stages(self):
        self.assertEqual(stage([0]*3, [120, 0, 0], 190), [2.4, 0, 0])
        self.assertEqual(stage([0]*3, [0, 0, 1], .4), [0, 0, .4])
        self.assertIsNone(stage([0]*3, [0, .01, 0], .05))
        with self.assertRaises(EndEpisode):
            stage([0]*3, [2, 0, 0], .1)
        with self.assertRaises(ValueError):
            stage([0]*3, [math.nan, 0, 0], 1.)

    def test_verify(self):
        r = Review()
        def answer(x):
            return r.intent(dict(kind="confirm", target=[x, 0, 0]), [0]*4)["kind"]
        self.assertEqual([answer(x) for x in [20, 11, 8, 1, 1]], ["visit", "check", "stop", "check", "stop"])
        r.intent(dict(kind="look"), [0]*4)
        self.assertEqual(answer(1), "check")

    def test_emergency_stop(self):
        with self.assertRaises(NoPlan):
            trajectory(SimpleNamespace(emergency_stop=True), 0)


class Scoring(unittest.TestCase):
    def score(self, xs, reason="stop", collision=False, dt=.1):
        rows = [dict(s=dt*i, ned=[x, 0., 0.], collision=False) for i, x in enumerate(xs)]
        rows[-1]["collision"] = collision
        task = dict(pose=[0, 0, 0], episode_id="0", info={"geodesic_distance": 2.})
        events = [dict(event="verified_target", s=.1), dict(event="plan", ok=True, ms=41.)]
        return evaluate(task, rows, reason, events, SimpleNamespace(used=3, metered=0))

    def test_different_outcomes(self):
        r = self.score([21, 20, 21, 20, 19])
        self.assertEqual((r["sr"], r["osr"], r["missed_stops"], r["spl"]), (1, 1, 1, .5))
        self.assertEqual(r["plan_sr"], 1)
        bad = self.score([21, 20, 19], collision=True)
        self.assertEqual((bad["sr"], bad["osr"], bad["reason"]), (0, 1, "collision"))
        self.assertEqual(self.score([21, 20, 19], "wall_limit")["sr"], 0)
        self.assertEqual(self.score([21, 19], dt=.7)["reason"], "sample_gap")
        self.assertAlmostEqual(self.score([21, 20, 19])["rms_acceleration_mps2"], 0)
        self.assertEqual(aggregate([bad, r])["sr"], .5)
        with self.assertRaises(ValueError):
            self.score([20, 19], dt=0)
        with self.assertRaises(ValueError):
            self.score([math.nan, 19])
