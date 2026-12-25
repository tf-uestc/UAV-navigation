"""Exercise the same launcher and scoring functions used by Gazebo, without ROS."""
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from adapters.gazebo.launch import batch, command
from run import parser, make_plan
from tools.localization import landing_report as audit
from tools.localization.metrics import quality, window_gap


class Isolation(unittest.TestCase):
    def plan(self, flags):
        args = parser().parse_args(flags.split())
        return args, make_plan(args)

    def test_environment_cannot_redirect_normal_navigation(self):
        for value in ("0", "false", "typo", "sequence", "landing"):
            with patch.dict(os.environ, {"UAV_LOC_TEST": value}):
                with self.assertRaisesRegex(ValueError, "unset UAV_LOC_TEST"):
                    self.plan("--platform gazebo --scene warehouse")
                argv, env = command(Path("."), "warehouse", "A", "clear", False, 241, 1, 32)
                self.assertNotIn("UAV_LOC_TEST", env)
                self.assertEqual(argv[-2:], ["--mode", "map"])

    def test_sequence_cannot_be_mixed_with_other_profiles(self):
        base = "--platform gazebo --scene two_room_backpacks --localization fast_livo --localization-test sequence"
        for extra in ("--seed 242", "--mirror", "--scene warehouse", "--localization legacy",
                      "--imu fcu", "--policy D", "--condition change", "--tasks 2", "--platform real",
                      "--platform airsim --scene CabinLake"):
            with self.subTest(extra=extra), self.assertRaises(ValueError):
                self.plan(base + " " + extra)

    def test_preview_matches_dispatched_trajectory(self):
        for check in ("sequence", "landing", "landing-pad"):
            with tempfile.TemporaryDirectory() as tmp, patch("adapters.gazebo.launch.subprocess.call",
                                                              return_value=0) as spawn:
                a, info = self.plan("--platform gazebo --scene two_room_backpacks --localization fast_livo "
                                    "--localization-test " + check)
                self.assertFalse(info["detector"])
                self.assertEqual(a.call_limit, 0)
                a.out = Path(tmp)
                self.assertEqual(batch(a), 0)
                self.assertEqual(spawn.call_args[0][0][3:], ["--localization-test", check])


class Evidence(unittest.TestCase):
    def setUp(self):
        t = np.linspace(10, 20, 501)
        z = np.interp(t, [10, 13, 16, 20], [1.6, 1.6, .055, .055])
        pose = [[s, s, s, [0., 0., h, 0., 0., 0., 1.]] for s,h in zip(t,z)]
        self.data = dict(truth=pose, px4=pose, estimate=pose,
                         health=[[s,s,s,dict(valid=True, fault=None)] for s in t[::5]],
                         scan=[[10], [20]], cloud=[], external=[], vehicle_visual_odometry=[],
                         estimator_status_flags=[[11,11,11,"Instance 0: cs_in_air: True cs_gps: False "
                                                  "cs_ev_pos: True cs_ev_hgt: True"]])

    def score(self):
        root = Path("synthetic")
        path = root/"warehouse/A/clear-left/seed-241/run/flight.json"
        files = {"rig.json": dict(camera="d435i", imu="internal", sitl_contact=dict(profile="compliant")),
                 "flight.json": dict(passed=True, grounded=True, events=[["T2-land",13],["end",20]]),
                 "physics-contacts.json": dict(passed=True, iris_obstacle_contacts=[]),
                 "lio.json": dict(common=dict(img_en=0)),
                 "impact.json": [[t,9.81] for t in np.linspace(10,20,2501)]}
        with patch.object(Path, "glob", return_value=[path]), \
                patch.object(Path, "read_text", lambda p: "landed and disarmed" if p.name=="ground.txt" else ""), \
                patch.object(audit, "read", return_value=self.data), \
                patch.object(audit, "load", side_effect=lambda p: files[p.name]):
            return audit.evaluate(root)[0]

    def test_missing_estimates_fail_despite_matching_all_received_samples(self):
        self.assertTrue(self.score()["passed"])
        self.data["estimate"] = [r for r in self.data["estimate"] if not 15 <= r[0] <= 17]
        stats, _ = quality(self.data)
        self.assertEqual(stats["matched_fraction"], 1.)
        self.assertLess(stats["coverage"], .8)
        self.assertFalse(self.score()["passed"])

    def test_controller_dropout_or_missing_health_fails(self):
        self.data["px4"] = [r for r in self.data["px4"] if not 15.3 <= r[0] <= 15.6]
        self.assertFalse(self.score()["passed"])
        self.data["px4"] = self.data["truth"]
        self.data["health"] = []
        self.assertFalse(self.score()["passed"])

    def test_simultaneous_early_end_fails(self):
        for key in ("estimate", "truth", "px4", "health"):
            self.data[key] = [r for r in self.data[key] if r[0] <= 19.]
        self.assertFalse(self.score()["passed"])

    def test_edge_and_reversed_time(self):
        self.assertEqual(window_gap([[3], [4]], 1, 5), 2.)
        for values in ([[4],[3]], [[np.nan]]):
            with self.assertRaises(ValueError):
                window_gap(values, 1, 5)
