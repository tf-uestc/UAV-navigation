import math
import os
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

import numpy as np

from benchmarks.uav_on.session import execute
from tools.experiments.ego_fix import airsim_probe as probe


class ProbeTests(unittest.TestCase):
    def test_relative_route(self):
        route = probe.route([1., 2., 3., math.pi/2])
        np.testing.assert_allclose(route[0], [1., 2.26])
        np.testing.assert_allclose(route[-1], [1., 2.])
        self.assertGreater(math.dist(route[1], route[2]), 2.4)

    def test_no_extra_probe_in_a_mission(self):
        for stage, motion, controller, limit in (
                ("mission", "ego", "px4_sitl", 0),
                ("smoke", "waypoint", "px4_sitl", 0),
                ("smoke", "ego", "simpleflight", 0),
                ("smoke", "ego", "px4_sitl", 1)):
            cfg = NS(stage=stage, motion=motion, controller=controller, call_limit=limit)
            with self.assertRaisesRegex(ValueError, "unscored"):
                execute(cfg, None, "", None, None, smoke_probe=Mock())

    @patch.object(probe, "trial")
    @patch.object(probe, "scene_declination", return_value=5.)
    @patch.object(probe, "profile", return_value={})
    @patch.object(probe, "read_tasks", return_value=[{
        "start_pose": {"start_position": [0.,0.,-4.], "start_quaternionr": [0.,0.,0.,1.]}}])
    def test_defaults_and_live_pool_guard(self, tasks, profile, decl, trial):
        for options in ([], ["--dry-run"]):
            result = probe.run(probe.parser().parse_args(options))
            self.assertFalse(result["executed"])
            self.assertFalse(result["scored"])
            self.assertEqual(result["call_limit"], 0)
        args = probe.parser().parse_args(["--execute"])
        with patch.dict(os.environ, {"UAV_EGO_POOL": "not-allowed"}):
            with self.assertRaisesRegex(RuntimeError, "idle simulator"):
                probe.run(args)
        with patch.dict(os.environ, clear=True), patch.object(probe, "SLOT", 0):
            with self.assertRaisesRegex(ValueError, "--out"):
                probe.run(args)
            with TemporaryDirectory() as tmp:
                args.out = args.ue_bin = args.sitl_build = Path(tmp)
                args.ue_user = "test"
                with self.assertRaises(FileExistsError):
                    probe.run(args)
        trial.assert_not_called()

    def setUp(self):
        self.trace = [dict(ned=[x,0,0],collision=False) for x in (0., 3., .14)]
        self.result = dict(stage="smoke", scored=False, model_calls=0, samples=3)
        self.events = [dict(event="probe_return", closure_m=.13),
                       dict(event="registered", transform=np.eye(3).tolist()),
                       dict(event="heading_gate", residual_deg=.1)]
        self.events.extend(dict(event="probe_yaw", relative_deg=t, signed_deg=-.3) for t in probe.TURNS)
        for _ in probe.CORNERS:
            self.events.extend([dict(event="settled_leg", gap_m=.16),
                                dict(event="spline_limits", exceeded=[]), dict(event="plan", ok=True)])

    def check(self):
        return probe.evaluate(self.result, self.events, self.trace)

    def test_full_trace_required(self):
        self.assertTrue(self.check()["passed"])
        self.trace[1]["ned"] = [.2,0.,0.]
        self.assertFalse(self.check()["checks"]["genuine_motion"])
        self.trace[1]["collision"] = True
        self.assertFalse(self.check()["checks"]["clear"])
        self.trace[-1]["ned"] = [1.,0.,0.]
        self.assertFalse(self.check()["checks"]["world_closure"])

    def test_bad_results_fail(self):
        self.events[3]["signed_deg"] = -7.4
        self.events += [dict(event="plan", ok=False, reason="planner_timeout"),
                        dict(event="spline_limits", exceeded=["acceleration_mps2"])]
        self.result["model_calls"] = 1
        report = self.check()
        self.assertFalse(report["passed"])
        for name in ("limits","heading","planner","unscored"):
            self.assertFalse(report["checks"][name])

    def test_evaluation_wrap_and_sign(self):
        fake = NS(rpc=NS(simGetObjectPose=lambda name:NS(orientation=None)),
                  api=NS(to_eularian_angles=lambda q:[0.,0., math.radians(179.)]),
                  pose=lambda:[0.,0.,0.,math.radians(269.)])
        trace = []
        probe.evaluate_yaw(fake, 0, lambda name, **kw:trace.append(kw))
        self.assertAlmostEqual(trace[0]["signed_deg"],2.)
