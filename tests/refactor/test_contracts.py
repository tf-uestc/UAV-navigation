"""Architecture and interface invariants. No ROS, simulator, model or test data required."""

import ast
from dataclasses import fields
from pathlib import Path
from types import SimpleNamespace
import json
import math
import os
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import MagicMock, patch

import numpy as np

from adapters.airsim.sim import Flight, Pose, SimClient
from adapters.real import RealVehicle
from adapters.gazebo.launch import command, options, SCENES
from benchmarks.gazebo.evaluator import score_warehouse
from benchmarks.uav_on.dataset import instruction, selected
from benchmarks.uav_on.evaluator import evaluate
from benchmarks.uav_on.runner import Calls, batch, code_hash
from benchmarks.uav_on.visualize import render
from navigation_core.geometry.projection import unproject
from navigation_core.interfaces import Action, EndEpisode, Frame, Observation, PoseENU, Task
from navigation_core.policies import POLICIES, SETTINGS, STRATEGIES
from navigation_core.policies.verification import ObservationPolicy
from navigation_core.perception.vlm import Reply, request, send
from navigation_core.settings import ROOT, load
from navigation_core.storage import write_json
from run import make_plan, parser

START = dict(start_position=[0, 0, -2], start_quaternionr=[0, 0, 0, 1])
TASK = dict(
    start_pose=START,
    episode_id=1,
    pose=[[100, 0, -2]],
    info={"geodesic_distance": 100},
    true_name="bag",
    size="small",
    description="red",
)


class Contracts(unittest.TestCase):
    def test_no_platform_imports_in_core(self):
        for file in (ROOT / "navigation_core").rglob("*.py"):
            for node in ast.walk(ast.parse(file.read_bytes())):
                names = []
                if isinstance(node, ast.ImportFrom):
                    names = [node.module or ""]
                if isinstance(node, ast.Import):
                    names = [n.name for n in node.names]
                for name in names:
                    self.assertFalse(
                        name.startswith(
                            (
                                "adapters",
                                "benchmarks",
                                "rospy",
                                "rosgraph",
                                "rclpy",
                                "gazebo",
                                "airsim",
                                "mavros",
                                "px4",
                                "tf2_ros",
                                "sensor_msgs",
                                "cv_bridge",
                                "tools.",
                            )
                        ),
                        (file, name),
                    )

    def test_acyclic_project_imports(self):
        graph = {}
        for directory in ["navigation_core", "adapters", "benchmarks"]:
            for f in (ROOT / directory).rglob("*.py"):
                module = ".".join(f.relative_to(ROOT).with_suffix("").parts)
                prefix = module.split(".")[:-1]
                deps = set()
                for node in ast.walk(ast.parse(f.read_bytes())):
                    if isinstance(node, ast.Import):
                        deps.update(a.name for a in node.names)
                    if isinstance(node, ast.ImportFrom) and node.module:
                        base = prefix[: len(prefix) + 1 - node.level] if node.level else []
                        deps.add(".".join(base + [node.module]))
                graph[module.replace(".__init__", "")] = deps
        done = set()

        def visit(name, path):
            if name in done or name not in graph:
                return
            self.assertNotIn(name, path)
            for dependency in graph[name]:
                visit(dependency, path + [name])
            done.add(name)

        for name in graph:
            visit(name, [])

    def test_public_instruction_does_not_include_truth(self):
        original = instruction(TASK)
        modified = dict(TASK, episode_id="hidden_id", pose=[[19, 31, 41]], info={"geodesic_distance": 17})
        self.assertEqual(original, instruction(modified))
        self.assertEqual([f.name for f in fields(Task)], ["instruction"])
        with self.assertRaises(ValueError):
            Task(modified)

    def test_real_interface_not_executable(self):
        with self.assertRaises(TypeError):
            RealVehicle()

    def test_two_calibrations_round_trip(self):
        intrinsic = (100, 0, 99, 0, 100, 99, 0, 0, 1)
        pose = PoseENU(1, 2, 3, 0)
        for observation in [
            Observation(intrinsic, (Frame("view0", 1, pose),)),
            Observation(
                intrinsic, (Frame.parse(Pose.start(START).frame(3, 0, 1)),), pose, 100.0, Task("bag")
            ),
        ]:
            with tempfile.TemporaryDirectory() as d:
                write_json(Path(d) / "views.json", observation.record())
                self.assertEqual(Observation.load(Path(d)), observation)

    def test_bad_observation_rejected(self):
        with self.assertRaises(ValueError):
            PoseENU(0, 0, math.nan, 0)
        with self.assertRaises(ValueError):
            Frame("view0", 1, PoseENU(0, 0, 0, 0), "range")
        with self.assertRaises(ValueError):
            Observation(tuple([0] * 9), ())
        with self.assertRaises(ValueError):
            Action("visit", xy=(float("inf"), 1))
        with self.assertRaises(ValueError):
            Action("teleport")

    def test_planar_and_range_agree_on_same_ray(self):
        frame = Pose.start(START).frame(0, 0, 0)
        k = [1, 0, 0, 0, 1, 0, 0, 0, 1]
        ray = unproject(frame, k, 1, 0, math.sqrt(2))
        axial = unproject(dict(frame, depth_type="planar"), k, 1, 0, 1)
        np.testing.assert_allclose(ray, axial, atol=1e-12)

    def test_transport_keeps_key_out_of_payload_and_receipt(self):
        data = request("test-model", [], SETTINGS["verify_tokens"])
        value = "local-unit-test-only"
        with patch.dict(os.environ, VLM_API_KEY=value):
            response = MagicMock()
            response.json.return_value = dict(choices=[dict(message=dict(content="{}"))])
            post = MagicMock(return_value=response)
            result = Reply.decode(send(data, post)).record()
            self.assertEqual(post.call_args.kwargs["headers"]["Authorization"], "Bearer " + value)
            self.assertNotIn(value, json.dumps([data, result]))

    def test_call_cap_before_transport(self):
        post = MagicMock()
        calls = Calls(1, post)
        calls()
        with self.assertRaisesRegex(EndEpisode, "call_limit"):
            calls()
        self.assertEqual(post.call_count, 1)

    def test_gazebo_and_airsim_policy_identity(self):
        self.assertEqual(POLICIES, tuple("ABCDEFG"))
        self.assertEqual([k for k in POLICIES if STRATEGIES[k]["review"]], list("BCDEFG"))
        for name in POLICIES:
            _, env = command(ROOT, "warehouse", name, "clear", False, 241, 1, 32)
            self.assertEqual(ObservationPolicy(env["PHASE2_POLICY"], None).name, name)
            self.assertEqual(ObservationPolicy(name, None).name, name)

    def test_gazebo_scene_registry(self):
        self.assertEqual(len(SCENES), 6)
        for scene, settings in load("gazebo")["scenes"].items():
            for condition, limit in settings["conditions"].items():
                self.assertEqual(options(scene, condition), (condition, limit))
        self.assertEqual(options("three_room_backpacks", "far")[1], 8)
        with self.assertRaises(ValueError):
            options("warehouse", steps=2)

    def test_legacy_scene_sdf(self):
        result = subprocess.check_output([sys.executable, "tools/regression/worlds.py"])
        self.assertEqual(len(json.loads(result)), 28)
        self.assertEqual(
            json.loads(result), json.loads((ROOT / "docs/refactor/scene-hashes.json").read_bytes())
        )

    def test_empty_and_mixed_splits_cannot_resume(self):
        from benchmarks.uav_on.dataset import filename, check_file

        with self.assertRaisesRegex(ValueError, "hash mismatch"):
            check_file("CabinLake", "valset", b"[]")
        with self.assertRaisesRegex(ValueError, "no trainset"):
            filename("CityStreet", "trainset")

    def test_warehouse_scoring_independent_of_search(self):
        summary = {}
        poses = {"iris_depth_camera": (0.0, 0.0), "carton_shelf": (2.4, 0.0), "carton_table": (0.0, 4.0)}
        row = dict(mission_id="id", status="SUCCEEDED", point=[3.4, 1.0])
        score_warehouse(
            summary, poses.get, [(1, "detect_result", row)], "id", {"phase": "DONE"}, lambda: (1.0, 1.0)
        )
        self.assertTrue(summary["found"])

    @patch("adapters.airsim.sim.time.sleep")
    def test_reset_order_and_takeoff_guard(self, sleep):
        c = object.__new__(SimClient)
        c.api = MagicMock()
        c.rpc = MagicMock()
        c.rpc.simGetCollisionInfo.return_value.has_collided = False
        c.rpc.getMultirotorState.return_value.landed_state = c.api.LandedState.Flying
        c.rpc.simGetVehiclePose.return_value.position.to_numpy_array.return_value = START["start_position"]
        c.api.to_eularian_angles.return_value = (0.0, 0.0, 0.0)
        c.reset(Pose.start(START))
        names = [call[0] for call in c.rpc.method_calls]
        ordered = [
            "reset",
            "simGetCollisionInfo",
            "enableApiControl",
            "armDisarm",
            "takeoffAsync",
            "getMultirotorState",
            "moveByVelocityAsync",
            "simSetVehiclePose",
            "simSetObjectScale",
            "simContinueForFrames",
            "simPause",
            "simGetCollisionInfo",
            "simGetVehiclePose",
        ]
        cursor = -1
        for name in ordered:
            cursor = names.index(name, cursor + 1)
        c.rpc.moveByVelocityAsync.assert_called_once_with(0, 0, 0, 30)
        c.rpc.reset_mock()
        c.rpc.getMultirotorState.return_value.landed_state = "landed"
        with self.assertRaisesRegex(RuntimeError, "takeoff failed"):
            c.reset(Pose.start(START))
        c.rpc.simSetVehiclePose.assert_not_called()

    def test_short_budget_scores_and_resume(self):
        with tempfile.TemporaryDirectory() as d:
            args = SimpleNamespace(
                out=Path(d),
                scene="CabinLake",
                mode="rot8",
                policy="D",
                max_actions=1,
                seed=42,
                call_limit=32,
                port=41451,
            )
            client = MagicMock()
            client.images.return_value = [(np.zeros((512, 512, 3), np.uint8), np.ones((256, 256)), 1)]
            client.execute.return_value = False
            factory = MagicMock(return_value=client)
            post = MagicMock(side_effect=AssertionError("no inference expected"))
            # An ASCII relative path also works around the Windows OpenCV path limitation.
            with tempfile.TemporaryDirectory(dir=".") as out:
                args.out = Path(os.path.relpath(out))
                self.assertEqual(batch(args, [TASK], factory, post)["all"]["steps"], 1)
                batch(args, [TASK], factory, post)
                self.assertEqual(factory.call_count, 1)
                self.assertEqual(post.call_count, 0)
                dest = args.out / "CabinLake/D/rot8"
                render(dest, Path(d) / "summary.html")
                self.assertIn("<polyline", (Path(d) / "summary.html").read_text(encoding="utf-8"))
                args.max_actions = 2
                with self.assertRaisesRegex(ValueError, "changed experiment"):
                    batch(args, [TASK], factory, post)

    def test_action_budget_does_not_change_official_oracle_rule(self):
        trace = [
            dict(ned=[x, 0, -2], collision=False, action=name, yaw=0)
            for x, name in ((75, None), (80, "forward"))
        ]
        self.assertEqual(evaluate(TASK, trace, "step_limit", 1)[0]["osr"], 0)
        with self.assertRaises(ValueError):
            Flight(MagicMock(), START, 151)

    def test_code_hash_includes_configuration(self):
        original = Path.read_bytes
        before = code_hash()

        def edited(path):
            return original(path) + (b" " if path.name == "policies.yaml" else b"")

        with patch.object(Path, "read_bytes", edited):
            self.assertNotEqual(before, code_hash())


class Commands(unittest.TestCase):
    def test_frozen_subset_is_not_a_random_twenty(self):
        args = parser().parse_args("--platform airsim --scene CabinLake --cohort cabinlake20".split())
        make_plan(args)
        with patch(
            "benchmarks.uav_on.dataset.read_tasks", return_value=[dict(episode_id=i) for i in range(51)]
        ):
            ids = [str(x["episode_id"]) for x in selected(args)]
        self.assertEqual(len(ids), 20)
        self.assertEqual(ids[:5], ["25", "23", "19", "45", "46"])
        self.assertEqual(ids, load("uav_on")["cabinlake20"])

    def test_supplement_exactly_completes_each_historical_arm(self):
        import csv
        args = parser().parse_args(("--platform airsim --scene CabinLake --cohort cabinlake31 "
                                    "--mode official4 --schedule dynamic --workers 3 --policies A D").split())
        make_plan(args)
        rows = [dict(episode_id=i) for i in reversed(range(51))]
        with patch("benchmarks.uav_on.dataset.read_tasks", return_value=rows):
            ids = [str(x["episode_id"]) for x in selected(args)]
        self.assertEqual(len(set(ids)), 31)
        self.assertEqual(ids, sorted(ids, key=int))
        path = Path(__file__).resolve().parents[2] / "docs/uav-on/cabinlake/episodes.csv"
        with path.open(encoding="utf-8-sig", newline="") as f:
            history = list(csv.DictReader(f))
        for group in ("A4", "D4"):
            old = [r["episode_id"] for r in history if r["group"] == group]
            self.assertEqual(old, load("uav_on")["cabinlake20"])
            self.assertCountEqual(old + ids, [str(i) for i in range(51)])
        with patch("benchmarks.uav_on.dataset.read_tasks", return_value=rows[:-1]+rows[:1]):
            with self.assertRaises(ValueError):
                selected(args)

    def test_invalid_combinations(self):
        for flags in (
            "gazebo --scene warehouse --mode rot8",
            "gazebo --scene warehouse --condition far",
            "airsim --scene CabinLake --max-actions 151",
            "airsim --scene CabinLake --tasks 52",
            "airsim --scene Slum --cohort cabinlake20",
            "airsim --scene CabinLake --cohort cabinlake31 --tasks 32",
            "airsim --scene CabinLake --cohort cabinlake31 --seed 4",
            "airsim --scene CabinLake --port 0",
        ):
            with self.assertRaises(ValueError):
                make_plan(parser().parse_args(("--platform " + flags).split()))

    def test_three_user_commands_without_site_packages(self):
        for flags in (
            "gazebo --scene warehouse --policy A",
            "airsim --scene CabinLake --benchmark uav_on --policy A --mode official4",
            "airsim --scene CabinLake --benchmark uav_on --policy D --mode rot8",
        ):
            with tempfile.TemporaryDirectory() as tmp:
                out = subprocess.check_output(
                    [sys.executable, "-S", str(ROOT / "run.py"), "--platform", *flags.split(), "--dry-run"],
                    cwd=tmp,
                )
                self.assertTrue(json.loads(out)["dry_run"])
                self.assertEqual(os.listdir(tmp), [])

    def test_legacy_imports_with_middleware_stubs(self):
        code = """
from unittest.mock import MagicMock
import sys
for name in ('rosgraph','tf','tf.transformations','gazebo_msgs','gazebo_msgs.srv','message_filters',
             'sensor_msgs','sensor_msgs.msg','std_msgs','std_msgs.msg','rospy','tf2_ros','cv_bridge','validate_segments'):
    sys.modules[name]=MagicMock()
import flight_trial, room_trial, room_policy, room_reference, visual_policy
from adapters.gazebo.sensors import LiveSearch
from navigation_core.policies.verification import ObservationPolicy
from navigation_core.perception.verifier import check
from navigation_core.geometry.projection import project
assert room_trial.RoomCamera.__base__ is flight_trial.LiveSearch is LiveSearch
assert visual_policy.ObservationPolicy is room_trial.ObservationPolicy is flight_trial.ObservationPolicy is ObservationPolicy
assert check is room_reference.check and project is room_policy.project
"""
        subprocess.run(
            [sys.executable, "-c", code],
            env=dict(os.environ, PYTHONPATH=str(ROOT / "tools/phase2")),
            check=True,
        )

    def test_legacy_entry_points(self):
        for script in (
            "experiment.py",
            "uav_on.py",
            "room_task.py",
            "frontiers.py",
            "rank_views.py",
            "landmarks.py",
        ):
            result = subprocess.check_output([sys.executable, str(ROOT / "tools/phase2" / script), "--help"])
            self.assertIn(b"usage:", result)

    def test_legacy_module_launch(self):
        env = dict(os.environ, PYTHONPATH=str(ROOT / "tools/phase2"))
        for name in ("data", "compare", "replay"):
            result = subprocess.check_output([sys.executable, "-m", "uavon." + name, "--help"], env=env)
            self.assertIn(b"usage:", result)
