"""Protocol test doubles. These are not renderer flights or model calls."""
import json
import itertools
import math
import os
from pathlib import Path
import sys
import tempfile
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from adapters.airsim.geometry import Registration, Reject
from adapters.airsim.sim import Pose
from adapters.airsim.stack import profile, Stack
from adapters.airsim.stream import Camera, read_batch
from benchmarks.uav_on.session import Meter
from navigation_core.continuous import Decisions, Journal, navigate
from navigation_core.interfaces import EndEpisode, Observation
from navigation_core.perception.vlm import API

JPEG = cv2.imencode(".jpg", np.full((512, 512, 3), [0, 0, 200], np.uint8))[1].tobytes()
DEPTH = np.full((256, 256), 10., np.float32)
API_STUB = NS(ImageRequest=lambda *args: args, ImageType=NS(Scene=0, DepthPerspective=2))


def rpc_state():
    q = NS(x_val=0., y_val=0., z_val=0., w_val=1.)
    pos = NS(x_val=1., y_val=3., z_val=-10.)
    return NS(timestamp=time.time_ns(), kinematics_estimated=NS(position=pos, orientation=q))


class Images:
    def __init__(self, fault=None):
        self.fault = fault

    def getMultirotorState(self, **kw):
        return rpc_state()

    def simGetImages(self, req, **kw):
        t = time.time_ns()
        values = [NS(width=256, height=256, time_stamp=t, image_data_uint8=JPEG,
                     image_data_float=DEPTH) for q in req]
        if self.fault == "skew":
            values[-1].time_stamp += 9000000
        if self.fault == "drop":
            values.pop()
        return values


class OfflineFlight:
    def __init__(self):
        self.origin = [3., 1., 10., math.pi/2]

    def check(self):
        pass

    def hold(self):
        pass

    def turn(self, angle):
        self.origin[3] = angle

    def pose(self):
        return self.origin


class InterfaceReplay(unittest.TestCase):
    def setUp(self):
        # Model independent simulator and acquisition stamps even on a coarse Windows clock.
        ns = itertools.count(1700000000000000000, 1000000)
        clock = patch("time.time_ns", side_effect=ns)
        clock.start()
        self.addCleanup(clock.stop)
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.log = Journal(self.root/"events.jsonl")

    def test_missing_or_skew(self):
        with patch.dict(sys.modules, {"airsim": API_STUB}):
            for fault in ("drop", "skew"):
                with self.assertRaises(Reject):
                    read_batch(Images(fault), ["0"])

    def test_paired_policy_loop(self):
        for variant in ("B0", "B1", "B9"):
            folder = self.root/variant
            folder.mkdir()
            camera = Camera("find the red bag", Registration([0]*3, 0., [0]*3, 0.), None, self.log)
            flight = OfflineFlight()
            calls = Meter(32, self.log)
            def respond(url, **kw):
                self.assertEqual(url, API)
                prompt = kw["json"]["messages"][0]["content"][0]["text"]
                self.assertNotIn("geodesic_distance", prompt)
                box = dict(view=0, box=[400, 400, 600, 600])
                if "Reachable candidates" in prompt:
                    answer = dict(site="A", landmarks=[], target=box, reason="red bag")
                else:
                    answer = dict(target=box, color="red", status="confirmed", evidence="red bag",
                                  next_prompt="check stitching", predicted_landmark="gate",
                                  prediction_review="visible")
                data = dict(choices=[dict(message=dict(content=json.dumps(answer)))],
                            usage=dict(prompt_tokens=100, completion_tokens=50, total_tokens=150))
                return NS(ok=True, status_code=200, json=lambda: data, raise_for_status=lambda: None)
            strategy = Decisions(variant, "legacy", camera, camera.instruction, calls)
            with patch.dict(sys.modules, {"airsim": API_STUB}), patch("adapters.airsim.stream.connect", Images), \
                    patch.dict(os.environ, VLM_MODEL="mock", VLM_API_KEY="local-fixture"), \
                    patch("requests.post", respond), self.assertRaises(EndEpisode) as end:
                navigate(flight, camera, strategy, folder, self.log)
            self.assertEqual(str(end.exception), "stop")
            self.assertGreater(calls.used, 1)
            self.assertAlmostEqual(calls.cost_cny, calls.used*.000215)
            self.assertEqual(camera.count, 2)
            self.assertEqual(len(Observation.load(folder/"step-000").frames), 4)
            self.assertEqual(strategy.policy.history, [])  # provisional state was not mutated

    def test_closed_and_foreign_api(self):
        meter = Meter(5, self.log)
        with self.assertRaises(EndEpisode):
            meter("file:///unavailable")
        meter.closed = True
        with self.assertRaises(EndEpisode):
            meter(API)

    def test_unsupported_stack(self):
        cfg = NS(controller="simpleflight", motion="waypoint")
        with patch("platform.machine", return_value="aarch64"), self.assertRaises(RuntimeError):
            with Stack(cfg, None, self.root):
                self.fail()

    def test_derived_settings(self):
        pose = Pose((2., 7., -10.), .2)
        cams = {}
        from adapters.airsim.sim import CAMERAS
        for i, (_, off, yaw, pitch) in enumerate(CAMERAS):
            cams[str(i)] = dict(X=off[0], Y=off[1], Z=off[2], Yaw=yaw, Pitch=pitch, Roll=0,
                                CaptureSettings=[dict(ImageType=k, Width=w, Height=w, FOV_Degrees=90)
                                                 for k, w in [(0, 512), (2, 256)]])
        template = dict(SimMode="Multirotor", Vehicles={"Drone_1": dict(VehicleType="SimpleFlight",
                                                                       Sensors={}, Cameras=cams)})
        pkg = self.root/"airsim_plugin"
        pkg.mkdir()
        (pkg/"AirVLNSimulatorServerTool.py").write_text(
            "AIRSIM_SETTINGS_TEMPLATE="+repr(template)+"\nenv_exec_path_dict="
            "{'sample':{'exec_path':'CabinLake','bash_name':'example'}}\n")
        cfg = profile(self.root, "CabinLake", pose, "px4_sitl", True)
        v = cfg["Vehicles"]["Drone_1"]
        self.assertFalse(v["UseSerial"])
        self.assertEqual((v["TcpPort"], v["ControlIp"]), (4560, "127.0.0.1"))
        self.assertEqual(v["Cameras"]["ego_depth"]["X"], .27)
        self.assertEqual(v["Cameras"]["0"]["X"], 1.)
        self.assertEqual(v["Z"], 0)
        other = profile(self.root, "CabinLake", pose, "simpleflight")
        self.assertEqual(len(other["Vehicles"]["Drone_1"]["Cameras"]), 4)
        with self.assertRaises(ValueError):
            profile(self.root, "CabinLake", pose, "simpleflight", True)
