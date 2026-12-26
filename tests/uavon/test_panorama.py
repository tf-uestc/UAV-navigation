"""Exercise real observation, grid, proposal and verification code with offline images."""
import json
import math
import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

from test_adapter import Answers, Fake, START, K, TASK
from adapters.airsim.sim import Flight, Survey, Pose
from navigation_core.interfaces import EndEpisode
from navigation_core.geometry.projection import unproject
from navigation_core.exploration.search import SearchPolicy
from navigation_core.exploration.grid import rasterize
from benchmarks.uav_on.dataset import instruction


def read(folder, name):
    return json.loads((folder / name).read_bytes())


class Panorama(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder = Path(tmp.name)
        self.fake = Fake()
        self.cam = Survey(Flight(self.fake, START), "panoramic90", instruction(TASK))
        self.cam.out = self.folder

    def test_rear_offset_heading_and_map(self):
        self.cam.survey()
        self.assertEqual(self.fake.views, [(0, 1, 2, 3), (1,)])
        self.assertEqual(self.fake.actions, ["rotl"] * 6)
        v = read(self.folder, "views.json")
        self.assertEqual([f["stamp"] for f in v["frames"]], [1,1,1,1,2])
        self.assertEqual([f["id"] for f in v["frames"]], ["view%d" % i for i in range(5)])
        self.assertAlmostEqual(v["origin"][3], math.pi)
        self.assertIn("rear", v["frames"][4]["direction"])
        for i, expected in enumerate([[0,11,10],[-11,0,10],[11,0,10],[0,0,0],[0,-11,10]]):
            np.testing.assert_allclose(unproject(v["frames"][i], K, 127.5, 127.5, 10), expected, atol=1e-6)
        with np.load(self.folder / "view4.npz") as depth:
            self.assertEqual(depth["depth_perspective"][0, 0], 10)
            self.assertAlmostEqual(depth["depth"][0,0], 25 * 100 / 255, places=5)
        free, _ = rasterize([self.folder], v["origin"])
        self.assertTrue(free[110,100])
        self.cam.flight.act("forward")
        np.testing.assert_allclose(self.cam.flight.pose.ned, [0,-5,-10], atol=1e-6)

    def test_official4_archives_without_sweep(self):
        self.cam.mode = "official4"
        self.cam.survey()
        self.assertEqual(self.fake.views, [(0, 1, 2, 3)])
        self.assertEqual(self.fake.actions, [])
        scan = read(self.folder, "scan.json")
        self.assertEqual(scan["start"], scan["end"])
        self.assertEqual([c["camera"] for c in scan["captures"]], [0,1,2,3])
        self.assertFalse((self.folder / "view4.png").exists())
        for k in range(4):
            self.assertTrue((self.folder / f"view{k}.png").is_file())
            with np.load(self.folder / f"view{k}.npz") as d:
                self.assertEqual(d["depth_perspective"].shape, (256,256))

    def test_yaw_wrap(self):
        self.cam.flight.pose = Pose((0,0,-10), math.radians(-168))
        self.cam.survey()
        self.assertAlmostEqual(math.degrees(self.cam.flight.pose.yaw),102)
        f = read(self.folder, "views.json")["frames"][-1]
        self.assertAlmostEqual(math.degrees(f["pose"][3]),78)

    def test_interrupted(self):
        self.cam.flight.limit = 4
        with self.assertRaisesRegex(EndEpisode, "step_limit"):
            self.cam.survey()
        self.assertEqual(len(self.fake.actions), 4)
        self.assertFalse((self.folder / "views.json").exists())
        self.fake.collision = True
        self.cam.flight = Flight(self.fake, START)
        with self.assertRaisesRegex(EndEpisode, "collision"):
            self.cam.survey()
        self.assertEqual(len(self.cam.flight.trace), 2)

    def test_stale(self):
        images = self.fake.images
        self.fake.images = lambda ids: [(a,b,3) for a,b,_ in images(ids)]
        with self.assertRaisesRegex(RuntimeError, "stale"):
            self.cam.survey()

    @patch.dict(os.environ, {"VLM_MODEL":"offline", "VLM_API_KEY":"placeholder"})
    def test_rear_detection_and_d_review(self):
        for arm in ["A","D"]:
            replies = Answers()
            def post(*a, **kw):
                r = replies(*a, **kw)
                data = r.json()
                msg = data["choices"][0]["message"]
                value = json.loads(msg["content"])
                value["target"]["view"] = 4
                msg["content"] = json.dumps(value)
                r.json = lambda: data
                return r
            camera = Survey(Flight(Fake(), START), "panoramic90", instruction(TASK))
            policy = SearchPolicy(arm, camera, instruction(TASK), post)
            folder = self.folder / arm / "step-000"
            folder.mkdir(parents=True)
            camera.out = folder
            camera.survey()
            target, site = policy.decide(folder)
            self.assertIsNotNone(target)
            self.assertTrue((folder / "navigation-grid.npz").exists())
            self.assertEqual(len(camera.flight.trace)-1, 6 if arm=="A" else 14)
            if arm=="D":
                review = folder.with_name("step-000-review")
                self.assertEqual(read(review,"context.json")["received_next_prompt"],"check the red stitching")
                self.assertGreater(read(review,"views.json")["frames"][0]["stamp"],2)
                self.assertIn("Previous model's check", replies.prompts[-1])
            else:
                self.assertLess(target["y"],-10)
                self.assertFalse(folder.with_name("step-000-review").exists())
            self.assertNotIn("hidden-id","".join(replies.prompts))
