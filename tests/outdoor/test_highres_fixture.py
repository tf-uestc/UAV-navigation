"""Synthetic stationary devices and RPC only. No renderer, model or labelled samples."""
import copy
import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from tools.outdoor import highres_fixture as hr


def settings():
    mounts = {}
    for i, (_, offset, yaw, pitch) in enumerate(hr.CAMERAS):
        mounts[str(i)] = dict(X=offset[0], Y=offset[1], Z=offset[2], Yaw=yaw, Pitch=pitch, Roll=0,
                              CaptureSettings=[dict(ImageType=0, Width=512, Height=512,
                                                    FOV_Degrees=90, TargetGamma=1.5),
                                               dict(ImageType=2, Width=256, Height=256)])
    return dict(LocalHostIp="127.0.0.1", Vehicles={hr.DRONE: dict(VehicleType="SimpleFlight",
                                                                 Cameras=mounts)})


def rig(root, name="station", stamp=100):
    folder = root / name
    folder.mkdir(parents=True)
    axes = [[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]]
    meta = dict(camera=0, query="fixed query", time_ns=stamp, first_ns=stamp-1, last_ns=stamp+1,
                first_body_enu=[0, 0, 0], first_flu_to_enu=axes,
                last_body_enu=[0, 0, 0], last_flu_to_enu=axes)
    (folder / "sensor.json").write_bytes(hr._json(meta))
    (folder / "image.png").write_bytes(hr._png(ORIGINAL))


RNG = np.random.default_rng(51)
NATIVE = cv2.GaussianBlur(RNG.integers(0, 245, (1024, 1024, 3), dtype=np.uint8), (5, 5), .8)
ORIGINAL = cv2.resize(NATIVE, (512, 512), interpolation=cv2.INTER_AREA)
VECTOR = NS(x_val=0., y_val=0., z_val=0.)
QUAT = NS(x_val=0., y_val=0., z_val=0., w_val=1.)


class CameraRPC:
    def __init__(self):
        self.t = 1000
        self.image = NATIVE
        self.position = NS(x_val=1., y_val=0., z_val=0.)
        self.fov = 89.90362548828125
        self.matrix = [[0., 1., 0., 0.], [0., 0., -1., 0.],
                       [0., 0., 0., 10.], [-1., 0., 0., 0.]]
        self.settings = []
        self.pauses = []
        self.requests = []
        self.repeated = False
        self.width = 1024

    def getSettingsString(self):
        return json.dumps(hr.native_settings(settings()))

    def getMultirotorState(self, vehicle_name):
        self.t += 1
        return NS(timestamp=self.t, kinematics_estimated=NS(position=VECTOR, orientation=QUAT))

    def simPause(self, value):
        self.pauses.append(value)

    def simGetCameraInfo(self, channel, vehicle_name):
        return NS(fov=self.fov, proj_mat=NS(matrix=copy.deepcopy(self.matrix)))

    def simSetCameraFov(self, channel, fov_degrees, vehicle_name):
        self.settings.append((channel, fov_degrees, vehicle_name, len(self.requests)))

    def simGetFocalLength(self, channel, vehicle_name):
        return 11.9

    def simGetFilmbackSettings(self, channel, vehicle_name):
        return "Sensor Width: 23.76"

    def simGetImages(self, requests, vehicle_name):
        self.requests += requests
        self.t += 1
        return [NS(time_stamp=1000 if self.repeated else self.t, camera_position=self.position,
                   camera_orientation=QUAT, image_data_uint8=self.image.tobytes(),
                   width=self.width, height=1024, image_type=0, pixels_as_float=False, compress=False)]


class SyntheticFixture:
    px4 = ego = lidar = False

    def __init__(self, folder):
        for key, value in (("settings.json", settings()),
                           ("native-scene.json", hr.native_settings(settings())),
                           ("processes.jsonl", dict(role="ue"))):
            (folder / key).write_bytes(hr._json(value))

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        return False

    def check(self):
        pass


class _RigCase(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.threads = cv2.getNumThreads()
        cv2.setNumThreads(1)

    @classmethod
    def tearDownClass(cls):
        cv2.setNumThreads(cls.threads)

    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.base = Path(temp.name)
        self.root = self.base / "original" / "sensor"
        self.out = self.base / "new"
        rig(self.root)
        self.row = hr.rig_plan(self.root)[0]
        self.rpc = CameraRPC()
        fake = NS(ImageType=NS(Scene=0), ImageRequest=lambda *args: args)
        for context in (patch.dict(sys.modules, {"airsim": fake}), patch.object(hr, "locate"),
                        patch.object(hr.time, "sleep"), patch.object(hr, "connect", return_value=self.rpc)):
            context.start()
            self.addCleanup(context.stop)


class FixtureTests(_RigCase):
    def test_only_native_scene_in_a_copied_private_profile(self):
        original = settings()
        fixed = hr.native_settings(original)
        self.assertEqual(original, settings())
        self.assertEqual(fixed["PhysicsEngineName"], "ExternalPhysicsEngine")
        cameras = fixed["Vehicles"][hr.DRONE]["Cameras"]
        self.assertEqual(set(cameras), {"0", "1", "2", "3"})
        for c in cameras.values():
            self.assertEqual(c["CaptureSettings"], [dict(ImageType=0, Width=1024, Height=1024,
                                                         FOV_Degrees=90, TargetGamma=1.5)])
        for change in ("mount", "mode", "fov"):
            bad = copy.deepcopy(original)
            vehicle = bad["Vehicles"][hr.DRONE]
            if change == "mount":
                vehicle["Cameras"]["0"]["X"] += .01
            elif change == "mode":
                vehicle["VehicleType"] = "PX4Multirotor"
            else:
                vehicle["Cameras"]["2"]["CaptureSettings"][0]["FOV_Degrees"] = 85
            with self.assertRaises(ValueError):
                hr.native_settings(bad)

    def test_launch_is_private_and_settings_arg_is_replaced_only_for_this_process(self):
        self.out.mkdir()
        stack = hr.fixture(self.out)
        home = self.base / "private"
        home.mkdir()
        stack.tmp = NS(name=str(home))
        for folder in (self.out, home):
            (folder / "settings.json").write_bytes(hr._json(settings()))
        cmd = ["fake_ue", "--settings=" + str(home/"settings.json")]
        with patch.object(hr.Stack, "start") as launch:
            stack.start("ue", cmd)
            actual = launch.call_args.args[1]
            self.assertEqual(actual[-1], "--settings=" + str(home/"native-scene.json"))
            self.assertEqual(json.loads((home/"native-scene.json").read_bytes()), hr.native_settings(settings()))
            self.assertEqual(json.loads((home/"settings.json").read_bytes()), settings())
            self.assertEqual(cmd[-1], "--settings=" + str(home/"settings.json"))
            with self.assertRaises(RuntimeError):
                stack.start("planner", cmd)

    def test_detects_enlargements_pixel_motion_and_local_change(self):
        for interpolation in (cv2.INTER_LINEAR, cv2.INTER_CUBIC, cv2.INTER_NEAREST, cv2.INTER_LANCZOS4):
            fake = cv2.resize(ORIGINAL, (1024, 1024), interpolation=interpolation)
            self.assertEqual(hr.pixel_check(ORIGINAL, fake)["reason"], "possible_software_enlargement")
        wrong = hr.pixel_check(ORIGINAL, np.roll(NATIVE, 4, axis=1))
        self.assertEqual(wrong["reason"], "pixel_alignment_failed")
        self.assertAlmostEqual(wrong["median_error_px"], 2., delta=.2)
        for width in (24, 55):
            changed = NATIVE.copy()
            changed[200:200+width, 620:620+width] = 0
            self.assertEqual(hr.pixel_check(ORIGINAL, changed)["reason"], "scene_changed")
        self.assertTrue(hr.pixel_check(ORIGINAL, NATIVE+3)["verified"])

    def test_one_fresh_raw_channel_and_pixel_center_relation(self):
        meta, image, check = hr.capture(self.rpc, self.row, ORIGINAL)
        self.assertEqual(self.rpc.requests, [("0", 0, False, False)]*4)
        self.assertEqual(self.rpc.pauses, [True, False])
        self.assertEqual(self.rpc.settings, [("0", 90., hr.DRONE, 0)])
        self.assertGreater(meta["time_ns"], self.row["center_ns"])
        self.assertTrue(check["alignment"]["verified"])
        self.assertAlmostEqual(check["alignment"]["relative_scale"], 1., places=5)
        self.assertAlmostEqual(check["cine_fov_deg"], 89.90362548828125)
        self.assertEqual(check["fov_deg"], 90.)
        for phase in ("initial", "before", "after"):
            projection = check["calibration"][phase]
            self.assertTrue(projection["verified"])
            self.assertEqual(projection["scene_K"], hr.K1024.tolist())
        self.assertEqual(check["calibration"]["optics"]["focal_mm"], 11.9)
        self.assertEqual(check["pixel_transform"], [[2., 0., .5], [0., 2., .5], [0., 0., 1.]])
        self.assertEqual(check["render_error_axes"], 0.)
        self.assertEqual(check["render_error_m"], 0.)
        self.assertFalse(set(meta).intersection({"original_K", "render_axes", "render_enu", "alignment"}))
        np.testing.assert_array_equal(image, NATIVE)

    def test_rejects_changed_camera_invalid_time_and_uncalibrated_origin(self):
        for attr, value in (("repeated", True), ("width", 512), ("fov", float("nan")),
                            ("position", NS(x_val=1., y_val=.017, z_val=0.))):
            fake = CameraRPC()
            setattr(fake, attr, value)
            with self.assertRaises(ValueError):
                hr.capture(fake, self.row, ORIGINAL)
            self.assertTrue(not fake.pauses or fake.pauses[-1] is False)
        with self.assertRaisesRegex(ValueError, "stale"):
            hr.capture(self.rpc, self.row, ORIGINAL, previous_ns=10_000)
        meta, _, _ = hr.capture(self.rpc, self.row, ORIGINAL)
        for edit in (dict(time_ns=99), dict(camera=1), dict(last_body_enu=[.013, 0., 0.]),
                     dict(first_body_enu=[.013, 0., 0.], last_body_enu=[.013, 0., 0.]),
                     dict(first_body_enu=[.011, 0., 0.], last_body_enu=[.015, 0., 0.]),
                     dict(exposure_sha="0"*64)):
            with self.assertRaises(ValueError):
                hr.verify_pose(self.row, dict(meta, **edit))

    def test_scene_projection_must_be_valid_even_if_cinematic_fov_says_90(self):
        for row, col, value in ((0, 1, 1.0016835), (1, 2, -.998), (0, 0, .0001),
                                (3, 3, .001), (0, 3, .01), (1, 1, .001), (2, 3, 0.)):
            rpc = CameraRPC()
            rpc.fov = 90.
            rpc.matrix[row][col] = value
            with self.assertRaisesRegex(ValueError, "Scene projection"):
                hr.capture(rpc, self.row, ORIGINAL)
        for bad in ([], [1.]*16, np.full((4, 4), np.nan), np.eye(4)):
            with self.assertRaises(ValueError):
                hr._projection(NS(fov=90., proj_mat=NS(matrix=bad)))

    def test_projection_must_hold_on_both_sides_of_exposure(self):
        good = self.rpc.simGetCameraInfo("0", hr.DRONE)
        bad = copy.deepcopy(good)
        bad.proj_mat.matrix[0][1] = 1.0016835
        for responses in ((good, bad, good), (good, good, bad)):
            with patch.object(self.rpc, "simGetCameraInfo", side_effect=responses):
                with self.assertRaisesRegex(ValueError, "Scene projection"):
                    hr.capture(self.rpc, self.row, ORIGINAL)
        with patch.object(self.rpc, "simGetCameraInfo", side_effect=(bad, good, good)):
            _, _, proof = hr.capture(self.rpc, self.row, ORIGINAL)
            self.assertFalse(proof["calibration"]["initial"]["verified"])
            self.assertTrue(proof["calibration"]["after"]["verified"])

    def test_source_to_native_scale_cannot_drift_with_good_median_motion(self):
        center = np.array([511.5, 511.5])
        matrix = cv2.getRotationMatrix2D(tuple(center), 0., 1.0018)
        drift = cv2.warpAffine(NATIVE, matrix, (1024, 1024), borderMode=cv2.BORDER_REFLECT)
        stats = hr.pixel_check(ORIGINAL, drift)
        self.assertLess(stats["median_error_px"], .75)
        self.assertAlmostEqual(stats["relative_scale"], 1.0018, delta=.0002)
        self.assertEqual(stats["reason"], "pixel_scale_or_center_mismatch")


class ArchiveTests(_RigCase):
    def test_pilot_resumes_to_full_record_with_separate_check_audit(self):
        rig(self.root, "two", stamp=130)
        with patch.object(hr, "fixture", side_effect=SyntheticFixture) as launch:
            self.assertEqual(hr.collect(self.root, self.out, 1), 1)
            self.assertEqual(hr.verify_archive(self.root, self.out, 1), 1)
            self.assertEqual(hr.collect(self.root, self.out), 2)
            self.assertEqual(hr.verify_archive(self.root, self.out), 2)
            self.assertEqual(launch.call_count, 2)
            audit = self.out / "check" / "station.json"
            original = audit.read_bytes()
            audit.write_bytes(b"not sensor input")
            meta, image = hr.load_sensor(self.out/"sensor"/"station", self.row)
            self.assertEqual(meta["sensor_id"], "station")
            np.testing.assert_array_equal(image, NATIVE)
            self.assertEqual(hr.collect(self.root, self.out), 2)
            self.assertEqual(launch.call_count, 2)
            with self.assertRaisesRegex(ValueError, "modified render evidence"):
                hr.verify_archive(self.root, self.out)
            audit.write_bytes(original)
            path = self.out/"sensor"/"station"/"highres.json"
            path.write_bytes(path.read_bytes()+b" ")
            with self.assertRaisesRegex(ValueError, "modified"):
                hr.collect(self.root, self.out)

    def test_bounded_pairing_rejects_cherry_picked_resumption(self):
        self.rpc.image = np.roll(NATIVE, 8, axis=1)
        with patch.object(hr, "fixture", side_effect=SyntheticFixture) as launch:
            self.assertEqual(hr.collect(self.root, self.out, bounded=True), 0)
            self.assertEqual(hr.verify_archive(self.root, self.out, bounded=True), 0)
            freeze = json.loads((self.out/"eligibility.json").read_bytes())
            self.assertEqual(freeze["rejected"], ["station"])
            self.rpc.image = NATIVE
            self.assertEqual(hr.collect(self.root, self.out, bounded=True), 0)
            self.assertEqual(launch.call_count, 1)
            self.assertEqual(len((self.out/"capture.jsonl").read_bytes().splitlines()), 3)
            with self.assertRaisesRegex(ValueError, "incomplete native"):
                hr.verify_archive(self.root, self.out)
            (self.out/"eligibility.json").write_bytes(b"{}")
            with self.assertRaisesRegex(ValueError, "modified native registration"):
                hr.verify_archive(self.root, self.out, bounded=True)

    def test_bounded_capture_must_cover_every_opportunity(self):
        rig(self.root, "two", stamp=130)
        with patch.object(hr, "fixture", side_effect=SyntheticFixture):
            hr.collect(self.root, self.out, 1, bounded=True)
            with self.assertRaisesRegex(ValueError, "incomplete native"):
                hr.verify_archive(self.root, self.out, bounded=True)

    def test_failure_artifacts_are_separate_and_survive_retry(self):
        self.rpc.image = np.roll(NATIVE, 8, axis=1)
        with patch.object(hr, "fixture", side_effect=SyntheticFixture):
            with self.assertRaisesRegex(RuntimeError, "missing after retries"):
                hr.collect(self.root, self.out)
            self.assertFalse((self.out / "sensor" / "station").exists())
            self.assertEqual(len(list((self.out/"failed").glob("*/*.png"))), 3)
            self.assertEqual(len(list((self.out/"check"/"failed").glob("*/*.json"))), 3)
            self.rpc.image = NATIVE
            self.assertEqual(hr.collect(self.root, self.out), 1)
            self.assertEqual(hr.verify_archive(self.root, self.out), 1)
            records = [json.loads(line) for line in (self.out/"capture.jsonl").read_bytes().splitlines()]
            self.assertEqual([r["ok"] for r in records], [False, False, False, True])

    def test_recover_interrupted_publication_without_recapture(self):
        with patch.object(hr, "fixture", side_effect=SyntheticFixture) as launch:
            with patch.object(hr, "_publish", side_effect=OSError("interrupted")):
                with self.assertRaisesRegex(OSError, "interrupted"):
                    hr.collect(self.root, self.out)
            self.assertEqual(hr.collect(self.root, self.out), 1)
            self.assertEqual(hr.verify_archive(self.root, self.out), 1)
            self.assertEqual(launch.call_count, 1)

    def test_changed_source_and_session_must_not_resume(self):
        with patch.object(hr, "fixture", side_effect=SyntheticFixture):
            hr.collect(self.root, self.out)
            meta = self.root / "station" / "sensor.json"
            original = meta.read_bytes()
            meta.write_bytes(original+b" ")
            with self.assertRaisesRegex(ValueError, "source plan"):
                hr.collect(self.root, self.out)
            meta.write_bytes(original)
            session = next(self.out.glob("ue-*/reported.json"))
            session.write_bytes(session.read_bytes()+b" ")
            with self.assertRaisesRegex(ValueError, "modified session"):
                hr.collect(self.root, self.out)

    def test_no_command_issued_before_runtime_profile_validation(self):
        self.rpc.getSettingsString = lambda: json.dumps(settings())
        with patch.object(hr, "fixture", side_effect=SyntheticFixture), patch.object(hr, "locate") as setter:
            with self.assertRaisesRegex(RuntimeError, "unexpected running"):
                hr.collect(self.root, self.out)
            setter.assert_not_called()
            self.assertEqual(self.rpc.requests, [])


if __name__ == "__main__":
    unittest.main()
