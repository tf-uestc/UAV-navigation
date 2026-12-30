"""Synthetic sensor packets only. No drivers, network, flight or external files."""
from dataclasses import FrozenInstanceError, replace
from hashlib import sha256
from types import SimpleNamespace as Msg
import unittest

import numpy as np

from adapters.airsim.exposure import exposure as simulated
from navigation_core.outdoor import foreground, ranging
from navigation_core.outdoor.contracts import TargetView
from navigation_core.outdoor.exposure import CaptureClock, Detection
from tests.outdoor.test_ros_sensors import (
    END, MID, START, camera_pair, custom, depth, header, livox, mount, odom, point_cloud,
    reader, rig,
)


QUERY = sha256(b"offline-request").hexdigest()
BOX = (250, 125, 750, 875)
LINK = CaptureClock(clock_id="fixture", hardware_ns=END-2000, correction_ns=2000,
                    error_bound_ns=10, max_error_ns=20, now_ns=END,
                    max_age_ns=200_000_000, received_mono_ns=123456789)


def packet(cam, *, box=BOX):
    return Detection(cam.exposure_sha, QUERY, box, "ok" if box is not None else "not_found")


def capture(source=None, *, images=None, **kwargs):
    if source is None:
        source = reader(rig())
    kwargs.setdefault("clock", LINK)
    kwargs.setdefault("intrinsics", "K")
    return source.exposure(*(images or camera_pair()), **kwargs)


def advice(frame, reply, **kwargs):
    times = dict(clock_id="fixture", now_ns=END, monotonic_ns=LINK.received_mono_ns)
    return frame.suggest(reply, request_sha=QUERY, **dict(times, **kwargs))


def depth_frame(kind="16UC1", *, far=False):
    image = depth(kind)
    pixels = np.frombuffer(image.data, dtype=">u2" if kind == "16UC1" else "<f4").copy().reshape(12, 17)
    change = 1 if kind == "16UC1" else .001
    pixels[:, 5:7] += change
    if far:
        pixels *= 2
    image.data = bytearray(pixels.tobytes())
    return image


class CaptureTests(unittest.TestCase):
    def test_rgb_rows_are_bound_before_conversion_and_frozen(self):
        rgb, info = camera_pair()
        rgb.data = bytearray(rgb.data)
        rgb.data[:3] = bytes([6, 16, 42])
        rgb.data[50:53] = bytes([8, 2, 64])
        first = capture(images=(rgb, info))
        self.assertEqual(first.raw_sha, sha256(rgb.data).hexdigest())
        self.assertTrue(first.bgr.flags.c_contiguous)
        self.assertEqual(first.bgr[:2, 0].tolist(), [[42, 16, 6], [64, 2, 8]])
        rgb.data[49] = 255  # row padding must change the source identity, not any pixel
        other = capture(images=(rgb, info))
        np.testing.assert_array_equal(first.bgr, other.bgr)
        self.assertNotEqual(first.exposure_sha, other.exposure_sha)
        rgb.data[0] = 112
        info.K[0] = 41.
        self.assertEqual(first.bgr[0, 0, 2], 6)
        self.assertEqual(first.camera.K[0, 0], 8.)
        with self.assertRaises(ValueError):
            first.bgr.setflags(write=True)
        with self.assertRaises(FrozenInstanceError):
            first.raw_sha = QUERY
        with self.assertRaisesRegex(ValueError, "not bound"):
            first.measure(packet(other), request_sha=QUERY, mode="R3")
        other.bgr.dtype = np.int8
        with self.assertRaisesRegex(ValueError, "not bound"):
            other.measure(packet(other), request_sha=QUERY, mode="R3")

    def test_bgr_ros2_and_malformed_layout_calibration_and_clocks(self):
        rgb, info = camera_pair(ros2=True)
        rgb.encoding = "bgr8"
        rgb.data = bytes([9, 8, 7])+rgb.data[3:]
        rgb.is_bigendian = 1
        self.assertEqual(capture(images=(rgb, info)).bgr[0, 0].tolist(), [9, 8, 7])
        for k, value in (("encoding", "mono8"), ("step", 47), ("data", rgb.data[:-1]),
                         ("header", header("wrong_optical", END))):
            with self.subTest(k=k), self.assertRaises(ValueError):
                capture(images=(Msg(**dict(vars(rgb), **{k: value})), info))
        for k, value in (("d", [.1]), ("binning_x", 2), ("header", header("camera_link_optical", MID)),
                         ("roi", Msg(x_offset=1, y_offset=0, width=16, height=12))):
            with self.subTest(k=k), self.assertRaises(ValueError):
                capture(images=(rgb, Msg(**dict(vars(info), **{k: value}))))
        for change in (dict(clock_id="reset"), dict(error_bound_ns=21), dict(hardware_ns=END),
                       dict(now_ns=END+1), dict(correction_ns=2000.), dict(max_age_ns=2*10**9),
                       dict(received_mono_ns=True), dict(max_error_ns=-1)):
            with self.subTest(change=change), self.assertRaises(ValueError):
                capture(clock=replace(LINK, **change))

    def test_motion_retains_firing_origins_and_bracketed_exposure_pose(self):
        source = reader(rig(), [odom(START), odom(END, x=2.)])
        batch = livox(source, custom([(3., 0., 0., START), (4., 0., 0., MID)]))
        clock = replace(LINK, hardware_ns=MID-2000)
        frame = capture(source, images=camera_pair(MID), clock=clock, scans=[batch])
        np.testing.assert_array_equal(frame.enu_from_body[:3, 3], [1., 0., 0.])
        first = frame.sweeps[0]
        np.testing.assert_array_equal(first.stamps_ns, [START, MID])
        np.testing.assert_array_equal(first.origins_enu, [[0., 0., 0.], [1., 0., 0.]])
        batch.cloud.points_enu.setflags(write=True)
        batch.cloud.points_enu[:] = 0
        np.testing.assert_array_equal(first.cloud.points_enu[:, 0], [3., 5.])
        with self.assertRaises(ValueError):
            replace(first, stamps_ns=np.array([MID, MID]))
        with self.assertRaises(ValueError):
            replace(first, stamps_ns=np.array([MID+1, MID]))

    def test_projection_requires_valid_rectification_in_calibrated_axes(self):
        rgb, info = camera_pair(ros2=True)
        info.p = np.c_[np.asarray(info.k).reshape(3, 3), np.zeros(3)].ravel()
        info.r = np.eye(3).ravel()
        info.d = [.04]  # calibration of the pre-rectified sensor
        frame = capture(images=(rgb, info), intrinsics="P")
        np.testing.assert_array_equal(frame.camera.K.ravel(), info.k)
        bad = Msg(**dict(vars(info), r=np.diag([-1., -1., 1.]).ravel()))
        with self.assertRaisesRegex(ValueError, "optical axes"):
            capture(images=(rgb, bad), intrinsics="P")
        frame = capture(images=(rgb, info), intrinsics="P", depth=depth_frame(),
                        depth_registered=True, depth_info=bad)
        self.assertIsNone(frame.depth)
        self.assertIn("optical axes", frame.depth_error)
        info.p[3] = 1.
        with self.assertRaises(ValueError):
            capture(images=(rgb, info), intrinsics="P")

    def test_same_session_registered_batch_must_still_fit_scan_interval(self):
        limit = END - MID
        source = reader(replace(rig(), max_scan_ns=limit))
        good = livox(source, custom([(3., 0., 0., MID+1), (4., 0., 0., END)], MID+1))
        self.assertEqual(capture(source, scans=[good]).sweeps[0].stamps_ns[0], MID+1)
        for span in (limit, limit+1, 10**9):
            wrong = replace(good, stamps_ns=np.array([END-span, END]))
            with self.subTest(span=span), self.assertRaisesRegex(ValueError, "registered firing span"):
                capture(source, scans=[wrong])

    def test_reject_foreign_sessions_future_scans_and_unbracketed_pose(self):
        source = reader(rig())
        old = reader(source.rig, clock="reboot")
        batch = livox(source, custom([(3., 0., 0., START), (4., 0., 0., END)]))
        for wrong in (old, reader(rig())):
            with self.assertRaises(ValueError):
                capture(wrong, clock=replace(LINK, clock_id=wrong.clock_id), scans=[batch])
        with self.assertRaises(ValueError):
            capture(source, images=camera_pair(MID), scans=[batch], clock=replace(LINK, hardware_ns=MID-2000))
        with self.assertRaises(ValueError):
            capture(source, scans=[batch, batch])
        with self.assertRaisesRegex(ValueError, "unbracketed"):
            capture(reader(rig(), [odom(START), odom(MID)]))
        for big in (False, True):
            data = source.point_cloud2(point_cloud(big), offset_field_ns="offset_time")
            frame = capture(source, scans=[data])
            np.testing.assert_array_equal(frame.sweeps[0].stamps_ns, data.stamps_ns)

    def test_detection_is_specific_to_epoch_calibration_pose_and_request(self):
        source = reader(rig())
        frame = capture(source)
        reply = packet(frame)
        info = camera_pair()
        info[1].K[0] = 8.01
        alt = replace(rig(), body_from_optical=mount(.01, rotation=rig().body_from_optical[:3,:3]))
        for other in (capture(reader(rig(), clock="new"), clock=replace(LINK, clock_id="new")),
                      capture(reader(alt)), capture(images=info),
                      capture(reader(rig(), [odom(START), odom(END, x=.1)])),
                      capture(source, clock=replace(LINK, received_mono_ns=LINK.received_mono_ns+1))):
            with self.assertRaisesRegex(ValueError, "not bound"):
                other.measure(reply, request_sha=QUERY, mode="F1")
        with self.assertRaisesRegex(ValueError, "not bound"):
            frame.measure(reply, request_sha="a"*64, mode="R3")
        with self.assertRaisesRegex(ValueError, "not bound"):
            advice(frame, replace(reply, request_sha="a"*64))
        with self.assertRaises(ValueError):
            replace(reply, box=(0, 0, 1001, 900))
        with self.assertRaises(ValueError):
            replace(reply, box=(True, 0, 99, 900))
        with self.assertRaises(ValueError):
            replace(reply, status="not_found")
        for mode in ("R6", "F11", "F12"):
            with self.assertRaises(ValueError):
                frame.measure(reply, request_sha=QUERY, mode=mode)
        box = list(BOX)
        detection = packet(frame, box=box)
        box[0] = 99
        self.assertEqual(detection.box, BOX)
        frame.camera.origin.setflags(write=True)
        frame.camera.origin[0] = .01
        with self.assertRaisesRegex(ValueError, "not bound"):
            frame.measure(reply, request_sha=QUERY, mode="F1")

    def test_empty_capture_preserves_structured_rejections(self):
        frame = capture()
        missing = packet(frame, box=None)
        self.assertEqual(frame.sweeps, ())
        for mode in ("R1", "R2", "R3", "R4", "R5", "F1", "F1C"):
            out = frame.measure(packet(frame), request_sha=QUERY, mode=mode)
            self.assertIsNone(out.surface_enu)
            self.assertEqual(out.reason, "no_scan")
        self.assertEqual(frame.measure(missing, request_sha=QUERY, mode="R7").reason, "not_found")
        self.assertIsNone(advice(frame, missing).observation_enu)


class DepthTests(unittest.TestCase):
    def test_native_big_endian_uint16_and_float32_slant_match_original_r7(self):
        for kind in ("16UC1", "32FC1"):
            source = reader(rig())
            rgb, info = camera_pair()
            image = depth_frame(kind)
            frame = capture(source, images=(rgb, info), depth=image, depth_registered=True, depth_info=info)
            self.assertIsNone(frame.depth_error)
            self.assertTrue(np.isnan(frame.depth.slant_m[0, 0]))
            self.assertAlmostEqual(frame.depth.slant_m[6, 9], 2.*np.hypot(1., 1./8.), places=6)
            view = source.target_view(rgb, info, BOX, intrinsics="K", depth=image)
            out = frame.measure(packet(frame), request_sha=QUERY, mode="R7")
            self.assertEqual(out, ranging.estimate(view, "R7"))
            self.assertEqual(out.source, "near_depth")
            image.data[:] = b"\0"*len(image.data)
            self.assertEqual(out, frame.measure(packet(frame), request_sha=QUERY, mode="R7"))
            self.assertIsNone(frame.measure(packet(frame), request_sha=QUERY, mode="R3").surface_enu)
            other = simulated(frame.camera, [0, 0, 0], np.eye(3), frame.bgr, clock=LINK,
                              native_camera=frame.camera, slant_m=view.depth_m, depth_registered=True)
            self.assertEqual(other.measure(packet(other), request_sha=QUERY, mode="R7"), out)

    def test_failed_or_unconfirmed_depth_never_displaces_laser(self):
        source = reader(rig())
        batch = livox(source, custom([(-.5, 4., 0., START), (0., 4., 0., MID), (.5, 4., 0., END)]))
        altered = camera_pair()[1]
        altered.K[0] += 1.
        wrong = depth_frame()
        wrong.header.frame_id = "other_optical"
        invalid = depth_frame()
        invalid.data[:] = b"\0"*len(invalid.data)
        for options in (dict(depth=depth_frame(), depth_registered=False),
                        dict(depth=depth_frame(), depth_registered=1),
                        dict(depth=depth_frame(), depth_info=altered),
                        dict(depth=wrong), dict(depth=invalid), dict(depth=depth("16UC1")),
                        dict(depth=depth("32FC1")), dict(depth=depth("16UC1", MID)), dict(depth=object())):
            frame = capture(source, scans=[batch], **dict({"depth_registered": True}, **options))
            self.assertIsNone(frame.depth)
            self.assertTrue(frame.depth_error)
            r3 = frame.measure(packet(frame), request_sha=QUERY, mode="R3")
            self.assertEqual(r3.range_m(frame.camera), 4.)
            self.assertEqual(frame.measure(packet(frame), request_sha=QUERY, mode="R7"), r3)
        frame = capture(depth=depth_frame(far=True), depth_registered=True)
        self.assertIsNone(frame.measure(packet(frame), request_sha=QUERY, mode="R7").surface_enu)
        unscaled = capture(reader(replace(rig(), uint16_unit_m=None)), depth=depth_frame(), depth_registered=True)
        self.assertIsNone(unscaled.depth)
        self.assertIn("unit", unscaled.depth_error)


class SharedExposureTests(unittest.TestCase):
    def setUp(self):
        optical = [[0., 0., 1.], [-1., 0., 0.], [0., -1., 0.]]
        cfg = replace(rig(), body_from_optical=mount(1., rotation=optical), body_from_lidar=mount(z=.39))
        src = reader(cfg)
        pts = [(1.+z, -u*z/256., -v*z/256.-.39, MID)
               for lo, hi, step, z in ((-96, 97, 8, 26.), (-24, 25, 12, 12.))
               for u in range(lo, hi, step) for v in range(lo, hi, step)]
        scan = livox(src, custom(pts, MID))
        rgb, info = camera_pair()
        rgb.height = info.height = rgb.width = info.width = 512
        rgb.step = 3*512
        rgb.data = np.random.default_rng(8).integers(0, 256, (512, 512, 3), dtype=np.uint8).tobytes()
        info.K = [256., 0., 255.5, 0., 256., 255.5, 0., 0., 1.]
        self.ros = capture(src, images=(rgb, info), scans=[scan])
        self.sim = simulated(self.ros.camera, np.zeros(3), np.eye(3), self.ros.bgr, scans=[scan.cloud], clock=LINK)
        self.box = (375, 375, 625, 625)
        self.view = TargetView(self.ros.camera, self.box, (scan.cloud,))

    def test_public_snapshot_checks_first_firing_even_when_final_return_is_fresh(self):
        frame = self.ros
        scan = frame.sweeps[0]
        def rebuild(first):
            stamps = scan.stamps_ns.copy()
            stamps[:-1] = first
            return replace(frame, sweeps=(replace(scan, stamps_ns=stamps),),
                           data=frame.bgr[:, :, ::-1].tobytes())
        at_limit = rebuild(frame.camera.stamp_ns-10**9)
        self.assertEqual(at_limit.sweeps[0].cloud.stamp_ns, MID)
        for first in (frame.camera.stamp_ns-10**9-1, 1):
            with self.subTest(first=first), self.assertRaisesRegex(ValueError, "expired sweep"):
                rebuild(first)

    def test_all_supported_estimators_match_original_inputs_and_body_geometry(self):
        expected = {mode: ranging.estimate(self.view, mode) for mode in ("R1", "R2", "R3", "R4", "R5", "R7")}
        expected.update(F1=foreground.estimate(self.view), F1C=foreground.estimate(self.view, self.ros.bgr))
        for frame in (self.ros, self.sim):
            reply = packet(frame, box=self.box)
            for mode, original in expected.items():
                with self.subTest(source=frame.encoding, mode=mode):
                    self.assertEqual(frame.measure(reply, request_sha=QUERY, mode=mode), original)
            proposal = advice(frame, reply)
            self.assertEqual(proposal.measurement, expected["F1"])
            self.assertEqual(proposal.observation_enu, (9., 0., 0.))
            self.assertEqual(proposal.range_m, 12.)
            self.assertFalse(hasattr(frame, "follow_route"))
            self.assertFalse(hasattr(frame, "publish"))
        with self.assertRaisesRegex(ValueError, "not bound"):
            advice(self.ros, packet(self.sim, box=self.box))

    def test_delayed_detection_gives_historical_range_but_no_current_advice(self):
        frame = self.ros
        reply = packet(frame, box=self.box)
        age = LINK.max_age_ns - LINK.error_bound_ns
        self.assertIsNotNone(advice(frame, reply, now_ns=END+age).observation_enu)
        for flags in (dict(now_ns=END+age+1), dict(monotonic_ns=LINK.received_mono_ns+age+1),
                      dict(clock_id="restarted"), dict(now_ns=END-1), dict(monotonic_ns=1)):
            value = advice(frame, reply, **flags)
            self.assertEqual(value.measurement, frame.measure(reply, request_sha=QUERY, mode="F1"))
            self.assertEqual(value.range_m, 12.)
            self.assertEqual(value.reason, "expired_or_different_session")
            self.assertIsNone(value.observation_enu)
        archive = simulated(frame.camera, [0, 0, 0], np.eye(3), frame.bgr,
                            clock=replace(LINK, received_mono_ns=None), scans=[self.view.scans[0]])
        frozen = advice(archive, packet(archive, box=self.box))
        self.assertIsNone(frozen.observation_enu)
        self.assertEqual(frozen.range_m, 12.)
