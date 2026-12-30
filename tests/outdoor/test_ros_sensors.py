"""Synthetic, transport-free ROS message fixtures for the sensor boundary."""
from dataclasses import replace
import math
import struct
from types import SimpleNamespace as Msg
import unittest

import numpy as np

from adapters.ros.outdoor import SensorReader, SensorRig
from navigation_core.outdoor.ranging import estimate


START = 1_806_500_000_123_456_789
MID = START + 40_000_000
END = START + 80_000_000


def mount(x=0., y=0., z=0., rotation=None):
    result = np.eye(4)
    result[:3, 3] = (x, y, z)
    if rotation is not None:
        result[:3, :3] = rotation
    return result


def rig():
    return SensorRig(odom_parent="map", odom_child="base_link", lidar_frame="mid360",
                     optical_frame="camera_link_optical", enu_from_parent=mount(),
                     body_from_child=mount(), body_from_lidar=mount(),
                     body_from_optical=mount(rotation=[[1, 0, 0], [0, 0, 1], [0, -1, 0]]),
                     min_range_m=.15, max_range_m=70., max_age_ns=200_000_000,
                     max_pose_gap_ns=100_000_000, max_scan_ns=100_000_000,
                     uint16_unit_m=.001)


def header(frame, time, ros2=False):
    seconds, nanos = divmod(time, 10**9)
    stamp = Msg(sec=seconds, nanosec=nanos) if ros2 else Msg(secs=seconds, nsecs=nanos)
    return Msg(stamp=stamp, frame_id=frame)


def odom(time, x=0., yaw=0., sign=1., ros2=False):
    q = Msg(x=0., y=0., z=sign * math.sin(.5 * yaw), w=sign * math.cos(.5 * yaw))
    return Msg(header=header("map", time, ros2), child_frame_id="base_link",
               pose=Msg(pose=Msg(position=Msg(x=x, y=0., z=0.), orientation=q)))


def reader(config, poses=None, clock="fixture", now=END):
    if poses is None:
        poses = [odom(START), odom(END)]
    return SensorReader(config, poses, clock_id=clock, now_ns=now)


def custom(points, start=START):
    return Msg(header=header("mid360", start), timebase=start, lidar_id=0, point_num=len(points),
               points=[Msg(x=x, y=y, z=z, offset_time=t-start, reflectivity=100, tag=0x10, line=2)
                       for x, y, z, t in points])


def livox(source, packet):
    return source.livox(packet, lidar_id=0, accepted_tags={0x10})


def point_cloud(big=True):
    fields = [Msg(name=key, offset=offset, datatype=6 if key == "offset_time" else 7, count=1)
              for key, offset in (("z", 12), ("x", 8), ("offset_time", 16),
                                  ("y", 0), ("intensity", 4))]
    payload = bytearray(88)
    for i in range(4):
        struct.pack_into((">" if big else "<") + "ffffI", payload, 44 * (i // 2) + 20 * (i % 2),
                         5., 99., i + .5, -.25, i * 20_000_000)
    return Msg(header=header("mid360", START), height=2, width=2, point_step=20, row_step=44,
               fields=fields, is_bigendian=big, data=payload)


def camera_pair(stamp=END, ros2=False):
    frame = "camera_link_optical"
    k = [8., 0., 8., 0., 8., 6., 0., 0., 1.]
    rgb = Msg(header=header(frame, stamp, ros2), width=16, height=12, encoding="rgb8",
              step=50, data=bytes(600), is_bigendian=0)
    info = Msg(header=header(frame, stamp, ros2), width=16, height=12)
    if ros2:
        info.k, info.d = k, [0.] * 5
    else:
        info.K, info.D = k, [0.] * 5
    return rgb, info


def depth(encoding, stamp=END):
    is_uint = encoding == "16UC1"
    samples = np.full((12, 17), 2000 if is_uint else 2., dtype=">u2" if is_uint else "<f4")
    samples[0, 0] = 0
    return Msg(header=header("camera_link_optical", stamp), width=16, height=12,
               encoding=encoding, step=samples.strides[0], data=samples.tobytes(),
               is_bigendian=is_uint)


class CalibrationAndTimeTests(unittest.TestCase):
    def test_no_default_or_invalid_mounts(self):
        for key in ("body_from_lidar", "body_from_child", "body_from_optical", "enu_from_parent"):
            for bad in (None, np.eye(3), np.diag([-1., 1., 1., 1.]), np.full((4, 4), np.nan)):
                with self.assertRaises(ValueError):
                    replace(rig(), **{key: bad})
        raw = mount(1.)
        calibrated = replace(rig(), body_from_lidar=raw)
        raw[0, 3] = 0.
        self.assertEqual(calibrated.body_from_lidar[0, 3], 1.)
        self.assertFalse(calibrated.body_from_lidar.flags.writeable)
        with self.assertRaises(ValueError):
            replace(rig(), lidar_frame="map")

    def test_bad_pose_clock_frame_and_brackets_rejected(self):
        wrong = odom(START)
        wrong.child_frame_id = "imu"
        invalid = odom(START)
        invalid.pose.pose.orientation.w = 0.
        malformed = odom(START)
        malformed.header.stamp.nsecs = 10**9
        for sequence in ([], [wrong], [invalid], [malformed], [odom(END + 1)],
                         [odom(END), odom(END)], [odom(END), odom(START)],
                         [odom(START - 50_000_000), odom(END)], [odom(END - 200_000_001)]):
            with self.assertRaises(ValueError):
                reader(rig(), sequence)
        with self.assertRaisesRegex(ValueError, "unbracketed"):
            livox(reader(rig(), [odom(MID), odom(END)]), custom([(1., 0., 0., MID - 1)]))
        with self.assertRaisesRegex(ValueError, "unbracketed"):
            reader(rig(), [odom(START), odom(END - 1)]).target_view(
                *camera_pair(), box=(0, 0, 1000, 1000), intrinsics="K")

    def test_rotation_translation_and_lever_arm_at_each_firing(self):
        calibrated = replace(rig(), body_from_child=mount(.25), body_from_lidar=mount(1.25),
                             enu_from_parent=mount(10., 20., 1.))
        source = reader(calibrated, [odom(START), odom(END, 2., math.pi / 2., sign=-1.)])
        packet = custom([(2., 0., 0., time) for time in (START, MID, MID, END)])
        rays = livox(source, packet)
        a = math.sqrt(.5)
        np.testing.assert_allclose(rays.origins_enu,
                                   [[11., 20., 1.], [11.+a, 20.+a, 1.],
                                    [11.+a, 20.+a, 1.], [12., 21., 1.]])
        np.testing.assert_allclose(rays.cloud.points_enu,
                                   [[13., 20., 1.], [11.+3*a, 20.+3*a, 1.],
                                    [11.+3*a, 20.+3*a, 1.], [12., 23., 1.]], atol=1e-6)
        self.assertEqual(rays.cloud.stamp_ns, END)
        self.assertEqual(rays.stamps_ns.tolist(), [START, MID, MID, END])
        self.assertFalse(rays.origins_enu.flags.writeable)
        self.assertFalse(rays.stamps_ns.flags.writeable)
        groups = list(rays.map_groups())
        self.assertEqual([len(x.points_enu) for x in groups], [1, 2, 1])
        np.testing.assert_allclose(groups[0].origin, [11., 20., 1.])
        np.testing.assert_allclose(groups[-1].origin, rays.cloud.origin)

    def test_camera_uses_exposure_time_and_explicit_world_alignment(self):
        optical = rig().body_from_optical.copy()
        optical[0, 3] = 1.25
        alignment = mount(10., 20., 1., [[0, -1, 0], [1, 0, 0], [0, 0, 1]])
        calibrated = replace(rig(), body_from_child=mount(.25),
                             body_from_optical=optical, enu_from_parent=alignment)
        source = reader(calibrated, [odom(START), odom(END, 2., math.pi/2)])
        view = source.target_view(*camera_pair(MID), box=(0, 0, 1000, 1000), intrinsics="K")
        a = math.sqrt(.5)
        np.testing.assert_allclose(view.camera.origin, [10.-a, 21.+a, 1.])
        np.testing.assert_allclose(view.camera.optical_to_enu[:, 2], [-a, -a, 0.])

    def test_prior_scan_session_expires_even_with_current_pose(self):
        config = rig()
        old = livox(reader(config), custom([(2., 0., 0., END)]))
        later = END + 1_000_000_001
        current = reader(config, [odom(later)], now=later)
        with self.assertRaisesRegex(ValueError, "expired scan"):
            current.target_view(*camera_pair(later), box=(0, 0, 1000, 1000),
                                intrinsics="K", scans=[old])


class LaserMessageTests(unittest.TestCase):
    def test_livox_metadata_timing_and_ranges(self):
        source = reader(rig())
        for key, bad in (("point_num", 3), ("lidar_id", 5), ("timebase", START + 1)):
            packet = custom([(1., 2., 0., MID)])
            setattr(packet, key, bad)
            with self.assertRaises(ValueError):
                livox(source, packet)
        for key, bad in (("tag", 0), ("line", -1), ("reflectivity", 256), ("x", np.inf),
                         ("offset_time", -1), ("offset_time", True),
                         ("offset_time", 100_000_000), ("offset_time", 2.5)):
            packet = custom([(1., 2., 0., MID)])
            setattr(packet.points[0], key, bad)
            with self.assertRaises(ValueError):
                livox(source, packet)
        for points in ([], [(0., 0., 0., START)], [(71., 0., 0., START)], [(1., 0., 0., END+1)],
                       [(1., 0., 0., MID), (1., 0., 0., START)]):
            with self.assertRaises(ValueError):
                livox(source, custom(points))

    def test_organized_cloud_mixed_order_padded_rows_and_endianness(self):
        source = reader(rig())
        for big in (False, True):
            cloud = point_cloud(big)
            rays = source.point_cloud2(cloud, offset_field_ns="offset_time")
            cloud.data[:] = bytes(len(cloud.data))
            np.testing.assert_allclose(rays.cloud.points_enu, [[i+.5, 5., -.25] for i in range(4)])
            self.assertEqual(rays.stamps_ns.tolist(), [START+i*20_000_000 for i in range(4)])

    def test_single_time_cloud_and_invalid_layout(self):
        source = reader(rig())
        single = point_cloud()
        single.fields.pop(2)
        rays = source.point_cloud2(single, offset_field_ns=None)
        self.assertEqual(rays.cloud.stamp_ns, START)
        self.assertEqual(len(list(rays.map_groups())), 1)
        with self.assertRaisesRegex(ValueError, "undeclared"):
            source.point_cloud2(point_cloud(), offset_field_ns=None)
        for key, value in (("height", 0), ("width", 8), ("row_step", 39),
                           ("data", bytes(87)), ("point_step", 11), ("is_bigendian", 2)):
            packet = point_cloud()
            setattr(packet, key, value)
            with self.assertRaises(ValueError):
                source.point_cloud2(packet, offset_field_ns="offset_time")
        for key, value in (("name", "y"), ("offset", 1), ("offset", 18), ("count", 2),
                           ("datatype", 6)):
            packet = point_cloud()
            setattr(packet.fields[0], key, value)
            with self.assertRaises(ValueError):
                source.point_cloud2(packet, offset_field_ns="offset_time")

    def test_float64_cloud_and_sensor_frame_check(self):
        source = reader(rig())
        packet = Msg(header=header("mid360", START), height=1, width=1, point_step=24,
                     row_step=24, is_bigendian=False, data=struct.pack("<ddd", 3., -2., 1.),
                     fields=[Msg(name=name, offset=8*i, datatype=8, count=1)
                             for i, name in enumerate("xyz")])
        result = source.point_cloud2(packet, offset_field_ns=None)
        np.testing.assert_array_equal(result.cloud.points_enu, [[3., -2., 1.]])
        packet.header.frame_id = "map"
        with self.assertRaisesRegex(ValueError, "frame"):
            source.point_cloud2(packet, offset_field_ns=None)


class CameraAndViewTests(unittest.TestCase):
    box = (250, 125, 750, 875)

    def test_livox_full_packet_enters_ranging_and_depth_remains_optional(self):
        source = reader(rig())
        packet = custom([(-.5, 4., 0., START), (0., 4., 0., MID), (.5, 4., 0., END)])
        batch = livox(source, packet)
        view = source.target_view(*camera_pair(), box=self.box, scans=[batch], intrinsics="K")
        self.assertIsNone(view.depth_m)
        self.assertEqual(len(view.scans), 1)
        self.assertEqual(len(view.scans[0].points_enu), 3)
        self.assertEqual(estimate(view, "R3").range_m(view.camera), 4.)

    def test_padded_axial_depth_to_slant_and_message_spelling(self):
        for ros2 in (False, True):
            source = reader(rig(), [odom(START, ros2=ros2), odom(END, ros2=ros2)])
            for encoding in ("16UC1", "32FC1"):
                image = depth(encoding)
                image.header = header("camera_link_optical", END, ros2=ros2)
                view = source.target_view(*camera_pair(ros2=ros2), box=self.box, intrinsics="K",
                                          depth=image)
                self.assertEqual(view.camera.stamp_ns, END)
                self.assertTrue(np.isnan(view.depth_m[0, 0]))
                self.assertAlmostEqual(view.depth_m[6, 12], math.sqrt(5.), places=6)
                self.assertAlmostEqual(estimate(view, "R7").range_m(view.camera), 2.)

    def test_calibration_and_depth_pairing_rejections(self):
        source = reader(rig())
        rgb, info = camera_pair()
        info.D[0] = .1
        with self.assertRaisesRegex(ValueError, "distorted"):
            source.target_view(rgb, info, self.box, intrinsics="K")
        info.P = [8., 0., 8., 0., 0., 8., 6., 0., 0., 0., 1., 0.]
        self.assertEqual(source.target_view(rgb, info, self.box, intrinsics="P").camera.width, 16)
        info.P[3] = 1.
        with self.assertRaises(ValueError):
            source.target_view(rgb, info, self.box, intrinsics="P")
        rgb, info = camera_pair()
        for frame in (depth("32FC1", END - 1), depth("mono16")):
            with self.assertRaises(ValueError):
                source.target_view(rgb, info, self.box, intrinsics="K", depth=frame)
        no_unit = reader(replace(rig(), uint16_unit_m=None))
        with self.assertRaisesRegex(ValueError, "unit"):
            no_unit.target_view(rgb, info, self.box, intrinsics="K", depth=depth("16UC1"))
        info.header.frame_id = "unregistered"
        with self.assertRaisesRegex(ValueError, "frame"):
            source.target_view(rgb, info, self.box, intrinsics="K")

    def test_packet_must_have_ended_before_exposure_and_share_the_same_session(self):
        config = rig()
        source = reader(config)
        batch = livox(source, custom([(1., 0., 0., MID), (2., 0., 0., END)]))
        for target, stamp, frames in ((source, END-1, [batch]), (source, END, [batch, batch]),
                                      (reader(config, clock="reset"), END, [batch]),
                                      (reader(rig()), END, [batch])):
            with self.assertRaises(ValueError):
                target.target_view(*camera_pair(stamp), box=self.box, intrinsics="K", scans=frames)

    def test_camera_size_time_binning_and_roi_cannot_be_assumed(self):
        source = reader(rig())
        for key, bad in (("height", 13), ("binning_x", 2),
                         ("roi", Msg(x_offset=2, y_offset=0, width=16, height=12)),
                         ("header", header("camera_link_optical", END - 1))):
            rgb, info = camera_pair()
            setattr(info, key, bad)
            with self.assertRaises(ValueError):
                source.target_view(rgb, info, self.box, intrinsics="K")


if __name__ == "__main__":
    unittest.main()
