"""Compare the actual consumer functions with synthetic packets. No devices or motion."""
from dataclasses import replace
import unittest

import numpy as np

from adapters.airsim import ego, rolling
from adapters.airsim.exposure import exposure as air_exposure
from adapters.airsim.geometry import FRD_FLU, Registration, optical
from adapters.airsim.lidar import Scan
from adapters.airsim.lidar_bridge import sensor_pose
from adapters.airsim.map_replay import airsim_session, offer_airsim
from adapters.airsim.outdoor import points_flu
from adapters.ros.map_tap import MapTap
from adapters.ros.outdoor import SensorReader
from navigation_core.outdoor import approach, foreground, ranging
from navigation_core.outdoor.contracts import CameraModel, TargetView
from navigation_core.trajectory import TrajectoryBuffer
from tools.outdoor import video
from tools.outdoor.map_window import compiled_window, offline_grid
from tests.outdoor.test_exposure import LINK, QUERY, advice, packet
from tests.outdoor.test_map_tap import Feed, config
from tests.outdoor.test_rolling import packet as spline
from tests.outdoor.test_ros_sensors import END, MID, START, camera_pair, custom, depth, mount, odom, rig
from tools.outdoor.sensors import K256, K512


HEIGHT = .39
BOX = (375, 375, 625, 625)


def _scan(points):
    """Apply even the simulated raw FRD layout and angular checks to the common fixture."""
    return points_flu((np.asarray(points)@FRD_FLU).ravel())


def _view(first=MID, last=MID):
    # A flat measured patch in front of a wall, sampled at different densities.
    xyz = _scan([(1.+z, -u*z/256., -v*z/256.-HEIGHT)
                 for a, b, step, z in ((-96, 97, 8, 26.), (-24, 25, 12, 12.))
                 for u in range(a, b, step) for v in range(a, b, step) if v >= -32])
    if first != last:
        xyz = np.roll(xyz, 25, axis=0)  # the sole recent return is on the back wall
    local, axes = np.zeros(3), np.eye(3)
    delta = [10., 20., 4.]
    frame = Registration(local, 0., delta, 0.)
    scan = Scan(last, last, local, axes, xyz)
    camera, clouds, meta = video.assemble(frame, (local, axes), (scan,), HEIGHT, END)
    offset, rotation = optical(local, axes, 0)
    cfg = replace(rig(), enu_from_parent=mount(*delta), body_from_lidar=mount(z=HEIGHT),
                  body_from_optical=mount(*offset, rotation=rotation))
    times = sorted({first, last, END, *range(first, END, 80_000_000)})
    source = SensorReader(cfg, [odom(t) for t in times], clock_id="fixture", now_ns=END)
    measured = [(*p, first) for p in xyz.tolist()]
    measured[-1] = (*xyz[-1].tolist(), last)
    batch = source.livox(custom(measured, first), lidar_id=0, accepted_tags=[16])
    rgb, info = camera_pair()
    rgb.height = info.height = rgb.width = info.width = 512
    rgb.step = 512*3
    rgb.data = np.random.default_rng(10).integers(0, 256, (512, 512, 3), dtype=np.uint8).tobytes()
    info.K = camera.K.ravel().tolist()
    observed = source.exposure(rgb, info, clock=LINK, intrinsics="K", scans=[batch])
    return observed, TargetView(camera, BOX, clouds), meta


class SensorConsumers(unittest.TestCase):
    def test_video_raw_flu_and_livox_go_through_actual_consumers(self):
        observed, view, meta = _view()
        sim = air_exposure(view.camera, meta["body"], meta["rotation"], observed.bgr,
                           clock=LINK, scans=view.scans)
        self.assertIs(video.estimate, foreground.estimate)
        self.assertIs(video.observation, approach.observation)
        self.assertNotEqual(sim.exposure_sha, observed.exposure_sha)
        np.testing.assert_array_equal(observed.sweeps[0].cloud.points_enu, view.scans[0].points_enu)
        np.testing.assert_array_equal(observed.camera.origin, view.camera.origin)
        for frame in (sim, observed):
            rec = packet(frame, box=BOX)
            for mode in ("R1", "R2", "R3", "R4", "R5", "R7", "F1", "F1C"):
                if mode.startswith("F"):
                    old = foreground.estimate(view, observed.bgr if mode == "F1C" else None)
                else:
                    old = ranging.estimate(view, mode)
                self.assertEqual(frame.measure(rec, mode=mode, request_sha=QUERY), old)
            proposed = advice(frame, rec)
            result = video.estimate(view)
            self.assertEqual(proposed.range_m, 12.)
            self.assertEqual(proposed.measurement, result)
            self.assertEqual(list(proposed.observation_enu), video.observation(view.camera, meta["body"], result))
            self.assertEqual(proposed.observation_enu, (19., 20., 4.))
        with self.assertRaisesRegex(ValueError, "bound"):
            observed.measure(packet(sim, box=BOX), mode="F1", request_sha=QUERY)

    def test_historical_viewpoint_geometry_is_not_current_authority(self):
        frame, view, meta = _view()
        old = video.estimate(view)
        point = video.observation(view.camera, meta["body"], old)
        late = advice(frame, packet(frame, box=BOX), monotonic_ns=LINK.received_mono_ns+250_000_000)
        self.assertEqual(point, [19., 20., 4.])
        self.assertEqual(late.measurement, old)
        self.assertIsNone(late.observation_enu)
        self.assertEqual(late.reason, "expired_or_different_session")

    def test_document_frozen_packet_end_age_even_for_older_beam_support(self):
        # This is a compatibility observation. The policy still reasons about
        # scan age; the metadata preserves the older physical firing stamps.
        frame, _, _ = _view(END-240_000_000, END-180_000_000)
        sweep = frame.sweeps[0]
        self.assertEqual(frame.camera.stamp_ns-int(sweep.stamps_ns[0]), 240_000_000)
        self.assertEqual(frame.camera.stamp_ns-sweep.cloud.stamp_ns, 180_000_000)
        self.assertEqual(np.count_nonzero(sweep.stamps_ns == sweep.cloud.stamp_ns), 1)
        target = sweep.cloud.points_enu[:, 0] == 23.
        self.assertEqual(int(np.count_nonzero(target)), 25)
        self.assertTrue(np.all(sweep.stamps_ns[target] == END-240_000_000))
        result = frame.measure(packet(frame, box=BOX), mode="F1", request_sha=QUERY)
        self.assertEqual(result.range_m(frame.camera), 12.)
        self.assertGreater(result.support, 1)
        self.assertTrue(all(not hasattr(obj, "follow_route") for obj in (frame, result, MapTap, SensorReader)))

    def test_same_plane_two_pixel_grids_are_not_identical_depth_evidence(self):
        # Camera-frame plane Z + 0.05 X = d. Render independently on each native grid.
        source = SensorReader(rig(), [odom(START), odom(END)], clock_id="fixture", now_ns=END)
        rgb, info = camera_pair()
        rgb.height = rgb.width = info.height = info.width = 512
        rgb.step, rgb.data, info.K = 1536, bytes(512*1536), K512.ravel().tolist()
        image = depth("16UC1")
        image.height = image.width = 512
        image.step = 1024
        for d in (2., 4.):
            x = (np.arange(512)-K512[0, 2])/K512[0, 0]
            mm = np.rint(d*1000./(1.+.05*x))
            image.data = np.broadcast_to(mm, (512, 512)).astype(">u2").tobytes()
            real = source.exposure(rgb, info, clock=LINK, intrinsics="K",
                                   depth=image, depth_info=info, depth_registered=True)
            camera = real.camera
            native = CameraModel(END, 256, 256, K256, camera.origin, camera.optical_to_enu, camera.name)
            u, v = np.meshgrid(*[(np.arange(256)-K256[i, 2])/K256[i, i] for i in range(2)])
            slant = d*np.sqrt(1.+u*u+v*v)/(1.+.05*u)
            sim = air_exposure(camera, np.zeros(3), np.eye(3), real.bgr, clock=LINK,
                               native_camera=native, slant_m=slant, depth_registered=True)
            result = [frame.measure(packet(frame, box=BOX), mode="R7", request_sha=QUERY)
                      for frame in (real, sim)]
            if d > 3.:
                self.assertTrue(all(est.surface_enu is None for est in result))
            else:
                self.assertTrue(all(est.source == "near_depth" for est in result))
                self.assertNotEqual(result[0].support, result[1].support)
                delta = np.linalg.norm(np.subtract(result[0].surface_enu, result[1].surface_enu))
                self.assertTrue(0. < delta < .02)

    def test_same_numeric_rig_cannot_join_batches_from_separate_readers_implicitly(self):
        cfg = config()
        other = replace(cfg, rig=replace(cfg.rig))
        self.assertEqual(other.session, cfg.session)
        a, b = [SensorReader(c.rig, [odom(START), odom(END)], clock_id=c.clock_id, now_ns=END)
                for c in (cfg, other)]
        scan = a.livox(custom([(3., 0., 0., MID)], MID), lidar_id=0, accepted_tags=[16])
        with self.assertRaisesRegex(ValueError, "mixed calibration"):
            b.exposure(*camera_pair(), clock=replace(LINK, clock_id=cfg.clock_id),
                       intrinsics="K", scans=[scan])


class MapConsumers(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.native = compiled_window()
        cls.exe = cls.native.__enter__()

    @classmethod
    def tearDownClass(cls):
        cls.native.__exit__(None, None, None)

    def compare(self, *, moving, shift):
        body, center = np.array([.5, .25, 0.]), np.array([.5, .25, -1.45])
        points = _scan([(2., 0., 0.), (2., .31, 0.), (2., -.25, 0.), (-1.8, 0., 0.),
                        (0., 1.5, 0.), (0., -1.5, 0.), (2.8, -.2, -.21), (1.8, .2, -.2)])
        f = Feed()
        cfg = config()
        model = replace(cfg.rig, body_from_lidar=mount(z=HEIGHT), enu_from_parent=mount(*(-center)))
        cfg = replace(cfg, rig=model)
        with offline_grid(self.exe, cfg.geometry, cfg.session) as ros:
            tap = MapTap(cfg, ros, f.clock)
            for k, stamp in enumerate((START, END)):
                f.t = stamp
                sample = f.pose(stamp)
                delta = .45 if moving and k == 0 else 0.
                sample.pose = odom(stamp, body[0]-delta, delta).pose
                sample.pose.pose.position.y = body[1]
                tap.pose(sample)
            first = START if moving else END
            times = np.linspace(0, END-first, len(points), dtype=np.int64)
            msg = custom([(*p, first+int(t)) for p, t in zip(points.tolist(), times)], first)
            msg.header.seq, msg._connection_header = 2, f.link
            tap.scan(msg)
            live = tap.step()[0].snapshot
        scan = Scan(END, END, body, np.eye(3), points)
        expected, axes = sensor_pose(scan, center, HEIGHT)
        prepared = replace(scan, body=body-center) if shift else scan
        if shift:
            np.testing.assert_array_equal(prepared.body+HEIGHT*axes[:, 2], expected)
        source = airsim_session("sim", HEIGHT, cfg.min_interval_ns)
        # AirSim exposes one end-of-packet pose; never infer a firing schedule for it.
        meta = replace(live.packet, start_ns=END)
        with offline_grid(self.exe, cfg.geometry, source) as world:
            fixed = offer_airsim(world, prepared, meta, clock_id="sim", height=HEIGHT,
                                 min_interval_ns=cfg.min_interval_ns, confirmed=True)
        return live, fixed

    def test_same_physical_snapshot_aligns_only_after_center_translation(self):
        live, fixed = self.compare(moving=False, shift=True)
        self.assertEqual((live.lo, live.shape, live.rays_sha), (fixed.lo, fixed.shape, fixed.rays_sha))
        self.assertEqual(live.data, fixed.data)
        live, fixed = self.compare(moving=False, shift=False)
        self.assertNotEqual(live.lo, fixed.lo)
        self.assertNotEqual(live.rays_sha, fixed.rays_sha)

    def test_a_single_pose_cannot_emulate_moving_origins(self):
        live, fixed = self.compare(moving=True, shift=True)
        self.assertEqual((live.lo, live.shape), (fixed.lo, fixed.shape))
        self.assertEqual((live.groups, fixed.groups), (8, 1))
        self.assertNotEqual(live.data, fixed.data)
        self.assertGreater(np.count_nonzero((live.cells & 7) != (fixed.cells & 7)), 0)


class RecordedSplineMath(unittest.TestCase):
    def test_goal_identity_and_restart_are_independent_of_route_generation(self):
        # Pure function replay of two synthetic EGO packets. No controller,
        # vehicle object, ROS I/O, EGO request, or actuator is instantiated.
        a, b = spline(7, 1, 10., 0.), spline(7, 2, 11., .5)
        self.assertLess(max(rolling.handover(a, b)), 1e-10)
        curve = ego.trajectory(a, 0.)
        self.assertEqual(curve.goal_generation, a.goal_id)
        player = TrajectoryBuffer()
        player.begin(a.mission_id, 1, a.planner_session_id)
        self.assertFalse(player.accept(curve, 10.))
        player.begin(a.mission_id, a.goal_id, a.planner_session_id)
        self.assertTrue(player.accept(curve, 10.))
        np.testing.assert_allclose(player.sample(11.).position, rolling.curve(a).evaluate(1.))
        self.assertFalse(player.accept(curve, 11.))
        self.assertIsNone(player.sample(10.))
        self.assertEqual(player.reason, "clock_reset")
