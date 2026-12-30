"""End-to-end synthetic packets and an independent, exhaustive segment/cell oracle."""
from dataclasses import asdict, replace
from hashlib import sha256
import json
import math
from pathlib import Path
import shutil
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from adapters.airsim.lidar import Scan
from adapters.airsim.map_replay import airsim_session, offer_airsim
from adapters.ros.map_replay import livox_session, offer_livox
from navigation_core.outdoor.contracts import Cloud, GroupedMapSink
from navigation_core.outdoor.map_delta import changed_rows
from navigation_core.outdoor.map_replay import ADMIT_NS, Geometry, Packet, Session
from navigation_core.outdoor.mapping import offer_scan
from tests.outdoor.test_ros_sensors import MID, START, END, custom, mount, odom, reader, rig
from tools.outdoor import map_replay, map_window
from tools.outdoor.map_series import recorded_livox


GEOM = Geometry((0., 0., 0.), (40, 40, 12), 1., (8., 8., 4.), 1., 9.5, 7.5)
PERIOD = 100_000_000
OPTIONS = dict(lidar_id=0, accepted_tags=[16], min_interval_ns=PERIOD)
SOURCE = Session("fixture", "known-registration", PERIOD, PERIOD, .15, 70.)
ORIGIN = (10.25, 10.25, 5.25)


def ticket(i, count=1, *, offset=0, lag=0):
    start = START+i*PERIOD+offset
    wall = 70_000_000_000+i*PERIOD+lag
    return Packet(i, start, count, start+80_000_000, wall, start+90_000_000, wall+10_000_000)


def cloud(t, target, origin=ORIGIN):
    return Cloud(t, [target], origin)


def deliver(grid, p, *groups, source=SOURCE):
    sink = grid.receiver(source, p)
    offer_scan(groups, sink=sink, confirmed=True)
    return grid.latest


def oracle(geometry, origins, rays, previous=None, fresh=False):
    """Exhaustive slab intersection in metric coordinates, no voxel traversal."""
    o = np.array(geometry.origin_enu)
    step = geometry.resolution_m
    anchor = np.array(origins[-1])-o
    lo = np.maximum(np.floor((anchor-geometry.half_extent_m)/step).astype(int), 0)
    hi = np.minimum(np.floor((anchor+geometry.half_extent_m)/step).astype(int), np.array(geometry.shape)-1)
    shape = hi-lo+1
    indices = np.indices(shape).reshape(3, -1).T + lo
    lower = o+indices*step
    upper = lower+step
    seen = np.zeros(len(indices), bool)
    hits = np.zeros(len(indices), bool)
    for origin, ray in zip(origins, rays):
        origin, ray = np.asarray(origin), np.asarray(ray)
        length = np.linalg.norm(ray)
        first = np.zeros(len(indices))
        last = np.full(len(indices), min(1., geometry.max_ray_m/length))
        for d in range(3):
            if ray[d] == 0.:
                last[(origin[d] < lower[:, d]) | (origin[d] >= upper[:, d])] = -1.
            else:
                a, b = (lower[:, d]-origin[d])/ray[d], (upper[:, d]-origin[d])/ray[d]
                first = np.maximum(first, np.minimum(a, b))
                last = np.minimum(last, np.maximum(a, b))
        seen |= last-first > 1e-12
        endpoint = origin+ray
        if (length <= geometry.max_ray_m and np.all(endpoint >= o+1e-4)
                and np.all(endpoint <= o+np.array(geometry.shape)*step-1e-4)):
            hits |= np.all((endpoint >= lower) & (endpoint < upper), axis=1)
    evidence = np.zeros(len(indices), dtype=int)
    if previous is not None:
        prior_lo, prior_map = previous
        relative = indices-prior_lo
        keep = np.all((relative >= 0) & (relative < prior_map.shape), axis=1)
        evidence[keep] = prior_map[tuple(relative[keep].T)] & 7
        if not fresh:
            evidence[evidence == 1] = 0
    evidence[seen] = np.maximum(1, evidence[seen]-1)
    evidence[hits] = 4
    codes = evidence.copy()
    radius = math.ceil(geometry.inflation_m/step)
    for center in indices[evidence > 1]:
        codes[np.max(abs(indices-center), axis=1) <= radius] |= 8
    if geometry.ceiling_z_m > -.5:
        codes[(lower[:, 2] <= geometry.ceiling_z_m) & (geometry.ceiling_z_m < upper[:, 2])] |= 8
    return lo, codes.astype(np.uint8).reshape(shape)


@unittest.skipUnless(shutil.which("g++"), "C++14 compiler required for the original window")
class WindowTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        backend = map_window.compiled_window()
        cls.exe = backend.__enter__()
        cls.addClassCleanup(backend.__exit__, None, None, None)

    def grid(self, source=SOURCE, geometry=GEOM):
        return map_window.offline_grid(self.exe, geometry, source)

    def assertFull(self, snapshot, expected):
        self.assertEqual(snapshot.lo, tuple(expected[0]))
        np.testing.assert_array_equal(snapshot.cells, expected[1])
        with self.assertRaises(ValueError):
            snapshot.cells.setflags(write=True)

    def test_deskewed_moving_origins_and_rotation_match_all_cells(self):
        cfg = replace(rig(), enu_from_parent=mount(*ORIGIN), body_from_lidar=mount(.5))
        poses = [odom(START), odom(END, yaw=math.pi/2)]
        poses[1].pose.pose.position.y = 4.
        sensor = reader(cfg, poses)
        msg = custom([(4., 0., 0., t) for t in (START, MID, END)])
        msg.header.seq = 0
        packet = ticket(0, 3)
        true_origins, rays = [], []
        for i in range(3):
            a = math.pi*i/4.
            direction = np.array([math.cos(a), math.sin(a), 0.])
            true_origins.append(np.array(ORIGIN)+[0., 2*i, 0.]+.5*direction)
            rays.append(4.*direction)
        with self.grid(livox_session(cfg, "fixture", **OPTIONS)) as grid:
            self.assertIsNone(offer_livox(grid, sensor, msg, packet, **OPTIONS))
            self.assertIsNone(grid.latest)
            result = offer_livox(grid, sensor, msg, packet, confirmed=True, **OPTIONS)
            self.assertEqual(result.groups, 3)
            self.assertFull(result, oracle(GEOM, true_origins, rays))
            self.assertEqual(result.code((11., 10., 5.)), 1)
            self.assertEqual(result.code((9., 10., 5.)), 0)
            self.assertEqual(result.code((14., 10., 5.)) & 7, 4)
            self.assertEqual(result.code((15., 10., 5.)) & 7, 0)
            collapsed = oracle(GEOM, [true_origins[-1]]*3,
                               np.array(true_origins)+rays-true_origins[-1])
            self.assertFalse(np.array_equal(collapsed[1], result.cells))

    def test_same_scan_both_sources_equal_and_original_simulation_checks(self):
        cfg = replace(rig(), enu_from_parent=mount(*ORIGIN))
        src = reader(cfg)
        points = np.array([[x, y, 0.] for x in (-6., 5.) for y in (-3., -1., 0., 2.)], "<f4")
        msg = custom([(*row, START) for row in points])
        scan = Scan(START, START, np.array(ORIGIN), np.eye(3), points)
        meta = ticket(0, len(points))
        options = dict(clock_id="fixture", height=0., min_interval_ns=PERIOD)
        with self.grid(livox_session(cfg, "fixture", **OPTIONS)) as grid:
            real = offer_livox(grid, src, msg, meta, confirmed=True, **OPTIONS)
        with self.grid(airsim_session(**options)) as grid:
            self.assertIsNone(offer_airsim(grid, scan, meta, **options))
            for changed in (replace(scan, sim_stamp=START-1), replace(scan, points=points[:-1]),
                            replace(scan, attitude=-np.eye(3)), replace(scan, points=points.astype(float)),
                            replace(scan, points=points+[0., 0., 5.])):
                with self.assertRaises(ValueError):
                    offer_airsim(grid, changed, meta, confirmed=True, **options)
                self.assertIsNone(grid.latest)
            sim = offer_airsim(grid, scan, meta, confirmed=True, **options)
            self.assertEqual(real.data, sim.data)
            self.assertEqual(real.lo, sim.lo)
            self.assertFull(sim, oracle(GEOM, [ORIGIN]*len(points), points))

    def test_bulk_matches_grouped_for_nontrivial_extrinsics_and_latest_clock_samples(self):
        rotate = [[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]]
        turn = [[0., 0., 1.], [1., 0., 0.], [0., 1., 0.]]
        cfg = replace(rig(), enu_from_parent=mount(*ORIGIN, rotation=rotate),
                      body_from_child=mount(.05, .125, .09, rotation=turn),
                      body_from_lidar=mount(-.4, .15, .55, rotation=rotate))
        source = livox_session(cfg, "fixture", **OPTIONS)
        rng = np.random.default_rng(581)
        with self.grid(source) as vector, self.grid(source) as grouped:
            for i in range(12):
                meta = ticket(i, 93)
                t = meta.start_ns
                offsets = [0, 1, 19_999_999, 20_000_000, 20_000_001, 80_000_000]
                offsets += list(map(int, rng.integers(0, 80_000_000, meta.count-len(offsets))))
                offsets[6:10] = [20_000_000]*4
                poses = [odom(t+20_000_000*j, .05*i+.1*j, yaw=2.7+.29*j, sign=(-1.)**j)
                         for j in range(5)]
                sensor = reader(cfg, poses, now=meta.arrival_ns)
                xyz = rng.normal(size=(meta.count, 3)).astype(np.float32)
                xyz[:, 0] += 4.
                msg = custom([(*p, t+dt) for p, dt in zip(xyz.tolist(), sorted(offsets))], t)
                msg.points[1].offset_time = np.uint32(1)
                actual = offer_livox(vector, sensor, msg, meta, confirmed=True, **OPTIONS)
                original = offer_livox(grouped, sensor, msg, meta, confirmed=True, grouped=True, **OPTIONS)
                self.assertEqual(actual, original)
                self.assertEqual(actual.groups, len(set(offsets)))
                self.assertEqual((actual.first_ns, actual.last_ns), (t, t+80_000_000))

    def test_bulk_and_original_both_reject_malformed_or_partial_raw_messages(self):
        cfg = replace(rig(), enu_from_parent=mount(*ORIGIN))
        sensor = reader(cfg)
        msg = custom([(2., 0., 0., START), (3., .25, 0., MID), (4., .5, 0., END)])
        point = msg.points[-1]
        p = ticket(0, 3)
        with self.grid(livox_session(cfg, "fixture", **OPTIONS)) as grid:
            for obj, field, wrong in ((point, "line", -1), (point, "line", True),
                                      (point, "tag", 16.), (point, "tag", 35),
                                      (point, "reflectivity", 256), (point, "reflectivity", 1.),
                                      (point, "offset_time", 2**32), (point, "offset_time", True),
                                      (point, "offset_time", 1), (point, "offset_time", -1),
                                      (point, "x", -99.), (point, "z", np.inf), (point, "x", "4.0"),
                                      (point, "y", True), (point, "z", np.bool_(False)),
                                      (msg, "lidar_id", 4), (msg, "point_num", 4),
                                      (msg, "points", msg.points[:-1]), (msg, "timebase", START-1),
                                      (msg.header, "frame_id", "map")):
                for grouped in (True, False):
                    with self.subTest(field=field, value=wrong, grouped=grouped), \
                            patch.object(obj, field, wrong), self.assertRaises(ValueError):
                        offer_livox(grid, sensor, msg, p, confirmed=True, grouped=grouped, **OPTIONS)
                    self.assertIsNone(grid.latest)

    def test_measured_limit_one_float_step_before_at_and_beyond(self):
        # Three float32 ranges can encode exactly the same float32 ENU endpoint.
        origin = (20.25, 10.25, 5.25)
        cfg = replace(rig(), enu_from_parent=mount(*origin))
        for distance, code in ((np.nextafter(np.float32(7.5), np.float32(0)), 4),
                               (7.5, 4), (np.nextafter(np.float32(7.5), np.float32(8)), 1)):
            with self.grid(livox_session(cfg, "fixture", **OPTIONS)) as grid:
                msg = custom([(distance, 0., 0., START)])
                out = offer_livox(grid, reader(cfg), msg, ticket(0), confirmed=True, **OPTIONS)
                self.assertEqual(out.code((27.25, 10.25, 5.25)) & 7, code)
                self.assertEqual(out.code((28.25, 10.25, 5.25)) & 7, 0)

    def test_rotation_never_changes_raw_limit_or_measured_origin_and_clock_digest(self):
        cfg = replace(rig(), enu_from_parent=mount(*ORIGIN))
        source = livox_session(cfg, "fixture", **OPTIONS)
        with self.grid(source) as vector, self.grid(source) as grouped:
            for i, distance in enumerate((np.nextafter(7.5, 8.), 7.5, np.nextafter(7.5, 7.))):
                meta = ticket(i, 3600)
                start = meta.start_ns
                poses = [odom(start+j*36_000_000, yaw=j*math.pi) for j in range(3)]
                sensor = reader(cfg, poses, now=meta.arrival_ns)
                msg = custom([(distance, 0., 0., start+j*20_000) for j in range(3600)], start)
                a = offer_livox(vector, sensor, msg, meta, confirmed=True, **OPTIONS)
                b = offer_livox(grouped, sensor, msg, meta, grouped=True, confirmed=True, **OPTIONS)
                self.assertEqual(a, b)
                self.assertEqual((a.groups, a.first_ns, a.last_ns), (3600, start, start+3599*20_000))
                observed = np.argwhere((a.cells & 7) > 1) + a.lo
                if distance > 7.5:
                    self.assertEqual(len(observed), 0)
                else:
                    angles = np.arange(3600)*math.pi/1800.
                    ring = np.column_stack((np.cos(angles), np.sin(angles), np.zeros(len(angles))))
                    expected = np.unique(np.floor(ORIGIN+distance*ring), axis=0)
                    np.testing.assert_array_equal(observed, expected)

    def test_bulk_registration_rejects_wrong_origin_time_count_and_order(self):
        points = [(15., 10., 5.), (14., 12., 5.), (18., 10., 5.)]
        sensor = Cloud(END, points, ORIGIN)
        origins = np.tile(ORIGIN, (3, 1))
        conflict = origins.copy()
        conflict[0, 0] += 1.
        times = [START, MID, END]
        with self.grid() as grid:
            for bad_times, bad_origins in (([START, START, END], conflict), ([MID, START, END], origins),
                                          ([START, MID, MID], origins), (times, origins[:-1]),
                                          (times, conflict[::-1]), (np.array(times, float), origins)):
                with self.assertRaises(ValueError):
                    grid.receiver(SOURCE, ticket(0, 3)).integrate_registered(sensor, bad_times, bad_origins)
            self.assertIsNone(grid.latest)
            grid.receiver(SOURCE, ticket(0, 3)).integrate_registered(sensor, times, origins)
            self.assertEqual(grid.latest.groups, 3)

    def test_hit_priority_three_packets_to_clear_and_no_partial_credit(self):
        wall = (13.25, 10.25, 5.25)
        right = (16.25, 10.25, 5.25)
        with self.grid() as grid:
            first = deliver(grid, ticket(0, 2), cloud(START, wall), cloud(MID, ORIGIN, right))
            self.assertEqual(first.code(wall), 12)
            self.assertEqual(first.code((13.25, 11.25, 5.25)), 8)
            for i in range(1, 4):
                p = ticket(i, 12)
                groups = [cloud(p.start_ns+j*1_000_000, right) for j in range(p.count)]
                previous = grid.latest
                with self.assertRaises(ValueError):
                    deliver(grid, p, *groups[:-1], cloud(p.start_ns+15_000_000, (100., 0., 0.)))
                self.assertIs(grid.latest, previous)
                result = deliver(grid, p, *groups)
                self.assertEqual(result.groups, p.count)
                self.assertEqual(result.code(wall), (12-i if i < 3 else 1))
                self.assertEqual(first.code(wall), 12)
            self.assertEqual(result.code((13.25, 11.25, 5.25)), 0)

    def test_complete_replay_across_window_edges_uses_only_overlap(self):
        cfg = Geometry((-8., -7., -2.), (80, 72, 26), .5, (8., 8., 4.), .55, 7.75, 7.5)
        random = np.random.default_rng(13)
        expected = None
        prior = None
        with self.grid(geometry=cfg) as grid:
            for i, x in enumerate((-7., -3., 0., 4., 10., 16., 26., 31., 18., 11., 7., -7.)):
                origins = random.uniform([x-.1, .1, 4.1], [x+.1, .3, 4.2], size=(9, 3))
                ends = (origins+random.uniform(-9., 9., size=origins.shape)).astype(np.float32)
                p = ticket(i, len(ends))
                groups = [cloud(p.start_ns+j, b, a) for j, (a, b) in enumerate(zip(origins, ends))]
                out = deliver(grid, p, *groups)
                expected = oracle(cfg, origins, ends-origins, expected, fresh=i > 0)
                self.assertFull(out, expected)
                self.assertEqual(out.code((1000., 1000., 1000.)), 0)
                if prior:
                    delta = changed_rows(prior, out)
                    self.assertEqual(delta.reconstruct(prior), out.data)
                prior = out

    def test_changed_rows_reconstruct_dropout_and_reject_wrong_base_or_tampering(self):
        with self.grid() as grid:
            first = deliver(grid, ticket(0), cloud(START, (14.25, 10.25, 5.25)))
            next_p = ticket(1)
            second = deliver(grid, next_p, cloud(next_p.start_ns, (14.25, 10.25, 5.25)))
            same = changed_rows(first, second)
            self.assertEqual(len(same.rows), 0)
            self.assertEqual(same.reconstruct(first), second.data)
            p = ticket(2, lag=510_000_000)
            third = deliver(grid, p, cloud(p.start_ns, (10.25, 13.25, 5.25)))
            delta = changed_rows(second, third)
            self.assertFalse(third.previous_fresh)
            self.assertEqual(delta.reconstruct(second), third.data)
            self.assertGreater(len(delta.rows), 1)
            self.assertLess(len(delta.indices)+len(delta.codes), len(third.data))
            self.assertFalse(delta.values.flags.writeable)
            self.assertFalse(delta.rows.flags.writeable)
            self.assertEqual(third.code((11.25, 10.25, 5.25)), 0)
            with self.assertRaisesRegex(ValueError, "matching base"):
                delta.reconstruct(first)
            with self.assertRaisesRegex(ValueError, "row indices"):
                replace(delta, indices=delta.rows[::-1].tobytes()).reconstruct(second)
            with self.assertRaisesRegex(ValueError, "incomplete row"):
                replace(delta, codes=bytes([delta.codes[0]^1])+delta.codes[1:]).reconstruct(second)
            with self.assertRaisesRegex(ValueError, "unrelated"):
                changed_rows(second, replace(third, session=replace(SOURCE, clock_id="restart")))
            with self.assertRaisesRegex(ValueError, "reordered"):
                changed_rows(third, first)

    def test_reject_replay_paused_clock_cross_session_and_short_split(self):
        with self.grid() as grid:
            wall = (13.25, 10.25, 5.25)
            hit = cloud(START, wall)
            sink = grid.receiver(SOURCE, ticket(0))
            self.assertIsInstance(sink, GroupedMapSink)
            offer_scan((hit,), sink=sink, confirmed=True)
            prior = grid.latest
            with self.assertRaises(ValueError):
                offer_scan((hit,), sink=sink, confirmed=True)
            p = ticket(1)
            for invalid in (ticket(0), replace(p, sequence=0), replace(p, start_ns=p.start_ns-1),
                            replace(p, arrival_mono_ns=ticket(0).arrival_mono_ns),
                            replace(p, finish_mono_ns=ticket(0).finish_mono_ns,
                                    arrival_mono_ns=ticket(0).arrival_mono_ns+1)):
                with self.subTest(packet=invalid), self.assertRaises(ValueError):
                    deliver(grid, invalid, cloud(invalid.start_ns, wall))
            for invalid in (replace(SOURCE, clock_id="another"), replace(SOURCE, calibration_id="moved")):
                with self.assertRaises(ValueError):
                    deliver(grid, p, cloud(p.start_ns, wall), source=invalid)
            for bad in (cloud(p.start_ns-1, wall), cloud(p.arrival_ns+1, wall),
                        cloud(p.start_ns, wall, (-1., 10., 5.))):
                with self.assertRaises(ValueError):
                    deliver(grid, p, bad)
            with self.assertRaises(ValueError):
                deliver(grid, p)
            with self.assertRaises(ValueError):
                deliver(grid, replace(p, count=2), cloud(p.start_ns, wall),
                        cloud(p.start_ns+1, (28., 10., 5.), (26., 10., 5.)))
            with self.assertRaisesRegex(ValueError, "unpaired"):
                target = grid.receiver(SOURCE, p, measured_rays=[[1., 0., 0.]], measured_ranges=[1.])
                offer_scan((cloud(p.start_ns, wall),), sink=target, confirmed=True)
            with self.assertRaisesRegex(ValueError, "invalid registered"):
                target = grid.receiver(SOURCE, p, measured_rays=[[3., 0., 0.]], measured_ranges=[4.])
                offer_scan((cloud(p.start_ns, wall),), sink=target, confirmed=True)
            self.assertIs(grid.latest, prior)
            self.assertEqual(deliver(grid, p, cloud(p.start_ns, (15., 10., 5.))).code(wall), 11)

    def test_independent_clock_dropout_removes_stale_free_space_keeps_occupied(self):
        wall, observed = (13.25, 10.25, 5.25), (12.25, 10.25, 5.25)
        for offset, lag, fresh in ((410_000_000-1, 0, True), (410_000_000, 0, False),
                                   (0, 500_000_000-1, True), (0, 500_000_000, False)):
            with self.grid() as grid:
                prior = deliver(grid, ticket(0), cloud(START, wall))
                self.assertEqual(prior.code(observed) & 7, 1)
                p = ticket(1, offset=offset, lag=lag)
                self.assertEqual(prior.fresh_at(p.finish_ns, p.finish_mono_ns), fresh)
                next_map = deliver(grid, p, cloud(p.start_ns, (10.25, 16.25, 5.25)))
                self.assertEqual(next_map.previous_fresh, fresh)
                self.assertEqual(next_map.code(observed) & 7, int(fresh))
                self.assertEqual(next_map.code(wall), 12)
                self.assertFalse(prior.fresh_at(START-1, p.finish_mono_ns))
                self.assertFalse(prior.fresh_at(p.finish_ns, prior.packet.arrival_mono_ns))

    def test_real_header_sequence_range_timebase_calibration_and_atomic_rejection(self):
        cfg = replace(rig(), enu_from_parent=mount(*ORIGIN))
        source = livox_session(cfg, "fixture", **OPTIONS)
        msg = custom([(4., 0., 0., START), (5., 0., 0., END)])
        msg.header.seq = 0
        p = ticket(0, 2)
        with self.grid(source) as grid:
            for bad in (replace(p, sequence=1), replace(p, start_ns=START-1), replace(p, count=1)):
                with self.assertRaisesRegex(ValueError, "identity"):
                    offer_livox(grid, reader(cfg), msg, bad, confirmed=True, **OPTIONS)
            for wrong in (reader(cfg, clock="reset"), reader(replace(cfg, body_from_lidar=mount(1.)))):
                with self.assertRaisesRegex(ValueError, "foreign"):
                    offer_livox(grid, wrong, msg, p, confirmed=True, **OPTIONS)
            for attr, value in (("offset_time", PERIOD), ("tag", 0), ("x", float("nan")), ("x", 0.)):
                with patch.object(msg.points[-1], attr, value), self.assertRaises(ValueError):
                    offer_livox(grid, reader(cfg), msg, p, confirmed=True, **OPTIONS)
            self.assertIsNone(grid.latest)
            self.assertEqual(offer_livox(grid, reader(cfg), msg, p, confirmed=True, **OPTIONS).groups, 2)

    def test_exact_processing_boundaries_and_paused_acquisition(self):
        p = ticket(0)
        room = ADMIT_NS-(p.arrival_ns-p.start_ns)
        replace(p, finish_ns=START+ADMIT_NS, finish_mono_ns=p.arrival_mono_ns+room)
        for fields in (dict(finish_ns=START+ADMIT_NS+1), dict(arrival_ns=START-1),
                       dict(finish_mono_ns=p.arrival_mono_ns+room+1),
                       dict(finish_mono_ns=p.arrival_mono_ns-1), dict(sequence=True), dict(count=0)):
            with self.subTest(fields=fields), self.assertRaises(ValueError):
                replace(p, **fields)
        with self.grid() as grid:
            slow = replace(p, arrival_ns=START+250_000_000, finish_ns=START+250_000_000)
            deliver(grid, slow, cloud(START, (12., 10., 5.)))
            next_p = replace(ticket(1), arrival_ns=slow.arrival_ns, finish_ns=slow.finish_ns)
            with self.assertRaisesRegex(ValueError, "reversed"):
                deliver(grid, next_p, cloud(next_p.start_ns, (13., 10., 5.)))

    def test_ego_boundary_margin_for_sensor_and_near_edge_returns(self):
        geometry = replace(GEOM, origin_enu=(0., 0., 0.))
        with self.grid(geometry=geometry) as grid:
            with self.assertRaisesRegex(ValueError, "map boundary"):
                deliver(grid, ticket(0), cloud(START, (-2., 1., 1.), (.000099, 1., 1.)))
            self.assertIsNone(grid.latest)
            deliver(grid, ticket(1), cloud(START+PERIOD, (4., 1., 1.), (.0001, 1., 1.)))
            self.assertEqual(grid.latest.code((4., 1., 1.)), 12)
            deliver(grid, ticket(2), cloud(START+2*PERIOD, (.000099, 1., 1.), (2., 1., 1.)))
            self.assertEqual(grid.latest.code((.3, 1., 1.)), 1)
        with self.assertRaises(ValueError):
            replace(GEOM, shape=(1000, 1000, 1000), resolution_m=.01)
        with self.assertRaises(ValueError):
            replace(GEOM, max_ray_m=7.5001)
        with self.assertRaises(ValueError):
            replace(GEOM, inflation_m=-1.)

    @staticmethod
    def recorded_inputs(cfg, n):
        for i in range(n):
            p = ticket(i, 2)
            sensor = reader(cfg, [odom(p.start_ns), odom(p.arrival_ns, x=.08)], now=p.arrival_ns)
            raw = custom([(i+3., 0., 0., p.start_ns), (i+4., .2, .25, p.arrival_ns)], p.start_ns)
            raw.header.seq = i
            yield sensor, raw, p

    def test_prepare_at_most_one_capture_then_commit_in_order_without_buffer_aliases(self):
        cfg = replace(rig(), enu_from_parent=mount(*ORIGIN))
        session = livox_session(cfg, "fixture", **OPTIONS)
        with recorded_livox(self.exe, GEOM, session, **OPTIONS) as serial:
            expected = list(serial(self.recorded_inputs(cfg, 5), confirmed=True))
        seen = []
        def observed():
            for item in self.recorded_inputs(cfg, 5):
                seen.append(item)
                yield item
        costs = []
        with recorded_livox(self.exe, GEOM, session, prepare_next=True, timings=costs, **OPTIONS) as queued:
            self.assertEqual(list(queued(observed())), [])
            self.assertFalse(seen)
            stream = queued(observed(), confirmed=True)
            self.assertEqual(next(stream), expected[0])
            self.assertEqual(len(seen), 2)
            self.assertEqual(len(costs), 1)
            seen[1][1].points[0].x = 123.  # already prepared and independently frozen
            with self.assertRaisesRegex(RuntimeError, "active"):
                list(queued([], confirmed=True))
            self.assertEqual(list(stream), expected[1:])
            self.assertEqual(len(seen), 5)
            self.assertEqual(len(costs), 5)
            for total, prep, wait, finalize, bridge, kernel in costs:
                self.assertEqual(total, prep+wait+finalize+bridge)
                self.assertGreaterEqual(bridge, kernel)

    def test_prepare_failure_or_cancellation_never_commits_a_later_capture(self):
        cfg = replace(rig(), enu_from_parent=mount(*ORIGIN))
        session = livox_session(cfg, "fixture", **OPTIONS)
        for cause in ("decode", "absent", "duplicate", "cancel"):
            items = list(self.recorded_inputs(cfg, 3))
            if cause == "decode":
                items[1][1].points[-1].tag = -1
            if cause == "absent":
                items[1] = None
            if cause == "duplicate":
                items[1] = items[0]
            costs = []
            with self.subTest(cause=cause), recorded_livox(self.exe, GEOM, session, prepare_next=True,
                                                          timings=costs, **OPTIONS) as queued:
                stream = queued(items, confirmed=True)
                self.assertEqual(next(stream).packet.sequence, 0)
                if cause == "cancel":
                    stream.close()
                else:
                    with self.assertRaises((ValueError, TypeError)):
                        next(stream)
                self.assertEqual(len(costs), 1)
                with self.assertRaisesRegex(RuntimeError, "failed"):
                    list(queued(items[2:], confirmed=True))


@unittest.skipUnless(shutil.which("g++"), "C++14 compiler required for read-only export replay")
class ExportTests(unittest.TestCase):
    def test_pinned_ros_message_export_replays_all_rows_and_never_writes_inputs(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            manifest, records = root/"export.json", root/"raw.jsonl"
            cfg = replace(rig(), enu_from_parent=mount(*ORIGIN))
            source = livox_session(cfg, "fixture", **OPTIONS)
            rows = []
            for i in range(2):
                p = ticket(i, 2)
                odometry = [odom(p.start_ns), odom(p.arrival_ns, x=.125)]
                message = custom([(3., 0., 0., p.start_ns), (4., .5, 0., p.arrival_ns)], p.start_ns)
                message.header.seq = p.sequence
                rows.append(dict(clock_id=source.clock_id, calibration_id=source.calibration_id,
                                 packet=asdict(p), odometry=odometry, message=message))

            def freeze():
                data = "".join(json.dumps(row, default=vars)+"\n" for row in rows).encode()
                records.write_bytes(data)
                doc = dict(format="livox-grid-1", rig=asdict(cfg), clock_id=source.clock_id, **OPTIONS,
                           geometry=asdict(GEOM), count=len(rows), records_sha=sha256(data).hexdigest())
                manifest.write_bytes(json.dumps(doc, default=lambda a: a.tolist()).encode())
                return sha256(manifest.read_bytes()).hexdigest()

            digest = freeze()
            files = {p: (p.stat().st_mtime_ns, p.read_bytes()) for p in root.iterdir()}
            report = map_replay.replay(manifest, records, digest)
            self.assertEqual(report, map_replay.replay(manifest, records, digest, prepare_next=True))
            self.assertEqual(report["count"], 2)
            self.assertEqual(report["last"]["groups"], 2)
            self.assertTrue(report["last"]["previous_fresh"])
            self.assertEqual(sum(report["last"][k] for k in ("unknown", "observed_clear", "occupied")),
                             math.prod(report["last"]["shape"]))
            self.assertEqual(files, {p: (p.stat().st_mtime_ns, p.read_bytes()) for p in root.iterdir()})
            with self.assertRaisesRegex(ValueError, "configuration"):
                map_replay.replay(manifest, records, "f"*64)
            records.write_bytes(records.read_bytes().splitlines(keepends=True)[0])
            with self.assertRaisesRegex(ValueError, "record count"):
                map_replay.replay(manifest, records, digest)
            rows[1]["clock_id"] = "another"
            digest = freeze()
            with self.assertRaisesRegex(ValueError, "physical packet 2"):
                map_replay.replay(manifest, records, digest)
            with self.assertRaisesRegex(ValueError, "physical packet 2"):
                map_replay.replay(manifest, records, digest, prepare_next=True)
