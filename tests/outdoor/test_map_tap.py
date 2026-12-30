"""Transport-free ROS callback, lifecycle, clock and replay checks."""
from contextlib import contextmanager
from dataclasses import asdict, replace
from hashlib import sha256
from io import BytesIO
import inspect
import json
from pathlib import Path
import struct
from tempfile import TemporaryDirectory
from threading import Event, Thread
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch
from zlib import adler32

import numpy as np

from adapters.ros.map_replay import offer_livox
from adapters.ros.map_tap import MapTap, Stopped, TapConfig, Tick
from adapters.ros.outdoor import SensorReader
from navigation_core.outdoor.map_replay import Geometry
from tools.outdoor import map_tap as cli
from tools.outdoor.map_tap_store import (canonical, capture, configuration, Export,
                                         event, verify)
from tools.outdoor.map_window import compiled_window, offline_grid
from tests.outdoor.map_tap_wire import _read, compiled_shared, shared_grid
from tests.outdoor.test_ros_sensors import START, custom, mount, odom, rig


def config():
    model = replace(rig(), body_from_lidar=mount(.23, .1, .15), max_age_ns=500_000_000)
    grid = Geometry((-5., -5., -3.), (100, 100, 60), .1, (4., 4., 2.), .35, 2.8, 7.5)
    return TapConfig(model, grid, "boot_123", 0, (16,), 90_000_000,
                     "/input/raw", "/input/pose", "/raw", "/loc", 20,
                     50_000_000, 1_000_000)


class Feed:
    def __init__(self):
        self.t = START-30_000_000
        self.skew = 0
        self.link = dict(callerid="/raw")
        self.source = dict(callerid="/loc")
        self.pose_no = 2

    def clock(self):
        return Tick(self.t+self.skew, self.t-10**18)

    def pose(self, ns):
        k = (ns-START)*1e-9
        pose = odom(ns, k, 2*k)
        pose.header.seq = self.pose_no
        self.pose_no += 1
        pose._connection_header = self.source
        return pose

    def cloud(self, k=0, start=None):
        t = START+k*100_000_000 if start is None else start
        scan = custom([(2., 0., 0., t), (1., .35, .4, t+40_000_000),
                       (7.5, 0., 0., t+65_000_000), (1., .35, 0., t+80_000_000)], t)
        scan.header.seq = 10+k
        scan._connection_header = self.link
        return scan

    def push(self, tap, k=0):
        messages = []
        for t in (START+k*100_000_000, START+k*100_000_000+80_000_000):
            self.t = t
            pose = self.pose(t)
            tap.pose(pose)
            messages.append(pose)
        packet = self.cloud(k)
        tap.scan(packet)
        return packet, messages


class WireTests(unittest.TestCase):
    def test_handshake_serial_count_checksum_and_independent_bytes(self):
        page = bytearray(b"abc")
        ack = struct.pack("<QIIII", 19, 7, len(page), adler32(page), 0x31415054)
        t, saved = _read(BytesIO(ack), page, 7, 3)
        self.assertEqual((t, saved), (19, b"abc"))
        page[0] = 1
        self.assertEqual(saved, b"abc")
        for packet, seq, expected in ((ack, 7, 3), (ack, 6, 3), (ack, 7, 4),
                                      (ack[:-1], 7, 3), (ack[:-1]+b"X", 7, 3)):
            with self.assertRaises(RuntimeError):
                _read(BytesIO(packet), page, seq, expected)

    def test_same_snapshot_through_dedicated_pipe_and_shared_processes(self):
        cfg = config()
        with compiled_window() as exea, compiled_shared() as exeb, \
                offline_grid(exea, cfg.geometry, cfg.session) as a, \
                shared_grid(exeb, cfg.geometry, cfg.session) as b:
            f, g = Feed(), Feed()
            left, right = MapTap(cfg, a, f.clock), MapTap(cfg, b, g.clock)
            old = []
            for k in range(12):
                f.push(left, k)
                g.push(right, k)
                one, two = left.step()[0], right.step()[0]
                self.assertEqual(one, two)
                old.append((two.snapshot, sha256(one.snapshot.data).hexdigest()))
            self.assertTrue(all(sha256(s.data).hexdigest() == h for s, h in old))
            with self.assertRaises(Stopped):
                right.scan(g.cloud(13))


class TapTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.native = compiled_window()
        cls.exe = cls.native.__enter__()

    @classmethod
    def tearDownClass(cls):
        cls.native.__exit__(None, None, None)

    @contextmanager
    def stream(self, cfg=None, after=None, record=False):
        cfg = cfg or config()
        f = Feed()
        with offline_grid(self.exe, cfg.geometry, cfg.session,
                          _after_send=(lambda: after(f)) if after else None) as grid:
            yield f, MapTap(cfg, grid, f.clock, capture=capture if record else None)

    def test_same_real_fields_and_bytes_as_offline_grouped(self):
        cfg = config()
        with self.stream(cfg) as (f, tap), offline_grid(self.exe, cfg.geometry, cfg.session) as other:
            for k in range(5):
                message, poses = f.push(tap, k)
                f.t += 2_000_000
                result, raw = tap.step()
                self.assertIsNone(raw)
                p = result.snapshot.packet
                reader = SensorReader(cfg.rig, poses, clock_id=cfg.clock_id, now_ns=p.arrival_ns)
                check = offer_livox(other, reader, message, p, lidar_id=0, accepted_tags=[16],
                                    min_interval_ns=cfg.min_interval_ns, confirmed=True, grouped=True)
                self.assertEqual(check, result.snapshot)
                self.assertIs(result, tap.current())
                self.assertEqual(result.snapshot.groups, 4)
                self.assertIsNone(tap.step())

    def test_transport_mutation_after_callback_cannot_modify_the_accepted_map(self):
        with self.stream(record=True) as (f, tap), self.stream() as (ref, control):
            f.t = START
            sample = f.pose(START)
            tap.pose(sample)
            sample.pose.pose.position.x = 25.
            f.t += 80_000_000
            tap.pose(f.pose(f.t))
            scan = f.cloud()
            tap.scan(scan)
            scan.points[0].x = .15
            scan.points[:] = []
            scan.header.seq = 15
            ref.push(control)
            receipt, data = tap.step()
            self.assertEqual(receipt, control.step()[0])
            self.assertEqual(data["message"]["points"][0]["x"], 2.)
            self.assertEqual(data["odometry"][0].pose.pose.position.x, 0.)

    def test_wait_keeps_raw_arrival_and_does_not_extrapolate(self):
        with self.stream(replace(config(), max_wait_ns=170_000_000)) as (f, tap):
            f.t = START
            tap.pose(f.pose(f.t))
            f.t += 80_000_000
            entered, original = Event(), tap._bracket
            def wait(*args):
                entered.set()
                return original(*args)
            with patch.object(tap, "_bracket", side_effect=wait):
                worker = Thread(target=tap.scan, args=(f.cloud(),))
                worker.start()
                self.assertTrue(entered.wait(1.))
                f.t += 10_000_000
                tap.pose(f.pose(f.t))
                worker.join(1.)
            self.assertFalse(worker.is_alive())
            result, _ = tap.step()
            self.assertEqual(result.paired.mono-result.received.mono, 10_000_000)
            self.assertEqual(result.poses[:2], (START, START+90_000_000))
            self.assertEqual(result.snapshot.last_ns, START+80_000_000)
        with self.stream(replace(config(), max_wait_ns=1_000_000)) as (f, tap):
            f.t = START
            tap.pose(f.pose(f.t))
            f.t += 80_000_000
            with self.assertRaisesRegex(Stopped, "timeout"):
                tap.scan(f.cloud())
            self.assertIsNone(tap.history)

    def test_subscriber_only_and_live_disconnect(self):
        for lost in (False, True):
            with self.subTest(lost=lost), self.stream() as (f, tap):
                called, output, removed = [], [], []
                def subscribe(topic, kind, callback, queue_size, buff_size):
                    called.append((topic, kind, queue_size))
                    if kind == "odom":
                        for t in (START-30_000_000, START, START+80_000_000):
                            f.t = t
                            callback(f.pose(t))
                    else:
                        callback(f.cloud())
                    return NS(get_num_connections=lambda: 0 if lost else 1,
                              unregister=lambda: removed.append(kind))
                ros = NS(is_shutdown=lambda: False, Subscriber=subscribe)
                if lost:
                    with self.assertRaisesRegex(Stopped, "connection"):
                        cli.consume(ros, "cloud", "odom", tap, 1, emit=output.append)
                else:
                    self.assertEqual(cli.consume(ros, "cloud", "odom", tap, 1, emit=output.append), 1)
                    self.assertEqual(output[0]["event"], "historical_map")
                self.assertEqual(called, [("/input/pose", "odom", 20), ("/input/raw", "cloud", 1)])
                self.assertEqual(removed, ["cloud", "odom"])
        source = inspect.getsource(cli)
        for forbidden in ("Publisher(", ".publish(", ".set_param(", ".Service(", ".ServiceProxy(",
                          "mavros", "airsim", "cmd_vel"):
            self.assertNotIn(forbidden, source)

    def test_actual_watchdog_stops_without_another_callback(self):
        with self.stream() as (f, tap):
            def subscribe(topic, kind, callback, queue_size, buff_size):
                if kind == "odom":
                    for t in (START-30_000_000, START, START+80_000_000):
                        f.t = t
                        callback(f.pose(t))
                else:
                    callback(f.cloud())
                return NS(get_num_connections=lambda: 1, unregister=lambda: None)
            observed = []
            def blocked_output(_):
                f.t += 700_000_000
                cutoff = time.monotonic()+1.
                while not tap.failure and time.monotonic() < cutoff:
                    time.sleep(.002)
                observed.append(tap.failure)
            ros = NS(is_shutdown=lambda: False, Subscriber=subscribe)
            with self.assertRaises(Stopped):
                cli.consume(ros, "cloud", "odom", tap, 2, emit=blocked_output)
            self.assertTrue(observed[0])
            self.assertIsNotNone(tap.history)

    def test_frame_loss_during_native_execution_cannot_publish(self):
        class LosingFeed:
            def after(self, f):
                self.tap.stop("connection lost")
        consumer = LosingFeed()
        with self.stream(after=consumer.after) as (f, tap):
            consumer.tap = tap
            f.push(tap)
            with self.assertRaisesRegex(Stopped, "connection lost"):
                tap.step()
            self.assertIsNone(tap.history)

    def test_full_capture_seal_replay_and_independent_tamper(self):
        with TemporaryDirectory() as tmp:
            folder = Path(tmp)/"out"
            archive = Export(folder, config(), True)
            with self.stream(record=True) as (f, tap):
                for k in range(3):
                    f.push(tap, k)
                    result, fields = tap.step()
                    archive.append(event(result), fields)
                seal = archive.close(result)
            with self.assertRaises(FileExistsError):
                Export(folder, config(), True)
            replayed = verify(folder, seal)
            self.assertEqual(replayed["count"], 3)
            self.assertEqual(replayed["last"]["rays_sha"], result.snapshot.rays_sha)
            with self.assertRaises(ValueError):
                verify(folder, "0"*64)
            for name in ("config.json", "seal.json", "records.jsonl", "manifest.json",
                         "timing.jsonl", "last.npz"):
                path = folder/name
                original = path.read_bytes()
                path.write_bytes(original+b"\n")
                with self.assertRaises(ValueError, msg=name):
                    verify(folder, seal)
                path.write_bytes(original)
            # Replacing the outer checksum cannot make an impossible first receipt admissible.
            lines = (folder/"timing.jsonl").read_bytes().splitlines(keepends=True)
            row = json.loads(lines[0])
            row["timing"]["received"][0] += 1
            lines[0] = canonical(row)+b"\n"
            changed = b"".join(lines)
            (folder/"timing.jsonl").write_bytes(changed)
            s = json.loads((folder/"seal.json").read_bytes())
            s["timing_sha"] = sha256(changed).hexdigest()
            raw = canonical(s)
            (folder/"seal.json").write_bytes(raw)
            with self.assertRaisesRegex(ValueError, "timing"):
                verify(folder, sha256(raw).hexdigest())

    def test_resealed_pose_and_first_receipt_edits_cannot_hide_between_scans(self):
        with TemporaryDirectory() as tmp:
            folder = Path(tmp)/"out"
            archive = Export(folder, config(), True)
            with self.stream(record=True) as (f, tap):
                for k in range(3):
                    # Extra pose lies strictly between brackets, so it can only
                    # be recovered from the bridge and never from either scan.
                    if k:
                        f.t = START+k*100_000_000-10_000_000
                        tap.pose(f.pose(f.t))
                    f.push(tap, k)
                    result, fields = tap.step()
                    archive.append(event(result), fields)
                digest = archive.close(result)
            self.assertEqual(verify(folder, digest)["count"], 3)
            base = {name: (folder/name).read_bytes() for name in
                    ("manifest.json", "records.jsonl", "timing.jsonl", "seal.json")}
            for issue in ("backward", "skip", "skip_stream", "drop_bridge", "pose", "clock"):
                with self.subTest(issue=issue):
                    rows = list(map(json.loads, base["records.jsonl"].splitlines()))
                    timing = list(map(json.loads, base["timing.jsonl"].splitlines()))
                    if issue in ("backward", "skip", "skip_stream"):
                        delta = -2 if issue == "backward" else 100000
                        for sample in rows[1]["odometry"]:
                            sample["header"]["seq"] += delta
                        for k in (2, 3):
                            timing[1]["poses"][k] += delta
                        if issue == "skip_stream":
                            for _, pose, _ in timing[1]["pose_updates"]:
                                pose["header"]["seq"] += delta
                    elif issue == "drop_bridge":
                        del timing[1]["pose_updates"][0]
                    elif issue == "pose":
                        rows[1]["odometry"][0]["pose"]["pose"]["position"]["x"] += .1
                    else:
                        timing[1]["timing"]["received"] = timing[0]["timing"]["received"]
                    def put(name, raw):
                        (folder/name).write_bytes(raw)
                        return sha256(raw).hexdigest()
                    m = json.loads(base["manifest.json"])
                    s = json.loads(base["seal.json"])
                    m["records_sha"] = put("records.jsonl", b"".join(canonical(v)+b"\n" for v in rows))
                    s["timing_sha"] = put("timing.jsonl", b"".join(canonical(v)+b"\n" for v in timing))
                    s["manifest_sha"] = put("manifest.json", canonical(m))
                    with self.assertRaises(ValueError):
                        verify(folder, put("seal.json", canonical(s)))

    def test_replay_checks_previous_pose_at_receipt_and_at_admission(self):
        cfg = replace(config(), rig=replace(config().rig, max_age_ns=90_000_000))
        with self.stream(cfg) as (f, tap):
            f.push(tap)
            tap.step()
            f.t = START+175_000_000
            with self.assertRaisesRegex(Stopped, "expired pose"):
                tap.pose(f.pose(START+100_000_000))
        with TemporaryDirectory() as tmp:
            out = Path(tmp)/"capture"
            archive = Export(out, cfg, True)
            with self.stream(cfg, record=True) as (f, tap):
                for k in range(3):
                    f.push(tap, k)
                    f.t += 1_000_000  # allow a pose to arrive before commit but after pairing
                    receipt, data = tap.step()
                    archive.append(event(receipt), data)
                seal = archive.close(receipt)
            self.assertEqual(verify(out, seal)["count"], 3)
            base = (out/"timing.jsonl").read_bytes()
            for edit in ("late_receipt", "late_lock", "both", "unadmitted", "old_format"):
                with self.subTest(edit=edit):
                    reports = list(map(json.loads, base.splitlines()))
                    update = reports[1]["pose_updates"][0]
                    if edit in ("late_receipt", "both"):
                        update[0] = [x+75_000_000 for x in update[0]]
                    if edit in ("late_lock", "both"):
                        update[2] = [x+75_000_000 for x in update[2]]
                    if edit == "unadmitted":
                        # A pose already received is still not available at first check.
                        reports[1]["pose_updates"][1][2] = [x+1 for x in reports[1]["timing"]["paired"]]
                    raw = b"".join(canonical(v)+b"\n" for v in reports)
                    (out/"timing.jsonl").write_bytes(raw)
                    meta = json.loads((out/"seal.json").read_bytes())
                    if edit == "old_format":
                        meta["format"] = "livox-tap-seal-1"
                    meta["timing_sha"] = sha256(raw).hexdigest()
                    (out/"seal.json").write_bytes(canonical(meta))
                    reason = ("previous pose" if edit in ("late_lock", "both") else
                              "pose not latest" if edit == "unadmitted" else ".+")
                    with self.assertRaisesRegex(ValueError, reason):
                        verify(out, sha256(canonical(meta)).hexdigest())

    def test_overlap_uses_pose_prefix_at_pair_not_a_later_pose(self):
        cfg = config()
        def overlap(f):
            if f.t == START+80_000_000:
                f.push(tap, 1)
            else:
                f.t += 1_000_000

        with TemporaryDirectory() as tmp:
            out = Path(tmp)/"overlap"
            archive = Export(out, cfg, True)
            with self.stream(cfg, after=overlap, record=True) as (f, tap):
                f.push(tap)
                a, raw = tap.step()
                self.assertEqual(a.pose_refs, (3, 3, 3, 3, 5))
                self.assertEqual(len(raw["pose_updates"]), 4)
                archive.append(event(a), raw)
                b, raw = tap.step()
                self.assertEqual(b.pose_refs, (5, 5, 5, 5, 5))
                self.assertEqual(len(raw["pose_updates"]), 0)
                archive.append(event(b), raw)
                seal = archive.close(b)
            self.assertEqual(verify(out, seal)["count"], 2)
            reports = list(map(json.loads, (out/"timing.jsonl").read_bytes().splitlines()))
            reports[0]["timing"]["pose_refs"][1:] = [5]*4
            raw = b"".join(canonical(v)+b"\n" for v in reports)
            (out/"timing.jsonl").write_bytes(raw)
            meta = json.loads((out/"seal.json").read_bytes())
            meta["timing_sha"] = sha256(raw).hexdigest()
            (out/"seal.json").write_bytes(canonical(meta))
            with self.assertRaisesRegex(ValueError, "pose not latest"):
                verify(out, sha256(canonical(meta)).hexdigest())

    def test_recording_capacity_must_preserve_the_pose_bridge(self):
        with self.stream(replace(config(), max_poses=2), record=True) as (f, tap):
            f.push(tap)
            tap.step()
            f.t = START+90_000_000
            tap.pose(f.pose(f.t))
            with self.assertRaisesRegex(Stopped, "bridge lost"):
                f.push(tap, 1)

    def test_stopped_run_never_has_an_accepted_seal(self):
        with TemporaryDirectory() as tmp:
            folder = Path(tmp)/"out"
            archive = Export(folder, config(), True)
            with self.stream(record=True) as (f, tap):
                f.push(tap)
                result, fields = tap.step()
                archive.append(event(result), fields)
                self.assertIsNone(archive.close(None, "input failed"))
            self.assertTrue((folder/"stopped.json").is_file())
            self.assertFalse((folder/"seal.json").exists())
            self.assertFalse((folder/"manifest.json").exists())
            self.assertTrue((folder/"records.jsonl").stat().st_size > 0)

    def test_only_explicit_calibration_and_bounded_settings(self):
        with TemporaryDirectory() as tmp:
            path = Path(tmp)/"config.json"
            original = dict(format="livox-tap-1", **asdict(config()))
            for extra in (dict(odom_source=""), dict(clock_id=""), dict(max_poses=1),
                          dict(max_poses=999999), dict(max_wait_ns=350000001),
                          dict(clock_error_ns=True), dict(lidar_topic="/input/pose"),
                          dict(accepted_tags=[]), dict(lidar_topic="/remap:=control")):
                raw = canonical(dict(original, **extra))
                path.write_bytes(raw)
                with self.assertRaises(ValueError, msg=str(extra)):
                    configuration(path, sha256(raw).hexdigest())
            obj = json.loads(canonical(original))
            obj["rig"]["body_from_lidar"][0][0] = True
            raw = canonical(obj)
            path.write_bytes(raw)
            with self.assertRaises(ValueError):
                configuration(path, sha256(raw).hexdigest())

    def test_one_nanosecond_boundary_at_return_discards_private_update(self):
        for late in (0, 1):
            def delay(f):
                f.t += 269_000_000+late
            with self.stream(after=delay) as (f, tap):
                f.push(tap)
                if late:
                    with self.assertRaisesRegex(Stopped, "expired"):
                        tap.step()
                    self.assertIsNone(tap.history)
                    with self.assertRaises(Stopped):
                        tap.current()
                    with self.assertRaises(Stopped):
                        tap.scan(f.cloud(1))
                else:
                    self.assertEqual(tap.step()[0].finished.sensor, START+349_000_000)

    def test_previous_map_expires_while_native_process_runs(self):
        def delay(f):
            if f.t > START+300_000_000:
                f.t = START+599_000_000
        with self.stream(after=delay) as (f, tap):
            f.push(tap)
            prior, _ = tap.step()
            for off in (160, 240, 300, 380):
                f.t = START+off*1_000_000
                tap.pose(f.pose(f.t))
            tap.scan(f.cloud(1, START+300_000_000))
            with self.assertRaisesRegex(Stopped, "map no longer fresh"):
                tap.step()
            self.assertIs(tap.history, prior)
            with self.assertRaises(Stopped):
                tap.current()

    def test_no_message_watchdog_two_clocks_and_sequence_errors(self):
        for issue in ("silence", "pause", "reverse", "packet_repeat", "packet_skip",
                      "pose_repeat", "pose_skip", "new_link", "new_pose_link", "wrong",
                      "latched", "bool", "string", "bad_tag", "future", "timebase",
                      "wrong_child", "wrong_pose", "empty", "too_close", "long_gap"):
            with self.subTest(issue=issue), self.stream() as (f, tap):
                f.push(tap)
                prior, _ = tap.step()
                with self.assertRaises(Stopped):
                    if issue in ("silence", "pause", "reverse"):
                        f.t += dict(silence=600_000_000, pause=2_000_000, reverse=-1)[issue]
                        f.skew = -2_000_000 if issue == "pause" else 0
                        tap.current()
                    else:
                        f.t = START+100_000_000
                        if issue == "long_gap": f.t += 100_000_000
                        pose = f.pose(f.t)
                        if issue == "pose_repeat": pose.header.seq -= 1
                        if issue == "pose_skip": pose.header.seq += 1
                        if issue == "new_pose_link": pose._connection_header = f.source.copy()
                        if issue == "wrong_child": pose.child_frame_id = "lidar"
                        if issue == "wrong_pose": pose.pose.pose.position.x = False
                        tap.pose(pose)
                        f.t += 80_000_000
                        tap.pose(f.pose(f.t))
                        scan = f.cloud(1)
                        if issue == "packet_repeat": scan.header.seq -= 1
                        if issue == "packet_skip": scan.header.seq += 1
                        if issue == "new_link": scan._connection_header = f.link.copy()
                        if issue == "wrong": scan._connection_header["callerid"] = "/other"
                        if issue == "latched": scan._connection_header["latching"] = "1"
                        if issue == "bool": scan.points[1].z = True
                        if issue == "string": scan.points[1].x = "1"
                        if issue == "bad_tag": scan.points[0].tag = 0
                        if issue == "future": scan.points[-1].offset_time += 1
                        if issue == "timebase": scan.timebase += 1
                        if issue == "empty": scan.point_num, scan.points = 0, []
                        if issue == "too_close": scan = f.cloud(1, START+89_999_999)
                        tap.scan(scan)
                self.assertIs(tap.history, prior)
                with self.assertRaises(Stopped):
                    tap.current()

    def test_queue_overflow_and_missing_pose_history_are_terminal(self):
        with self.stream() as (f, tap):
            f.push(tap)
            with self.assertRaisesRegex(Stopped, "overrun"):
                f.push(tap, 1)
            self.assertIsNone(tap.history)
        with self.stream(replace(config(), max_poses=2)) as (f, tap):
            for i in range(3):
                f.t = START+i*40_000_000
                tap.pose(f.pose(f.t))
            with self.assertRaisesRegex(Stopped, "early pose"):
                tap.scan(f.cloud())
