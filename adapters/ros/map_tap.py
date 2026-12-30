"""Single-session receive-only map. Transport and clocks are injected, never discovered."""
from bisect import bisect_left, bisect_right
from collections import deque
from dataclasses import dataclass, replace
from functools import wraps
from math import isfinite
import re
from threading import Condition
from time import monotonic_ns
from types import SimpleNamespace as NS
from typing import NamedTuple

import numpy as np

from navigation_core.outdoor.map_replay import ADMIT_NS, FRESH_NS, Geometry, Packet, Snapshot
from . import _messages as msg
from .map_replay import _bulk, _source, livox_session
from .outdoor import SensorReader, SensorRig


class Stopped(ValueError):
    """This session can no longer supply a current map. Start with a new empty worker."""


def _check(condition, reason):
    if not condition:
        raise Stopped(reason)


@dataclass(frozen=True)
class TapConfig:
    rig: SensorRig
    geometry: Geometry
    clock_id: str
    lidar_id: int
    accepted_tags: tuple
    min_interval_ns: int
    lidar_topic: str
    odom_topic: str
    lidar_source: str
    odom_source: str
    max_poses: int
    max_wait_ns: int
    clock_error_ns: int

    def __post_init__(self):
        _check(isinstance(self.rig, SensorRig) and isinstance(self.geometry, Geometry),
               "explicit calibration and map required")
        for name in (self.lidar_topic, self.odom_topic, self.lidar_source, self.odom_source):
            _check(type(name) is str and re.fullmatch(r"(/[A-Za-z0-9_]+)+", name),
                   "expected absolute ROS names")
        _check(self.lidar_topic != self.odom_topic, "ambiguous topics")
        msg.integer(self.max_poses, 4096, 2)
        msg.integer(self.max_wait_ns, ADMIT_NS, 1)
        msg.integer(self.clock_error_ns, ADMIT_NS-1, 1)
        _check(type(self.accepted_tags) in (list, tuple), "expected explicit accepted tags")
        object.__setattr__(self, "accepted_tags", tuple(self.accepted_tags))
        _check(self.session.min_interval_ns < FRESH_NS, "packet period exceeds freshness budget")

    @property
    def session(self):
        return livox_session(self.rig, self.clock_id, self.lidar_id, self.accepted_tags,
                             self.min_interval_ns)


class Tick(NamedTuple):
    sensor: int
    mono: int


def _age(start, received, now, limit, error, source):
    """Age from original receipt, identical for live checks and evidence verification."""
    age = max(now.sensor-start, received.sensor-start+now.mono-received.mono)
    _check(start <= received.sensor <= now.sensor and received.mono <= now.mono,
           "future or reversed "+source)
    if age+error > limit:
        raise Stopped(f"expired {source}, age_ns={age}, limit_ns={limit}")


@dataclass(frozen=True)
class Receipt:
    snapshot: Snapshot
    origin: Tick
    received: Tick
    checked: Tick
    paired: Tick
    queued: Tick
    submitted: Tick
    finished: Tick
    poses: tuple  # actual bracketing first/last stamps and sequence numbers
    pose_refs: tuple  # latest seq at check, pair, enqueue, submit, finish


class _Scan(NamedTuple):
    packet: Packet
    received: Tick
    checked: Tick
    paired: Tick
    queued: Tick
    poses: tuple
    pose_refs: tuple
    beams: tuple
    export: object


def _strict(method):
    @wraps(method)
    def guarded(self, *args, **kwargs):
        try:
            return method(self, *args, **kwargs)
        except Exception as exc:
            self.stop(str(exc) or type(exc).__name__)
            raise Stopped(self.failure) from exc
    return guarded


def _pose(sample, rig):
    # Keep no mutable transport objects apart from the connection identity token.
    stamp = msg.stamp(sample, rig.odom_parent)
    seq = msg.integer(sample.header.seq, 2**32-1)
    _check(sample.child_frame_id == rig.odom_child, "wrong odometry child")
    p, q = sample.pose.pose.position, sample.pose.pose.orientation
    values = p.x, p.y, p.z, q.x, q.y, q.z, q.w
    _check(all((type(v) in (int, float) or isinstance(v, (np.integer, np.floating)))
               and isfinite(v) for v in values), "invalid pose number")
    x, y, z, a, b, c, d = map(float, values)
    _check(abs(np.linalg.norm([a, b, c, d])-1.) <= .01, "invalid odometry rotation")
    sec, ns = divmod(stamp, 10**9)
    header = NS(seq=seq, frame_id=rig.odom_parent, stamp=NS(secs=sec, nsecs=ns))
    pose = NS(position=NS(x=x, y=y, z=z), orientation=NS(x=a, y=b, z=c, w=d))
    return stamp, seq, NS(header=header, child_frame_id=rig.odom_child, pose=NS(pose=pose))


class MapTap:
    """One LiDAR callback, one pose callback, one serial consumer and a watchdog.

    The private kernel is disposable. Its tentative map is never exposed. Any
    fault invalidates this session permanently, including a late native reply.
    """
    def __init__(self, config: TapConfig, grid, clock, *, capture=None):
        self.config = replace(config, rig=replace(config.rig))
        self._session = self.config.session
        self._grid, self._clock, self._capture = grid, clock, capture
        self._cv = Condition()
        self._poses = deque(maxlen=config.max_poses)
        self._recorded_seq = None
        self._links = {}
        self._origin = self._last_tick = self._sample()
        self._last_pose = self._last_scan = None
        self._incoming = self._pending = self._busy = None
        self._history = self._failure = None

    @property
    def failure(self):
        return self._failure

    @property
    def history(self):
        """Last completed receipt for diagnostics only. It can be stale or revoked."""
        return self._history

    def stop(self, reason):
        with self._cv:
            self._failure = self._failure or str(reason) or "closed session"
            self._pending = None
            self._cv.notify_all()

    def _sample(self):
        sensor, mono = self._clock()
        return Tick(msg.integer(sensor, lower=1), msg.integer(mono, lower=1))

    def _clock_ok(self, sample):
        base = self._origin
        _check(sample.sensor >= base.sensor and sample.mono >= base.mono and
               abs((sample.sensor-base.sensor)-(sample.mono-base.mono))
               <= self.config.clock_error_ns, "clock divergence")

    def _age(self, start, received, now, limit, source):
        # Count both time before the first callback and monotonic elapsed time
        # since it. Waiting for the pose bracket must not buy extra time.
        _age(start, received, now, limit, self.config.clock_error_ns, source)

    def _tick(self):
        _check(self._failure is None, self._failure)
        now = self._sample()
        self._clock_ok(now)
        prev = self._last_tick
        _check(now.sensor >= prev.sensor and now.mono >= prev.mono, "clock reversal")
        self._last_tick = now
        if self._last_pose:
            self._age(*self._last_pose, now, min(self.config.rig.max_age_ns, FRESH_NS-1), "pose")
        if self._incoming:
            self._age(*self._incoming, now, ADMIT_NS, "incoming scan")
        for scan, stage in ((self._pending, "queued scan"), (self._busy, "submitted scan")):
            if scan is not None:
                self._age(scan.packet.start_ns, scan.received, now, ADMIT_NS, stage)
        if self._history:
            _check(self._history.snapshot.fresh_at(now.sensor+self.config.clock_error_ns, now.mono),
                   "map no longer fresh")
        return now

    @_strict
    def current(self):
        """Also call periodically during silence. A stale receipt raises Stopped."""
        with self._cv:
            self._tick()
            return self._history

    @_strict
    def warmed(self):
        with self._cv:
            self._tick()
            return (len(self._poses) >= 2 and self._poses[-1][0]-self._poses[0][0]
                    >= min(ADMIT_NS, self.config.rig.max_scan_ns))

    def _bind(self, message, lidar, received):
        self._clock_ok(received)
        link = message._connection_header
        expected = self.config.lidar_source if lidar else self.config.odom_source
        _check(type(link) is dict and link.get("callerid") == expected
               and link.get("latching", "0") == "0", "unexpected or latched source")
        # A ROS1 transport owns one header. Keeping the object alive prevents
        # reuse of its id after a reconnect, even under the same publisher name.
        _check(self._links.setdefault(lidar, link) is link, "publisher reconnected")

    @_strict
    def pose(self, sample):
        received = self._sample()
        with self._cv:
            now = self._tick()
            self._bind(sample, False, received)
            stamp, seq, pose = _pose(sample, self.config.rig)
            self._age(stamp, received, now, min(self.config.rig.max_age_ns, FRESH_NS-1), "pose")
            if self._poses:
                t, n = self._poses[-1][:2]
                _check(seq == n+1 and 0 < stamp-t <= self.config.rig.max_pose_gap_ns,
                       "odometry sequence or timestamp gap")
                _check(received.mono > self._last_pose[1].mono and
                       received.sensor > self._last_pose[1].sensor, "odometry clock stopped")
            self._poses.append((stamp, seq, pose, received, now))
            self._last_pose = stamp, received
            self._cv.notify_all()

    def _bracket(self, first, last, received):
        deadline = monotonic_ns()+self.config.max_wait_ns
        while True:
            now = self._tick()
            cost = max(now.mono-received.mono, now.sensor-received.sensor)
            left = min(self.config.max_wait_ns-cost, deadline-monotonic_ns())
            # Hold the transport callback, not a second registered scan. The
            # original pose-wait and end-to-end deadlines continue to run.
            if self._pending is not None:
                _check(left > 0, "LiDAR input overrun")
                self._cv.wait(min(.005, left*1e-9))
                continue
            _check(left >= 0, "pose bracket timeout")
            _check(self._poses and self._poses[0][0] <= first, "missing early pose")
            if self._poses[-1][0] >= last:
                times = [p[0] for p in self._poses]
                a, b = bisect_right(times, first)-1, bisect_left(times, last)
                return now, tuple(self._poses)[a:b+1]
            _check(left > 0, "pose bracket timeout")
            self._cv.wait(min(.01, left*1e-9))

    @_strict
    def scan(self, message):
        """Freeze the complete physical packet before returning to the transport."""
        received = self._sample()
        cfg = self.config
        with self._cv:
            now = self._tick()
            self._bind(message, True, received)
            _check(self._incoming is None, "concurrent LiDAR callbacks")
            seq = msg.integer(message.header.seq, 2**32-1)
            start = msg.stamp(message, cfg.rig.lidar_frame)
            count = msg.integer(message.point_num, msg.MAX_POINTS, 1)
            _check(start == msg.integer(message.timebase) and count == len(message.points),
                   "unpaired message or wrong count")
            first = start+msg.integer(message.points[0].offset_time, 2**32-1)
            last = start+msg.integer(message.points[-1].offset_time, 2**32-1)
            _check(start <= first <= last <= received.sensor and last-start < cfg.rig.max_scan_ns,
                   "future firing or wrong packet span")
            self._age(start, received, now, ADMIT_NS, "raw scan")
            _check(self._poses, "missing early pose")
            checked_seq = self._poses[-1][1]
            if self._last_scan:
                prior, begin, end, seen, queued = self._last_scan
                _check(seq == prior+1 and start-begin >= cfg.min_interval_ns and start > end and
                       received.sensor > seen.sensor and received.mono > seen.mono and
                       received.sensor >= queued.sensor and received.mono >= queued.mono,
                       "LiDAR sequence or timestamp gap")
            self._incoming = start, received
            paired, rows = self._bracket(first, last, received)
            paired_seq = self._poses[-1][1]
            if self._capture:
                n = self._recorded_seq
                _check(n is None or self._poses[0][1] <= n+1, "recording pose bridge lost")
        poses = tuple(p[2] for p in rows)
        reader = SensorReader(cfg.rig, poses, clock_id=cfg.clock_id, now_ns=paired.sensor)
        initial = Packet(seq, start, count, *paired, *paired)
        source = _source(reader, message, initial, cfg.lidar_id, cfg.accepted_tags, cfg.min_interval_ns)
        _check(source == self._session, "session or calibration changed")
        beams = _bulk(reader, message, initial, cfg.lidar_id, cfg.accepted_tags)
        _check(first == beams[1][0] and last == beams[1][-1], "message changed while decoding")
        export = self._capture(message, poses) if self._capture else None
        with self._cv:
            queued = self._tick()
            bounds = rows[0][0], rows[-1][0], rows[0][1], rows[-1][1]
            refs = checked_seq, paired_seq, self._poses[-1][1]
            self._pending = _Scan(initial, received, now, paired, queued, bounds, refs, beams, export)
            self._last_scan = seq, start, last, received, queued
            self._incoming = None
            self._cv.notify_all()

    @_strict
    def step(self):
        """Return one newly accepted receipt and optional original recording, or None."""
        with self._cv:
            submitted = self._tick()
            _check(self._busy is None, "multiple map consumers")
            scan = self._pending
            if scan is None:
                return None
            self._busy, self._pending = scan, None
            submitted_seq = self._poses[-1][1]
            self._cv.notify_all()
        draft = replace(scan.packet, finish_ns=submitted.sensor, finish_mono_ns=submitted.mono)
        cloud, stamps, origins, rays, ranges = scan.beams
        sink = self._grid.receiver(self._session, draft, measured_rays=rays, measured_ranges=ranges)
        sink.integrate_registered(cloud, stamps, origins)
        with self._cv:
            # A watchdog or a callback may have revoked the stream while the native
            # process was running. Recheck the actual clocks before any public write.
            finished = self._tick()
            tentative = self._grid.latest
            _check(tentative.geometry == self.config.geometry and tentative.packet == draft and
                   tentative.session == self._session and
                   tentative.previous_fresh == (self._history is not None), "invalid map inheritance")
            actual = replace(draft, finish_ns=finished.sensor, finish_mono_ns=finished.mono)
            if self._history:
                prior = self._history.finished
                _check(finished.sensor > prior.sensor and finished.mono > prior.mono,
                       "stopped completion clock")
            refs = scan.pose_refs+(submitted_seq, self._poses[-1][1])
            if self._capture:
                # Include every pose through commit, even when the next packet
                # has already been registered concurrently. Do not deduce pose
                # availability at earlier steps from this interval's last pose.
                n = self._recorded_seq
                needed = n+1 if n is not None else min(refs[0], scan.poses[2])
                _check(self._poses[0][1] <= needed, "recording pose bridge lost")
                scan.export["pose_updates"] = tuple(
                    (t, pose, admitted) for _, i, pose, t, admitted in self._poses if n is None or i > n)
                self._recorded_seq = refs[-1]
            result = Receipt(replace(tentative, packet=actual), self._origin, scan.received, scan.checked,
                             scan.paired, scan.queued, submitted, finished, scan.poses, refs)
            self._history, self._busy = result, None
            return result, scan.export
