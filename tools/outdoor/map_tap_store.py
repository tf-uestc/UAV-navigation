"""Local, exclusive export and verification for the receive-only map tap."""
from bisect import bisect_left, bisect_right
from collections import deque
from dataclasses import asdict
from hashlib import sha256
from itertools import zip_longest
import json
from pathlib import Path

import numpy as np

from adapters.ros import _messages as msg
from adapters.ros.map_tap import TapConfig, Tick, _age, _pose
from adapters.ros.outdoor import SensorRig
from navigation_core.outdoor.map_replay import ADMIT_NS, FRESH_NS, Geometry, Packet
from .map_replay import _file, _load, _message, _summary, replay
from .map_window import HEADER_SHA


def canonical(value):
    return json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False,
                      default=lambda obj: obj.tolist() if isinstance(obj, np.ndarray) else vars(obj)).encode()


def _checked(path, digest):
    with _file(path) as stream:
        raw = stream.read()
    if sha256(raw).hexdigest() != digest:
        raise ValueError("local file digest mismatch")
    return _load(raw)


def configuration(path, digest):
    raw = _checked(path, digest)
    if raw.pop("format") != "livox-tap-1":
        raise ValueError("expected tap configuration v1")
    rig = raw.pop("rig")
    for field in ("body_from_child", "body_from_lidar", "body_from_optical", "enu_from_parent"):
        if not all(type(v) in (int, float) for row in rig[field] for v in row):
            raise ValueError("nonnumeric mount")
    for field in ("min_range_m", "max_range_m", "uint16_unit_m"):
        if rig[field] is not None and type(rig[field]) not in (int, float):
            raise ValueError("nonnumeric calibration")
    return TapConfig(rig=SensorRig(**rig), geometry=Geometry(**raw.pop("geometry")), **raw)


def capture(message, poses):
    """Copy only fields used by the calibrated decoder, before callback return."""
    h = message.header
    header = dict(seq=h.seq, frame_id=h.frame_id, stamp=dict(secs=h.stamp.secs, nsecs=h.stamp.nsecs))
    points = [dict(offset_time=p.offset_time, x=p.x, y=p.y, z=p.z, tag=p.tag,
                   reflectivity=p.reflectivity, line=p.line) for p in message.points]
    scan = dict(header=header, timebase=message.timebase, lidar_id=message.lidar_id,
                point_num=message.point_num, points=points)
    return dict(message=scan, odometry=poses)


def event(receipt, *, full=True):
    snap = receipt.snapshot
    timing = {key: getattr(receipt, key) for key in
              ("origin", "received", "checked", "paired", "queued", "submitted", "finished")}
    timing["pose_refs"] = receipt.pose_refs
    # Full-map audit counts are opt-in on the ROS path. The entire immutable
    # snapshot remains available from the API in either mode.
    fields = _summary(snap) if full else dict(packet=asdict(snap.packet), lo=snap.lo, shape=snap.shape,
                                             first_ns=snap.first_ns, last_ns=snap.last_ns,
                                             groups=snap.groups, rays_sha=snap.rays_sha)
    return dict(sequence=snap.packet.sequence, poses=receipt.poses, timing=timing, **fields)


def _put(path, payload):
    with path.open("xb") as stream:
        stream.write(payload)
    return sha256(payload).hexdigest()


def _seal(folder, filename):
    digest = sha256()
    with _file(folder/filename) as stream:
        for block in iter(lambda: stream.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


class Export:
    """New directory only. No complete seal is emitted for an interrupted run."""
    def __init__(self, folder: Path, cfg, record):
        folder.mkdir(exist_ok=False)
        self.folder, self.cfg, self.record = folder, cfg, record
        self.config_sha = _put(folder/"config.json", canonical(dict(format="livox-tap-1", **asdict(cfg))))
        self.history = sha256()
        self.count = 0
        self.times = (folder/"timing.jsonl").open("xb")
        self.rows = (folder/"records.jsonl").open("xb") if record else None

    def append(self, report, fields):
        source = self.cfg.session
        if self.record:
            if fields is None:
                raise ValueError("missing original message")
            row = dict(clock_id=source.clock_id, calibration_id=source.calibration_id,
                       packet=report["packet"], message=fields["message"], odometry=fields["odometry"])
            self.rows.write(canonical(row)+b"\n")
        self.history.update(canonical({k: v for k, v in report.items()
                                       if k not in ("poses", "timing", "sequence")})+b"\n")
        updates = fields["pose_updates"] if self.record else []
        self.times.write(canonical(dict(report, pose_updates=updates))+b"\n")
        self.count += 1

    def close(self, receipt, failure=None):
        self.times.close()
        if self.rows is not None:
            self.rows.close()
        if failure is not None or not self.count:
            _put(self.folder/"stopped.json", canonical(dict(failure=failure, count=self.count)))
            return None
        snap = receipt.snapshot
        with (self.folder/"last.npz").open("xb") as f:
            np.savez(f, cells=snap.cells, lo=snap.lo, origin=snap.geometry.origin_enu,
                     resolution=snap.geometry.resolution_m, sequence=snap.packet.sequence)
        seal = dict(format="livox-tap-seal-2", count=self.count, header_sha=HEADER_SHA,
                    config_sha=self.config_sha, history_sha=self.history.hexdigest(),
                    timing_sha=_seal(self.folder, "timing.jsonl"),
                    snapshot_sha=_seal(self.folder, "last.npz"), manifest_sha=None)
        if self.record:
            cfg = asdict(self.cfg)
            manifest = {k: cfg[k] for k in ("clock_id", "rig", "geometry", "lidar_id",
                                           "accepted_tags", "min_interval_ns")}
            manifest.update(format="livox-grid-1", count=self.count,
                            records_sha=_seal(self.folder, "records.jsonl"))
            seal["manifest_sha"] = _put(self.folder/"manifest.json", canonical(manifest))
        return _put(self.folder/"seal.json", canonical(seal))


def _le(first, last):
    return first.sensor <= last.sensor and first.mono <= last.mono


def _history_at(cfg, history, updates, checks, refs, synced, previous_finish):
    """Replay the actual pose admissions, then select the causal prefix at each step."""
    limit = min(cfg.rig.max_age_ns, FRESH_NS-1)
    if not isinstance(updates, list) or len(updates) > cfg.max_poses:
        raise ValueError("pose evidence outside history capacity")
    for tick, value, accepted in updates:
        observed, admitted = Tick(*tick), Tick(*accepted)
        stamp, order, pose = _pose(_message(value), cfg.rig)
        if (not synced(observed) or not synced(admitted) or not _le(admitted, checks[-1])
                or (previous_finish and not _le(previous_finish, admitted))
                or canonical(pose) != canonical(value)):
            raise ValueError("invalid pose receipt")
        _age(stamp, observed, admitted, limit, cfg.clock_error_ns, "new pose")
        if history:
            last_stamp, last_order, _, seen, ready = history[-1]
            if (order != last_order+1 or not 0 < stamp-last_stamp <= cfg.rig.max_pose_gap_ns
                    or observed.sensor <= seen.sensor or observed.mono <= seen.mono
                    or not _le(ready, admitted)):
                raise ValueError("odometry sequence or timing gap")
            # Receiving a future replacement cannot extend the previous pose's
            # lifetime, including while it waits for the monitor lock.
            _age(last_stamp, seen, admitted, limit, cfg.clock_error_ns, "previous pose")
        history.append((stamp, order, pose, observed, admitted))
    if (not history or len(refs) != 5 or any(type(n) is not int for n in refs)
            or refs != sorted(refs) or refs[-1] != history[-1][1]):
        raise ValueError("invalid pose watermarks")
    all_poses = list(history)
    for ref, check in zip(refs, checks):
        index = ref-all_poses[0][1]
        if not 0 <= index < len(all_poses):
            raise ValueError("missing referenced pose")
        stamp, _, _, observed, ready = all_poses[index]
        if (not _le(ready, check) or (index+1 < len(all_poses)
                                     and not _le(check, all_poses[index+1][4]))):
            raise ValueError("pose not latest at recorded check")
        _age(stamp, observed, check, limit, cfg.clock_error_ns, "recorded pose")
    last = refs[1]-all_poses[0][1]+1
    return all_poses[max(0, last-cfg.max_poses):last]


def _check_times(cfg, reports, records):
    before = origin = previous_times = None
    # One scan may arrive while the preceding two are active and queued.
    # Retain the old bracket and at most three further bounded intervals.
    history = deque(maxlen=4*cfg.max_poses)
    count = 0
    trail = sha256()
    for row, evidence in zip_longest(reports, records):
        if not row or not evidence:
            raise ValueError("unpaired evidence")
        r = _load(row)
        raw = _load(evidence)
        seq, times, poses = r.pop("sequence"), r.pop("timing"), r.pop("poses")
        p = Packet(**r["packet"])
        t = [Tick(*times[k]) for k in ("received", "paired", "queued", "submitted", "finished")]
        start, paired, end = t[0], t[1], t[-1]
        origin = origin or Tick(*times["origin"])
        def synced(q):
            return (all(type(v) is int and v > 0 for v in q) and
                    q.sensor >= origin.sensor and q.mono >= origin.mono and
                    abs((q.sensor-origin.sensor)-(q.mono-origin.mono)) <= cfg.clock_error_ns)
        checks = [Tick(*times["checked"]), *t[1:]]
        if not synced(checks[0]) or not _le(start, checks[0]) or not _le(checks[0], paired):
            raise ValueError("inconsistent live timing evidence")
        active = _history_at(cfg, history, r.pop("pose_updates"), checks, times["pose_refs"],
                             synced, previous_times[-1] if previous_times else None)
        stamps = [v[0] for v in active]
        a, b = bisect_right(stamps, r["first_ns"])-1, bisect_left(stamps, r["last_ns"])
        odom = [v[2] for v in active[a:b+1]]
        if a < 0 or b >= len(stamps) or not odom or canonical(odom) != canonical(raw["odometry"]):
            raise ValueError("odometry bracket differs from accepted stream")
        if (raw["packet"] != r["packet"] or type(seq) is not int or
                msg.integer(raw["message"]["header"]["seq"], 2**32-1) != seq or
                poses != [msg.stamp(odom[0], cfg.rig.odom_parent), msg.stamp(odom[-1], cfg.rig.odom_parent),
                          odom[0].header.seq, odom[-1].header.seq]):
            raise ValueError("different recorded packet or pose bounds")
        if (seq != p.sequence or not synced(origin) or Tick(*times["origin"]) != origin
                or not all(map(synced, t))
                or any(a.sensor > b.sensor or a.mono > b.mono for a, b in zip(t, t[1:]))
                or paired != (p.arrival_ns, p.arrival_mono_ns) or end != (p.finish_ns, p.finish_mono_ns)
                or max(end.sensor-p.start_ns, start.sensor-p.start_ns+end.mono-start.mono)
                   + cfg.clock_error_ns > ADMIT_NS
                or max(paired.sensor-start.sensor, paired.mono-start.mono) > cfg.max_wait_ns
                or not (poses[0] <= r["first_ns"] <= r["last_ns"] <= poses[1] <= paired.sensor
                        and poses[2] <= poses[3] and r["last_ns"] <= start.sensor)
                or r["previous_fresh"] != (before is not None)
                or (before and (seq != before.sequence+1 or t[3].mono < before.finish_mono_ns
                                or t[3].sensor < before.finish_ns
                                or start.sensor <= previous_times[0].sensor
                                or start.mono <= previous_times[0].mono
                                or start.sensor < previous_times[2].sensor
                                or start.mono < previous_times[2].mono
                                or paired.sensor < previous_times[3].sensor
                                or paired.mono < previous_times[3].mono
                                or end.sensor+cfg.clock_error_ns-before.start_ns >= FRESH_NS
                                or end.mono-before.finish_mono_ns >= FRESH_NS))):
            raise ValueError("inconsistent live timing evidence")
        trail.update(canonical(r)+b"\n")
        count += 1
        before, previous_times = p, t
    return count, trail.hexdigest()


def verify(folder, seal_sha):
    """Replay with the existing independently pinned file reader and compare every grid digest."""
    seal = _checked(folder/"seal.json", seal_sha)
    cfg = configuration(folder/"config.json", seal["config_sha"])
    if (seal["format"] != "livox-tap-seal-2" or not seal["manifest_sha"]
            or seal["header_sha"] != HEADER_SHA or (folder/"stopped.json").exists()
            or _seal(folder, "timing.jsonl") != seal["timing_sha"]
            or _seal(folder, "last.npz") != seal["snapshot_sha"]):
        raise ValueError("missing raw capture or invalid evidence")
    with _file(folder/"timing.jsonl") as rows, _file(folder/"records.jsonl") as records:
        count, trail = _check_times(cfg, rows, records)
    manifest = _checked(folder/"manifest.json", seal["manifest_sha"])
    if any(canonical(manifest[k]) != canonical(v) for k, v in asdict(cfg).items() if k in
           ("rig", "geometry", "clock_id", "lidar_id", "accepted_tags", "min_interval_ns")):
        raise ValueError("manifest does not match configuration")
    replayed = replay(folder/"manifest.json", folder/"records.jsonl", seal["manifest_sha"])
    if (not count or count != seal["count"] or count != replayed["count"]
            or trail != seal["history_sha"] or trail != replayed["history_sha"]):
        raise ValueError("different replay history")
    with np.load(folder/"last.npz", allow_pickle=False) as saved:
        cells = saved["cells"]
        last = replayed["last"]
        if (cells.dtype != np.uint8 or list(cells.shape) != list(last["shape"])
                or sha256(cells.tobytes()).hexdigest() != last["grid_sha"]
                or not np.array_equal(saved["lo"], last["lo"])
                or not np.array_equal(saved["origin"], cfg.geometry.origin_enu)
                or saved["resolution"].item() != cfg.geometry.resolution_m
                or saved["sequence"].item() != last["packet"]["sequence"]):
            raise ValueError("incorrect final snapshot")
    return replayed
