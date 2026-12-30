"""Stream planner-local OGW1 evidence without contacting ROS or the controller.

A torn tail leaves the preceding records accessible, with complete=False and a
tail_error. Corruption of a complete record raises WitnessError. Scan matching
is exact, never nearest-time. All time stamps remain integers in nanoseconds.
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path
import struct
from typing import BinaryIO, Iterator
import uuid
import zlib

import numpy as np

MAGIC = b"OGW1\r\n\x1a\n"
FRAME = struct.Struct("<III")
MAX_BYTES = 6 << 20
MAX_CELLS = 8 << 20


class WitnessError(ValueError):
    """The file contradicts the OGW1 format or its evidence chain."""


def _require(condition, message):
    if not condition:
        raise WitnessError(message)


def _integer(value, minimum=0, maximum=(1 << 64) - 1):
    _require(type(value) is int and minimum <= value <= maximum, "invalid integer")
    return value


def _number(value, minimum=-math.inf):
    _require(type(value) in (int, float) and math.isfinite(value) and value >= minimum,
             "invalid number")
    return value


def _xyz(value, count=3, *, indices=False):
    _require(isinstance(value, list) and len(value) == count, "invalid coordinate dimensions")
    for v in value:
        if indices:
            _integer(v, 0, 2**31 - 1)
        else:
            _number(v)
    return tuple(value)


def _point(xyz):
    point = np.asarray(xyz, dtype=np.float64)
    if point.shape != (3,) or not np.isfinite(point).all():
        raise ValueError("expected a finite planner-local xyz triple")
    return point


def _overlap(a, b):
    """Return absolute-index overlap slices in the two local arrays."""
    lo_a = np.asarray(a["lo"])
    lo_b = np.asarray(b["lo"])
    start = np.maximum(lo_a, lo_b)
    stop = np.minimum(lo_a + a["shape"], lo_b + b["shape"])
    if np.any(start >= stop):
        return None
    return tuple(tuple(slice(x, y) for x, y in zip(start - lo, stop - lo)) for lo in (lo_a, lo_b))


@dataclass(frozen=True)
class Grid:
    metadata: dict
    voxels: np.ndarray  # xyz order, z fastest. Low 3 bits evidence, bit 3 inflation.
    cloud_xyz: np.ndarray | None  # original little-endian sensor FLU, when embedded

    @property
    def evidence(self):
        return self.voxels & 7

    @property
    def inflated(self):
        return (self.voxels & 8) != 0

    def index(self, xyz):
        """Absolute voxel index using the planner's multiply-by-reciprocal rule."""
        return tuple(math.floor(x) for x in (
            (_point(xyz) - self.metadata["origin"]) * (1.0 / self.metadata["resolution"])
        ))

    def voxel(self, xyz):
        """Return (evidence, inflated), or None outside the recorded slice."""
        index = tuple(a - b for a, b in zip(self.index(xyz), self.metadata["lo"]))
        if not all(0 <= i < n for i, n in zip(index, self.voxels.shape)):
            return None
        value = int(self.voxels[index])
        return value & 7, bool(value & 8)


@dataclass(frozen=True)
class Binding:
    metadata: dict
    grid: Grid | None

    def sample(self, xyz) -> str:
        """Explain one validation sample. A missing slice or stale map cannot certify space."""
        g, m = self.grid, self.metadata
        if g is None:
            return "unbound"
        if not m["fresh"] or not g.metadata["fresh"]:
            return "stale"
        voxel = g.voxel(xyz)
        if voxel is None:
            return "outside_slice"
        evidence, inflated = voxel
        if inflated:
            return "inflated"
        if evidence:
            return "free" if evidence == 1 else "occupied"
        anchor = m["body_xyz"]
        delta = _point(xyz) - anchor
        if g.index(xyz) == g.index(anchor) or np.linalg.norm(delta) <= m["anchor_tolerance"]:
            return "unknown_at_anchor"
        # Eigen's q.conjugate() * vector, using the recorded xyzw components.
        axis = -np.asarray(m["body_xyzw"][:3])
        uv = 2.0 * np.cross(axis, delta)
        local = delta + m["body_xyzw"][3] * uv + np.cross(axis, uv)
        half = np.asarray(m["body_half"])
        if np.all(half > 0) and np.all(np.abs(local) <= half + m["voxel_half"]):
            return "unknown_in_body"
        return "unknown"


def unknown_to_observed(previous: Grid, current: Grid) -> int:
    """Count independent evidence transitions only within the common absolute window.

    Do not count newly entering window edges, changes of the inflation bit,
    different sessions, or gaps due to a lost snapshot.
    """
    a, b = previous.metadata, current.metadata
    _require(all(a[k] == b[k] for k in ("session", "origin", "resolution", "dropped_grids"))
             and a["scan_ns"] < b["scan_ns"], "non-comparable snapshots")
    overlap = _overlap(a, b)
    if overlap is None:
        return 0
    x, y = overlap
    return int(np.count_nonzero(((previous.voxels[x] & 7) == 0) &
                                ((current.voxels[y] & 7) != 0)))


def _decode_grid(m, data, last):
    for k in ("scan_ns", "fusion_ros_ns", "fusion_wall_ns"):
        _integer(m[k], 1)
    _integer(m["base_scan_ns"])
    _integer(m["ceiling_index"], -1, 2**31 - 1)
    _integer(m["point_count"], 8, 65536)
    _integer(m["cloud_crc32"], 0, 2**32 - 1)
    _xyz(m["origin"])
    _xyz(m["laser_xyz"])
    _xyz(m["laser_xyzw"], 4)
    _require(_number(m["resolution"]) > 0 and _number(m["max_ray_m"]) > 0, "invalid geometry")
    _require(type(m["embedded"]) is bool and type(m["previous_fresh"]) is bool, "invalid flags")
    lo, shape = _xyz(m["lo"], indices=True), _xyz(m["shape"], indices=True)
    left, right = _xyz(m["window_lo"], indices=True), _xyz(m["window_hi"], indices=True)
    _require(all(i <= j for i, j in zip(left, right)) and lo[:2] == left[:2] and
             all(shape[i] == right[i] - left[i] + 1 for i in range(2)), "bad horizontal window")
    inv = 1.0 / m["resolution"]
    z0 = max(left[2], math.floor((0.90 - m["origin"][2]) * inv))
    z1 = min(right[2], math.floor((2.00 - m["origin"][2]) * inv))
    _require(lo[2] == z0 and shape[2] == max(0, z1 - z0 + 1), "bad vertical window")
    count = math.prod(shape)
    _require(max(shape) <= 4096 and count <= MAX_CELLS, "oversized window")
    size = (count + 1) // 2
    cloud_size = 12 * m["point_count"] if m["embedded"] else 0
    _require(len(data) == size + cloud_size, "wrong payload size")
    _require(not count % 2 or data[size - 1] < 16, "invalid nibble padding")
    cloud = None
    if m["embedded"]:
        _require(last is None and zlib.crc32(data[size:]) == m["cloud_crc32"], "bad embedded cloud")
        cloud = np.frombuffer(data, dtype="<f4", offset=size).reshape((-1, 3))
        _require(np.isfinite(cloud).all(), "non-finite cloud")
    packed = np.frombuffer(data, dtype=np.uint8, count=size)
    cells = np.empty(count, dtype=np.uint8)
    cells[::2] = packed & 15
    cells[1::2] = packed[:count // 2] >> 4
    cells = cells.reshape(shape)
    if last is not None:
        _require(m["scan_ns"] > last.metadata["scan_ns"], "non-increasing scan")
    if m["base_scan_ns"]:
        _require(last is not None and last.metadata["scan_ns"] == m["base_scan_ns"] and
                 all(m[k] == last.metadata[k] for k in ("resolution", "origin", "dropped_grids")),
                 "missing delta base")
        overlap = _overlap(m, last.metadata)
        if overlap is not None:
            x, y = overlap
            cells[x] ^= last.voxels[y]
    _require(not np.any((cells & 7) > 4), "invalid occupancy evidence")
    cells.setflags(write=False)
    return Grid(m, cells, cloud)


def _decode_binding(m, data, last):
    _require(not data, "unexpected spline payload")
    for k in ("validation_ros_ns", "goal", "scan_ns"):
        _integer(m[k])
    _integer(m["trajectory"], -(1 << 63), (1 << 63) - 1)
    _xyz(m["body_xyz"])
    _xyz(m["body_xyzw"], 4)
    _xyz(m["body_half"])
    _number(m["voxel_half"], 0)
    _number(m["anchor_tolerance"], 0)
    _require(_number(m["sample_step_s"]) in (0.01, 0.04), "invalid sampling interval")
    if last is None or last.metadata["scan_ns"] != m["scan_ns"]:
        return Binding(m, None)
    g = last.metadata
    _require(m["voxel_half"] == g["resolution"] * 0.5 and
             m["anchor_tolerance"] == min(0.05, m["voxel_half"]) and
             all(m[k] == g[k] for k in ("inflation_cells", "inflation_m")), "guard mismatch")
    return Binding(m, last)


class Witness:
    """One file, one session. Iterate to EOF before checking completion or counters."""

    def __init__(self, path):
        self.path = Path(path)
        self.session = None
        self.complete = False
        self.tail_error = None
        self.dropped_grids = self.dropped_splines = 0
        self.grids = self.splines = self.unbound = 0

    def __iter__(self) -> Iterator[Grid | Binding]:
        self.__init__(self.path)
        with self.path.open("rb") as stream:
            magic = stream.read(len(MAGIC))
            if len(magic) < len(MAGIC) and MAGIC.startswith(magic):
                self.tail_error = "truncated file header"
                return
            _require(magic == MAGIC, "not OGW1")
            last = None
            while True:
                try:
                    packet = self._packet(stream)
                    if packet is None:
                        return
                    m, data = packet
                    session = m["session"]
                    _require(type(session) is str and str(uuid.UUID(session)) == session, "invalid session")
                    if self.session is None:
                        self.session = session
                    _require(self.session == session, "session changed mid-file")
                    self.dropped_grids = _integer(m["dropped_grids"], self.dropped_grids)
                    self.dropped_splines = _integer(m["dropped_splines"], self.dropped_splines)
                    _require(_integer(m["seq"]) == self.grids + self.splines + self.dropped_grids
                             + self.dropped_splines + 1, "unexplained sequence gap")
                    if m["kind"] == "end":
                        _require(not data and _integer(m["grids"]) == self.grids and not stream.read(1),
                                 "invalid footer")
                        self.complete = True
                        return
                    _require(type(m["fresh"]) is bool, "invalid freshness flag")
                    _integer(m["inflation_cells"], 0)
                    _number(m["inflation_m"], 0)
                    if m["kind"] == "grid":
                        last = _decode_grid(m, data, last)
                        self.grids += 1
                        yield last
                    elif m["kind"] == "spline":
                        record = _decode_binding(m, data, last)
                        self.splines += 1
                        self.unbound += int(record.grid is None)
                        yield record
                    else:
                        raise WitnessError("unsupported record type")
                except WitnessError:
                    raise
                except (KeyError, TypeError, ValueError, OverflowError, RecursionError, zlib.error) as exc:
                    raise WitnessError(f"invalid OGW1 record ending at byte {stream.tell()}") from exc

    def _packet(self, stream: BinaryIO):
        header = stream.read(FRAME.size)
        if len(header) < FRAME.size:
            self.tail_error = "truncated record header" if header else "missing clean footer"
            return None
        length, raw_size, checksum = FRAME.unpack(header)
        _require(0 < length <= MAX_BYTES and 0 < raw_size <= MAX_BYTES, "invalid record length")
        compressed = stream.read(length)
        if len(compressed) != length:
            self.tail_error = "truncated compressed record"
            return None
        decoder = zlib.decompressobj()
        packet = decoder.decompress(compressed, raw_size + 1)
        _require(decoder.eof and not decoder.unused_data and len(packet) == raw_size
                 and zlib.crc32(packet) == checksum, "corrupt record")
        header, sep, data = packet.partition(b"\n")
        _require(sep and len(header) <= 8192, "missing metadata")
        metadata = json.loads(header)
        _require(type(metadata) is dict, "invalid metadata")
        return metadata, data


def summarize(path):
    log = Witness(path)
    previous = None
    transitions = gaps = 0
    first = last = None
    frames_with_cloud = 0
    for record in log:
        if isinstance(record, Grid):
            last = record.metadata["fusion_wall_ns"]
            if first is None:
                first = last
            frames_with_cloud += int(record.cloud_xyz is not None)
            if previous is not None:
                if record.metadata["dropped_grids"] != previous.metadata["dropped_grids"]:
                    gaps += 1
                else:
                    transitions += unknown_to_observed(previous, record)
            previous = record
    size = log.path.stat().st_size
    rate = size * 60_000 / (last - first) if first and last > first else None
    return dict(path=str(path), session=log.session, complete=log.complete, tail_error=log.tail_error,
                grids=log.grids, splines=log.splines, unbound=log.unbound,
                dropped_grids=log.dropped_grids, dropped_splines=log.dropped_splines,
                embedded_clouds=frames_with_cloud, unknown_to_observed=transitions,
                skipped_pairs=gaps, bytes=size, MB_per_wall_minute=rate)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("paths", type=Path, nargs="+", help="OGW1 files or directories")
    args = parser.parse_args(argv)
    sessions = set()
    ok = True
    for path in args.paths:
        for file in sorted(path.glob("*.ogw")) if path.is_dir() else (path,):
            try:
                report = summarize(file)
                _require(report["session"] not in sessions, "duplicate session")
                sessions.add(report["session"])
                ok &= bool(report["complete"] and report["grids"] and not any(
                    report[k] for k in ("unbound", "dropped_grids", "dropped_splines")))
                print(json.dumps(report, ensure_ascii=False))
            except (OSError, WitnessError) as exc:
                ok = False
                print(json.dumps(dict(path=str(file), error=str(exc)), ensure_ascii=False))
    return 0 if ok and sessions else 1


if __name__ == "__main__":
    raise SystemExit(main())
