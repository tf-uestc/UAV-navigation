"""Offline, transaction-sized mapping of registered ENU returns. No ROS or planner imports."""
from dataclasses import dataclass
from hashlib import sha256
from math import ceil, floor, isfinite, prod
from threading import Lock
from typing import Tuple

import numpy as np

from .contracts import Cloud

ADMIT_NS = 350_000_000
FRESH_NS = 600_000_000
MAX_POINTS = 65536
MAX_CELLS = 4_194_304


def _require(ok, why):
    if not ok:
        raise ValueError(why)


def _integer(value, lo=1):
    return type(value) is int and lo <= value < 2**63


def _number(value):
    return (type(value) in (int, float) or isinstance(value, (np.floating, np.integer))) and isfinite(value)


@dataclass(frozen=True)
class Geometry:
    """Absolute grid indices start at origin_enu. The local window moves per scan."""
    origin_enu: Tuple[float, float, float]
    shape: Tuple[int, int, int]
    resolution_m: float
    half_extent_m: Tuple[float, float, float]
    inflation_m: float
    ceiling_z_m: float
    max_ray_m: float

    def __post_init__(self):
        for name in ("origin_enu", "shape", "half_extent_m"):
            vector = tuple(getattr(self, name))
            _require(len(vector) == 3 and all(map(_number, vector)), "invalid map vector")
            object.__setattr__(self, name, vector)
        _require(all(map(_integer, self.shape)) and prod(self.shape) < 2**31, "invalid map shape")
        _require(all(map(_number, (self.resolution_m, self.inflation_m, self.ceiling_z_m, self.max_ray_m)))
                 and 0 < self.resolution_m <= self.max_ray_m <= 7.5
                 and min(self.half_extent_m) > 0 and 0 <= self.inflation_m <= min(self.half_extent_m),
                 "invalid map dimensions")
        inv = 1./self.resolution_m
        _require((max(self.half_extent_m)+self.max_ray_m)*inv + max(self.shape) < 2**31
                 and prod(min(n, ceil(2*r*inv)+1) for n, r in zip(self.shape, self.half_extent_m)) <= MAX_CELLS,
                 "unsafe local volume")


@dataclass(frozen=True)
class Session:
    clock_id: str
    calibration_id: str
    min_interval_ns: int  # measured lower bound on successive physical packet starts
    max_scan_ns: int      # exclusive upper bound from packet start to last firing
    min_range_m: float
    max_range_m: float

    def __post_init__(self):
        _require(all(isinstance(s, str) and s.strip() for s in (self.clock_id, self.calibration_id))
                 and _integer(self.min_interval_ns) and _integer(self.max_scan_ns)
                 and _number(self.min_range_m) and _number(self.max_range_m)
                 and 0 < self.min_range_m < self.max_range_m, "invalid measured source")


@dataclass(frozen=True)
class Packet:
    """Independent acquisition and monotonic samples from one recorded transaction."""
    sequence: int
    start_ns: int
    count: int
    arrival_ns: int
    arrival_mono_ns: int
    finish_ns: int
    finish_mono_ns: int

    def __post_init__(self):
        _require(_integer(self.sequence, 0) and _integer(self.count) and self.count <= MAX_POINTS
                 and all(map(_integer, (self.start_ns, self.arrival_ns, self.arrival_mono_ns,
                                        self.finish_ns, self.finish_mono_ns))), "invalid packet metadata")
        # Charge processing time even if the acquisition clock pauses.
        _require(self.start_ns <= self.arrival_ns <= self.finish_ns and
                 self.arrival_mono_ns <= self.finish_mono_ns and
                 max(self.finish_ns-self.start_ns, self.arrival_ns-self.start_ns +
                     self.finish_mono_ns-self.arrival_mono_ns) <= ADMIT_NS,
                 "expired or reversed processing interval")


@dataclass(frozen=True)
class Snapshot:
    """Historical x/y/z cells. Bits 0..2 are evidence, bit 3 is inflation or ceiling."""
    geometry: Geometry
    session: Session
    packet: Packet
    lo: tuple
    shape: tuple
    data: bytes
    previous_fresh: bool
    groups: int
    first_ns: int
    last_ns: int
    rays_sha: str

    @property
    def cells(self):
        return np.frombuffer(self.data, np.uint8).reshape(self.shape)

    def code(self, enu):
        """Outside the local window is unknown. Only code 1 is observed and clear."""
        _require(len(enu) == 3 and all(map(_number, enu)), "invalid lookup position")
        inv = 1./self.geometry.resolution_m
        index = tuple(floor((v-o)*inv)-lo for v, o, lo in zip(enu, self.geometry.origin_enu, self.lo))
        if any(i < 0 or i >= n for i, n in zip(index, self.shape)):
            return 0
        return int(self.cells[index])

    def fresh_at(self, now_ns, mono_ns):
        p = self.packet
        return (_integer(now_ns) and _integer(mono_ns) and p.finish_ns <= now_ns < p.start_ns+FRESH_NS
                and p.finish_mono_ns <= mono_ns < p.finish_mono_ns+FRESH_NS)


class _Receiver:
    """Single-use GroupedMapSink. A caller must offer one complete physical packet."""
    def __init__(self, grid, session, packet, measured_rays, measured_ranges):
        self._grid, self._session, self._packet = grid, session, packet
        _require((measured_rays is None) == (measured_ranges is None), "unpaired raw ranges")
        self._rays = None if measured_rays is None else np.array(measured_rays, float, copy=True)
        self._ranges = None if measured_ranges is None else np.array(measured_ranges, float, copy=True)

    def _submit(self, stamps, origins, ends):
        grid, self._grid = self._grid, None
        _require(grid is not None, "packet receiver already consumed")
        with grid._lock:
            grid._integrate(self._session, self._packet, stamps, origins, ends, self._rays, self._ranges)

    def integrate_scan(self, groups: Tuple[Cloud, ...]) -> None:
        _require(isinstance(groups, tuple) and 0 < len(groups) <= self._packet.count
                 and all(isinstance(c, Cloud) and 0 < c.stamp_ns < 2**63 and len(c.points_enu)
                         for c in groups)
                 and sum(len(c.points_enu) for c in groups) == self._packet.count
                 and all(a.stamp_ns < b.stamp_ns for a, b in zip(groups, groups[1:])),
                 "invalid firing groups")
        counts = [len(c.points_enu) for c in groups]
        self._submit(np.repeat(np.asarray([c.stamp_ns for c in groups], np.int64), counts),
                     np.repeat(np.stack([c.origin for c in groups]), counts, axis=0),
                     np.concatenate([c.points_enu for c in groups]).astype(float))

    def integrate_registered(self, cloud: Cloud, stamps_ns, origins_enu) -> None:
        """Bulk equivalent of grouped handoff for scans with many distinct firing times."""
        stamps = np.array(stamps_ns, copy=True)
        origins = np.array(origins_enu, float, copy=True)
        _require(isinstance(cloud, Cloud) and stamps.shape == (self._packet.count,)
                 and stamps.dtype == np.int64 and origins.shape == (self._packet.count, 3)
                 and int(stamps[-1]) == cloud.stamp_ns and np.array_equal(origins[-1], cloud.origin),
                 "inconsistent registered scan")
        self._submit(stamps, origins, np.array(cloud.points_enu, float, copy=True))


class LocalGrid:
    """One offline stream per kernel. The only externally visible result is a snapshot."""
    def __init__(self, geometry: Geometry, session: Session, kernel):
        _require(isinstance(geometry, Geometry) and isinstance(session, Session), "map source missing")
        self._geometry, self._session, self._kernel = geometry, session, kernel
        self._latest = None
        self._sealed = False
        self._lock = Lock()

    @property
    def latest(self):
        """An immutable historical result, including after a rejected packet."""
        return self._latest

    def receiver(self, session: Session, packet: Packet, *, measured_rays=None, measured_ranges=None):
        _require(self._session == session and isinstance(packet, Packet), "foreign packet")
        return _Receiver(self, session, packet, measured_rays, measured_ranges)

    def _integrate(self, session, packet, stamps, origins, ends, measured_rays, measured_ranges):
        _require(not self._sealed and self._session == session, "unavailable map stream")
        prior = self._latest
        if prior is not None:
            old = prior.packet
            _require(packet.sequence > old.sequence and packet.start_ns-old.start_ns >= session.min_interval_ns
                     and packet.start_ns > prior.last_ns
                     and packet.arrival_ns > old.arrival_ns
                     and packet.arrival_mono_ns > old.arrival_mono_ns
                     and packet.finish_ns > old.finish_ns and packet.finish_mono_ns > old.finish_mono_ns,
                     "repeated, overlapping or reversed physical packet")
        same = stamps[1:] == stamps[:-1]
        _require(ends.shape == origins.shape == (packet.count, 3)
                 and np.all(stamps[1:] >= stamps[:-1])
                 and not np.any(same & np.any(origins[1:] != origins[:-1], axis=1))
                 and packet.start_ns <= stamps[0] <= stamps[-1] <= packet.arrival_ns
                 and int(stamps[-1])-packet.start_ns < session.max_scan_ns,
                 "invalid firing groups or timebase")
        config = self._geometry
        # The ranging Cloud stores ENU in float32. Raw adapters also retain
        # the double precision displacement to avoid rounding a clipped return
        # into a hit. It must reproduce every registered endpoint in order.
        rays = ends-origins if measured_rays is None else measured_rays
        _require(rays.shape == origins.shape and np.isfinite(rays).all()
                 and np.array_equal((origins+rays).astype(np.float32), ends), "unpaired beam vectors")
        lengths = np.linalg.norm(rays, axis=1)
        # A rotation alone can move a length by one ULP across the ray limit.
        # Use the measured sensor-local range for both clipping and hit decisions.
        ranges = lengths if measured_ranges is None else measured_ranges
        _require(ranges.shape == (packet.count,) and np.isfinite(ranges).all()
                 and np.isfinite(origins).all() and np.allclose(ranges, lengths, rtol=5e-6, atol=0.)
                 and np.all((ranges >= session.min_range_m) & (ranges <= session.max_range_m)),
                 "invalid registered return")
        # A moving sensor has many ray origins. Only the window uses the last one.
        inv = 1./config.resolution_m
        # Match GridMap::isInMap's physical boundary margin and posToIndex
        # arithmetic before clipping the moving index window to the full map.
        map_min = np.asarray(config.origin_enu, float)
        map_max = map_min+np.asarray(config.shape)*config.resolution_m
        def inside(points):
            return np.all((points >= map_min+1.e-4) & (points <= map_max-1.e-4), axis=1)
        _require(inside(origins).all(), "laser origin outside map boundary")
        anchor = origins[-1]
        lo = np.maximum(0, np.floor((anchor-config.half_extent_m-map_min)*inv))
        hi = np.minimum(np.subtract(config.shape, 1), np.floor((anchor+config.half_extent_m-map_min)*inv))
        starts = (origins-config.origin_enu)*inv
        _require(np.all((starts >= lo) & (starts < hi+1)), "laser origin outside local window")
        lo, hi = tuple(map(int, lo)), tuple(map(int, hi))
        shape = tuple(b-a+1 for a, b in zip(lo, hi))
        _require(0 < prod(shape) <= MAX_CELLS, "unsafe window")
        hit = (ranges <= config.max_ray_m) & inside(origins+rays)
        packed = np.column_stack((starts, rays*inv, np.minimum(1., config.max_ray_m/ranges), hit))
        radius = ceil(config.inflation_m*inv)
        ceiling = floor((config.ceiling_z_m-config.origin_enu[2])*inv)
        if config.ceiling_z_m <= -.5 or not 0 <= ceiling < config.shape[2]:
            ceiling = -1
        fresh = prior is not None and prior.fresh_at(packet.finish_ns, packet.finish_mono_ns)
        beams = sha256()
        for array in (stamps, origins, rays, ranges):
            beams.update(np.ascontiguousarray(array))
        # Validation above is atomic. A broken native process must never be reused.
        self._sealed = True
        data = self._kernel(lo, hi, radius, ceiling, fresh, packed)
        if data is None:
            self._sealed = False
            raise ValueError("no in-window observation")
        _require(type(data) is bytes and len(data) == prod(shape), "missing complete native snapshot")
        groups = packet.count-int(np.count_nonzero(same))
        self._latest = Snapshot(config, session, packet, lo, shape, data, fresh, groups,
                                int(stamps[0]), int(stamps[-1]), beams.hexdigest())
        self._sealed = False
