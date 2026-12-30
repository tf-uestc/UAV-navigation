"""Frozen outdoor sensor boundary. World is metric ENU; optical is right/down/forward.

The source provides an estimated time-specific transform, never an annotated object
pose. A point cloud already carries its own scan-time transform. The camera and
LiDAR origin are not interchangeable. Arrays are immutable snapshots, not views.
"""
from dataclasses import dataclass
import math
from typing import Callable, Optional, Protocol, Sequence, Tuple, Union, runtime_checkable

import numpy as np


def _array(value, shape, dtype=np.float64, finite=True):
    a = np.array(value, dtype=dtype, copy=True, order="C")
    if a.shape != shape or (finite and not np.isfinite(a).all()):
        raise ValueError("invalid sensor data")
    a.setflags(write=False)
    return a


def _stamp(ns):
    if type(ns) is not int or ns <= 0:
        raise ValueError("need integer nanoseconds in one clock domain")


@dataclass(frozen=True)
class CameraModel:
    stamp_ns: int
    width: int
    height: int
    K: np.ndarray
    origin: np.ndarray
    optical_to_enu: np.ndarray
    name: str

    def __post_init__(self):
        _stamp(self.stamp_ns)
        if not self.name or any(type(i) is not int or i <= 0 for i in (self.width, self.height)):
            raise ValueError("invalid camera")
        k = _array(self.K, (3, 3))
        r = _array(self.optical_to_enu, (3, 3))
        if (min(k[0, 0], k[1, 1]) <= 0 or not np.allclose(k[2], [0, 0, 1])
                or not np.allclose([k[0, 1], k[1, 0]], 0)):
            raise ValueError("expected rectified pinhole image")
        if not np.allclose(r.T @ r, np.eye(3), atol=1e-5) or np.linalg.det(r) < .99999:
            raise ValueError("not a proper optical rotation")
        object.__setattr__(self, "K", k)
        object.__setattr__(self, "origin", _array(self.origin, (3,)))
        object.__setattr__(self, "optical_to_enu", r)

    def project(self, points_enu):
        """Return image pixels (u,v) and signed forward depth Z, preserving row order."""
        cam = (np.asarray(points_enu) - self.origin) @ self.optical_to_enu
        pix = cam @ self.K.T
        with np.errstate(invalid="ignore", divide="ignore"):
            return pix[..., :2] / pix[..., 2:3], cam[..., 2]

    def rays(self, uv):
        """Unit camera-to-scene vectors in ENU, no range implied."""
        q = (np.asarray(uv, dtype=float) - self.K[:2, 2]) / self.K.diagonal()[:2]
        ray = np.concatenate((q, np.ones_like(q[..., :1])), axis=-1)
        return (ray @ self.optical_to_enu.T) / np.linalg.norm(ray, axis=-1, keepdims=True)


@dataclass(frozen=True)
class Cloud:
    stamp_ns: int
    points_enu: np.ndarray
    origin: np.ndarray

    def __post_init__(self):
        _stamp(self.stamp_ns)
        pts = _array(self.points_enu, (len(self.points_enu), 3), np.float32)
        object.__setattr__(self, "points_enu", pts)
        object.__setattr__(self, "origin", _array(self.origin, (3,)))


@dataclass(frozen=True)
class TargetView:
    """One detector box in 0..1000 xyxy, with optional *sensor* slant range in metres.

    Scans in increasing time order; no future scan. Capture synchronization
    and allowable ages for multi-frame fusion are checked again by estimators.
    """
    camera: CameraModel
    box: Tuple[float, float, float, float]
    scans: Tuple[Cloud, ...]
    depth_m: Optional[np.ndarray] = None

    def __post_init__(self):
        box = tuple(map(float, self.box))
        a, b, c, d = box
        if not (0 <= a < c <= 1000 and 0 <= b < d <= 1000):
            raise ValueError("invalid detection")
        scans = tuple(self.scans)
        if (any(v.stamp_ns > self.camera.stamp_ns for v in scans)
                or any(a.stamp_ns >= b.stamp_ns for a, b in zip(scans, scans[1:]))):
            raise ValueError("future or unordered scans")
        object.__setattr__(self, "box", box)
        object.__setattr__(self, "scans", scans)
        if self.depth_m is not None:
            size = (self.camera.height, self.camera.width)
            object.__setattr__(self, "depth_m", _array(self.depth_m, size, np.float32, False))


@dataclass(frozen=True)
class Estimate:
    """A surface hit and an optional object reference are different quantities."""
    surface_enu: Optional[Tuple[float, float, float]]
    center_enu: Optional[Tuple[float, float, float]]
    source: str
    confidence: float
    support: int
    reason: str = ""

    def __post_init__(self):
        if not self.source or not 0. <= self.confidence <= 1. or self.support < 0:
            raise ValueError("invalid measurement metadata")
        if self.surface_enu is None and (self.center_enu is not None or not self.reason):
            raise ValueError("abstention requires reason, no coordinate")
        for name in ("surface_enu", "center_enu"):
            vec = getattr(self, name)
            if vec is None:
                continue
            # frozen=True alone retains a mutable list, array, or scalar view.
            try:
                xyz = tuple(vec)
                if len(xyz) != 3 or not all(np.isscalar(v) and math.isfinite(v) for v in xyz):
                    raise ValueError("invalid ENU estimate")
                object.__setattr__(self, name, tuple(map(float, xyz)))
            except (TypeError, OverflowError):
                raise ValueError("invalid ENU estimate") from None

    def range_m(self, camera):
        return None if self.surface_enu is None else math.dist(camera.origin, self.surface_enu)


class RangeProvider(Protocol):
    def estimate(self, view: TargetView) -> Estimate: ...


@runtime_checkable
class MapSink(Protocol):
    """A physical scan with a single acquisition time and origin."""
    def integrate(self, scan: Cloud) -> None: ...


@runtime_checkable
class GroupedMapSink(Protocol):
    """One call per physical scan, preserving all firing-time origins together."""
    def integrate_scan(self, groups: Tuple[Cloud, ...]) -> None: ...


ScanDestination = Union[MapSink, GroupedMapSink]


class RouteExecutor(Protocol):
    def follow_route(self, route: Sequence[Sequence[float]], generation: int = 1, *,
                     inject: Optional[Callable[[dict], Optional[dict]]] = None) -> int:
        """SITL only. Return the positive final generation, incremented after a redirect.

        The ENU route may cross internal planning horizons without stopping.
        Execution errors propagate. A boolean is never a generation.
        """
        ...
