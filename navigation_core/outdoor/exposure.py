"""Read-only association of a delayed detection with its original sensor exposure."""
from dataclasses import InitVar, asdict, dataclass, field, replace
from hashlib import sha256
import json
import re
from typing import Optional, Tuple

import numpy as np

from . import approach, foreground, ranging
from .contracts import CameraModel, Cloud, Estimate, TargetView


def _array(values, dtype):
    # A bytes-backed snapshot also prevents accidentally re-enabling NumPy writes.
    a = np.asarray(values, dtype=dtype)
    return np.frombuffer(a.tobytes(order="C"), dtype=dtype).reshape(a.shape)


def _digest(value):
    return sha256(json.dumps(value, sort_keys=True, allow_nan=False, separators=(",", ":")).encode()).hexdigest()


def _ns(value, lower=1):
    if type(value) is not int or not lower <= value < 2**63:
        raise ValueError("expected integer nanoseconds")


@dataclass(frozen=True)
class CaptureClock:
    """Caller-supplied, independently calibrated hardware to acquisition clock link."""
    clock_id: str
    hardware_ns: int
    correction_ns: int
    error_bound_ns: int
    max_error_ns: int
    now_ns: int
    max_age_ns: int
    received_mono_ns: Optional[int]  # None permanently disables current-view suggestions.

    def validate(self, exposure_ns):
        _ns(exposure_ns)
        if not isinstance(self.clock_id, str) or not self.clock_id.strip():
            raise ValueError("missing clock session")
        for field_ns in (self.hardware_ns, self.now_ns, self.max_age_ns):
            _ns(field_ns)
        _ns(self.correction_ns, -(2**63))
        _ns(self.max_error_ns, 0)
        _ns(self.error_bound_ns, 0)
        if self.received_mono_ns is not None:
            _ns(self.received_mono_ns)
        if not abs(self.hardware_ns + self.correction_ns - exposure_ns) <= self.error_bound_ns <= self.max_error_ns:
            raise ValueError("unverified exposure clock offset")
        if not 0 <= self.now_ns - exposure_ns <= self.max_age_ns - self.error_bound_ns:
            raise ValueError("future or expired exposure")

    def current(self, exposure_ns, clock_id, now_ns, monotonic_ns):
        _ns(now_ns)
        _ns(monotonic_ns)
        if (not isinstance(clock_id, str) or clock_id != self.clock_id
                or now_ns < self.now_ns or self.received_mono_ns is None
                or monotonic_ns < self.received_mono_ns):
            return False
        elapsed = max(now_ns-self.now_ns, monotonic_ns-self.received_mono_ns)
        return self.now_ns-exposure_ns + elapsed + self.error_bound_ns <= self.max_age_ns


@dataclass(frozen=True, eq=False)
class Sweep:
    """Preserve each firing time and origin even for estimators consuming registered XYZ only."""
    cloud: Cloud
    stamps_ns: np.ndarray
    origins_enu: np.ndarray

    def __post_init__(self):
        if not isinstance(self.cloud, Cloud):
            raise ValueError("expected registered cloud")
        cloud = replace(self.cloud)
        n = len(cloud.points_enu)
        if np.asarray(self.stamps_ns).dtype.kind not in "iu":
            raise ValueError("invalid firing time")
        stamps = _array(self.stamps_ns, np.int64)
        origins = _array(self.origins_enu, np.float64)
        if (stamps.shape != (n,) or origins.shape != (n, 3) or not np.isfinite(origins).all()
                or np.any(stamps <= 0) or np.any(stamps[1:] < stamps[:-1])
                or np.any((stamps[1:] == stamps[:-1]) & np.any(origins[1:] != origins[:-1], axis=1))
                or n and (stamps[-1] != cloud.stamp_ns or not np.array_equal(origins[-1], cloud.origin))):
            raise ValueError("invalid per-return geometry")
        object.__setattr__(self, "cloud", cloud)
        object.__setattr__(self, "stamps_ns", stamps)
        object.__setattr__(self, "origins_enu", origins)

    @classmethod
    def simultaneous(cls, cloud):
        """Only for a source that actually acquires a whole scan at one pose."""
        n = len(cloud.points_enu)
        return cls(cloud, np.full(n, cloud.stamp_ns, dtype=np.int64),
                   np.broadcast_to(cloud.origin, (n, 3)))


@dataclass(frozen=True, eq=False)
class RangeImage:
    """Measured slant ranges in metres at the camera's original sampling resolution."""
    camera: CameraModel
    slant_m: np.ndarray

    def __post_init__(self):
        if not isinstance(self.camera, CameraModel) or np.asarray(self.slant_m).dtype.kind != "f":
            raise ValueError("expected a calibrated camera and slant metres")
        camera = replace(self.camera)
        data = _array(self.slant_m, np.float32)
        if data.shape != (camera.height, camera.width):
            raise ValueError("unregistered range image")
        object.__setattr__(self, "camera", camera)
        object.__setattr__(self, "slant_m", data)


@dataclass(frozen=True)
class Detection:
    """Return the two original identifiers captured before invoking the detector."""
    exposure_sha: str
    request_sha: str
    box: Optional[Tuple[float, float, float, float]]
    status: str

    def __post_init__(self):
        for value in (self.exposure_sha, self.request_sha):
            if not isinstance(value, str) or re.fullmatch("[0-9a-f]{64}", value) is None:
                raise ValueError("missing exposure or request identity")
        if (not isinstance(self.status, str) or not self.status.strip()
                or (self.status == "ok") != (self.box is not None)):
            raise ValueError("unpaired detector status")
        if self.box is not None:
            box = np.asarray(self.box)
            if (box.shape != (4,) or box.dtype.kind not in "fiu"
                    or any(isinstance(v, (bool, np.bool_)) for v in self.box)):
                raise ValueError("invalid detection coordinates")
            a, b, c, d = map(float, box)
            if not (0 <= a < c <= 1000 and 0 <= b < d <= 1000):
                raise ValueError("detection outside image")
            object.__setattr__(self, "box", (a, b, c, d))


def _camera(cam):
    return [cam.name, cam.stamp_ns, cam.width, cam.height, cam.K.tolist(),
            cam.origin.tolist(), cam.optical_to_enu.tolist()]


def _buffer(array):
    # A read-only NumPy buffer still permits some changes to shape and dtype.
    return [array.shape, array.dtype.str, sha256(array).hexdigest()]


@dataclass(frozen=True, eq=False)
class Exposure:
    """Frozen source for historical measurement. Holds no detector, map sink or executor."""
    camera: CameraModel
    enu_from_body: np.ndarray
    clock: CaptureClock
    sweeps: Tuple[Sweep, ...]
    encoding: str
    step: int
    data: InitVar[object]
    source: str
    depth: Optional[RangeImage] = None
    depth_error: Optional[str] = None
    raw_sha: str = field(init=False)
    bgr: np.ndarray = field(init=False, repr=False)
    exposure_sha: str = field(init=False)

    def __post_init__(self, data):
        if not isinstance(self.camera, CameraModel) or not isinstance(self.clock, CaptureClock):
            raise ValueError("missing exposure geometry or clock")
        if not isinstance(self.source, str) or not self.source.strip():
            raise ValueError("missing sensor source")
        cam = replace(self.camera)
        self.clock.validate(cam.stamp_ns)
        pose = _array(self.enu_from_body, np.float64)
        r = pose[:3, :3] if pose.shape == (4, 4) else None
        if (r is None or not np.isfinite(pose).all() or not np.array_equal(pose[3], [0, 0, 0, 1])
                or not np.allclose(r.T @ r, np.eye(3), rtol=0., atol=1e-6)
                or np.linalg.det(r) < .999999):
            raise ValueError("invalid body pose at exposure")
        sweeps = tuple(self.sweeps)
        last = 0
        for scan in sweeps:
            if not isinstance(scan, Sweep):
                raise ValueError("expected measured sweep")
            end = scan.cloud.stamp_ns
            start = int(scan.stamps_ns[0]) if len(scan.stamps_ns) else end
            if start <= last or not cam.stamp_ns - 10**9 <= start <= end <= cam.stamp_ns:
                raise ValueError("incomplete, overlapping or expired sweep")
            last = end
        raw = memoryview(data)
        if (self.encoding not in ("rgb8", "bgr8") or type(self.step) is not int
                or self.step < 3*cam.width or raw.itemsize != 1 or raw.nbytes != cam.height*self.step):
            raise ValueError("invalid color encoding or padded row layout")
        buf = raw.tobytes()
        pixels = np.ndarray((cam.height, cam.width, 3), np.uint8, buffer=buf, strides=(self.step, 3, 1))
        bgr = _array(pixels[:, :, ::-1] if self.encoding == "rgb8" else pixels, np.uint8)
        if self.depth is not None and (not isinstance(self.depth, RangeImage)
                                       or self.depth_error or self.depth.camera.stamp_ns > self.clock.now_ns):
            raise ValueError("unverified range image")
        for key, value in (("camera", cam), ("enu_from_body", pose), ("sweeps", sweeps),
                           ("raw_sha", sha256(buf).hexdigest()), ("bgr", bgr)):
            object.__setattr__(self, key, value)
        object.__setattr__(self, "exposure_sha", self._binding())

    def _binding(self):
        scans = [[s.cloud.stamp_ns, s.cloud.origin.tolist(), _buffer(s.cloud.points_enu),
                  _buffer(s.stamps_ns), _buffer(s.origins_enu)] for s in self.sweeps]
        depth = None if self.depth is None else [_camera(self.depth.camera), _buffer(self.depth.slant_m)]
        return _digest([self.source, _camera(self.camera), self.enu_from_body.tolist(), asdict(self.clock),
                        self.raw_sha, self.encoding, self.step, _buffer(self.bgr), scans, depth, self.depth_error])

    def _view(self, reply, request_sha):
        if (not isinstance(reply, Detection) or reply.request_sha != request_sha
                or reply.exposure_sha != self.exposure_sha or self._binding() != self.exposure_sha):
            raise ValueError("detection is not bound to the original exposure and request")
        if reply.box is None:
            return None
        return TargetView(self.camera, reply.box, tuple(s.cloud for s in self.sweeps))

    def measure(self, reply: Detection, *, request_sha: str, mode: str, base="R3") -> Estimate:
        """Measurement at the *original* exposure only. No present-time validity implied."""
        if mode not in ("R1", "R2", "R3", "R4", "R5", "R7", "F1", "F1C"):
            raise ValueError("unsupported readonly mode")
        view = self._view(reply, request_sha)
        if view is None:
            return Estimate(None, None, "detector", 0., 0, reply.status)
        if mode in ("F1", "F1C"):
            return foreground.estimate(view, self.bgr if mode == "F1C" else None)
        native = None
        if mode == "R7" and self.depth is not None:
            native = TargetView(self.depth.camera, reply.box, (), self.depth.slant_m)
        return ranging.estimate(view, mode, base=base, depth_view=native)

    def suggest(self, reply: Detection, *, request_sha: str, clock_id: str,
                now_ns: int, monotonic_ns: int) -> approach.Advice:
        """Only the original F1 suggestion, additionally gated on both caller clocks."""
        view = self._view(reply, request_sha)
        if view is None:
            missing = Estimate(None, None, "detector", 0., 0, reply.status)
            return approach.Advice(missing, None, None, reply.status)
        if not self.clock.current(self.camera.stamp_ns, clock_id, now_ns, monotonic_ns):
            old = foreground.estimate(view)
            return approach.Advice(old, old.range_m(self.camera), None, "expired_or_different_session")
        return approach.suggest(view, self.enu_from_body[:3, 3])
