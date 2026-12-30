"""Read-only ROS message conversion. No drivers, transport, commands or truth input."""
from dataclasses import dataclass
from functools import wraps
from typing import Iterator, Optional

import numpy as np

from navigation_core.localization.transforms import inverse, quat_matrix, transform
from navigation_core.outdoor import approach, mapping
from navigation_core.outdoor.contracts import CameraModel, Cloud, ScanDestination, TargetView
from . import _messages as msg


def _readonly(values, dtype):
    array = np.array(values, dtype=dtype, copy=True, order="C")
    array.setflags(write=False)
    return array


def _rigid(values):
    matrix = _readonly(values, float)
    if matrix.shape != (4, 4) or not np.isfinite(matrix).all():
        raise ValueError("missing or malformed 4x4 extrinsic calibration")
    rot = matrix[:3, :3]
    if (not np.allclose(matrix[3], [0., 0., 0., 1.], atol=1e-8, rtol=0.) or
            not np.allclose(rot.T @ rot, np.eye(3), atol=1e-6, rtol=0.) or
            np.linalg.det(rot) < .999999):
        raise ValueError("expected a rigid, right-handed calibration")
    return matrix


@dataclass(frozen=True, eq=False)
class SensorRig:
    """Explicit calibration for one source. Matrices use parent_from_child in metres."""
    odom_parent: str
    odom_child: str
    lidar_frame: str
    optical_frame: str
    enu_from_parent: np.ndarray
    body_from_child: np.ndarray
    body_from_lidar: np.ndarray
    body_from_optical: np.ndarray
    min_range_m: float
    max_range_m: float
    max_age_ns: int
    max_pose_gap_ns: int
    max_scan_ns: int
    uint16_unit_m: Optional[float]

    def __post_init__(self):
        frames = (self.odom_parent, self.odom_child, self.lidar_frame, self.optical_frame)
        if (any(not isinstance(f, str) or not f.strip() or f != f.strip() for f in frames)
                or self.odom_parent in frames[1:] or self.lidar_frame == self.optical_frame):
            raise ValueError("ambiguous or missing calibration frames")
        for name in ("enu_from_parent", "body_from_child", "body_from_lidar", "body_from_optical"):
            object.__setattr__(self, name, _rigid(getattr(self, name)))
        for frame, mount in ((self.lidar_frame, self.body_from_lidar),
                             (self.optical_frame, self.body_from_optical)):
            if self.odom_child == frame and not np.allclose(self.body_from_child, mount):
                raise ValueError("contradictory calibration for the same child frame")
        if not 0. < self.min_range_m < self.max_range_m < np.inf:
            raise ValueError("invalid calibrated LiDAR range")
        if self.uint16_unit_m is not None and not 0. < self.uint16_unit_m < np.inf:
            raise ValueError("invalid depth unit")
        for name in ("max_age_ns", "max_pose_gap_ns", "max_scan_ns"):
            object.__setattr__(self, name, msg.integer(getattr(self, name), lower=1))


@dataclass(frozen=True, eq=False)
class RayBatch:
    """One deskewed scan for ranging. Map rays use the per-point origins below."""
    cloud: Cloud
    stamps_ns: np.ndarray
    origins_enu: np.ndarray
    rig: SensorRig
    clock_id: str

    def __post_init__(self):
        n = len(self.cloud.points_enu)
        stamps = _readonly(self.stamps_ns, np.int64)
        origins = _readonly(self.origins_enu, float)
        if (not n or stamps.shape != (n,) or origins.shape != (n, 3) or
                not np.isfinite(origins).all() or stamps[0] <= 0 or
                np.any(np.diff(stamps) < 0) or int(stamps[-1]) != self.cloud.stamp_ns or
                not np.array_equal(origins[-1], self.cloud.origin)):
            raise ValueError("inconsistent measured rays")
        object.__setattr__(self, "stamps_ns", stamps)
        object.__setattr__(self, "origins_enu", origins)

    def map_groups(self) -> Iterator[Cloud]:
        """Only group firings with the exact same timestamp and sensor origin."""
        edges = np.r_[0, np.flatnonzero(np.diff(self.stamps_ns)) + 1, len(self.stamps_ns)]
        for left, right in zip(edges, edges[1:]):
            if not np.all(self.origins_enu[left:right] == self.origins_enu[left]):
                raise ValueError("multiple origins for the same firing time")
            yield Cloud(int(self.stamps_ns[left]), self.cloud.points_enu[left:right],
                        self.origins_enu[left])


def _checked(function):
    @wraps(function)
    def read(*args, **kwargs):
        try:
            return function(*args, **kwargs)
        except (AttributeError, TypeError, OverflowError, BufferError) as error:
            raise ValueError("malformed ROS input for " + function.__name__) from error
    return read


def _slerp(a, b, fraction):
    dot = np.sum(a * b, axis=1)
    b = np.where((dot < 0.)[:, None], -b, b)
    angle = np.arccos(np.clip(abs(dot), 0., 1.))[:, None]
    # sinc avoids division by zero for equal or sign-flipped quaternions.
    left = (1. - fraction) * np.sinc((1. - fraction) * angle / np.pi)
    right = fraction * np.sinc(fraction * angle / np.pi)
    rotated = left * a + right * b
    return rotated / np.linalg.norm(rotated, axis=1, keepdims=True)


def _rotate(xyzw, values):
    twice = 2. * np.cross(xyzw[:, :3], values)
    return values + xyzw[:, 3:] * twice + np.cross(xyzw[:, :3], twice)


class SensorReader:
    """A single read-only snapshot of bracketing Odometry messages and sensor time."""

    @_checked
    def __init__(self, rig: SensorRig, odometry, *, clock_id: str, now_ns: int):
        if not isinstance(rig, SensorRig) or not isinstance(clock_id, str) or not clock_id.strip():
            raise ValueError("explicit calibration and clock session required")
        self.rig, self.clock_id = rig, clock_id
        self.now_ns = msg.integer(now_ns, lower=1)
        stamps, poses = [], []
        for sample in odometry:
            if sample.child_frame_id != rig.odom_child:
                raise ValueError("unexpected odometry child")
            stamps.append(msg.stamp(sample, rig.odom_parent))
            p = sample.pose.pose.position
            q = sample.pose.pose.orientation
            poses.append((p.x, p.y, p.z, q.x, q.y, q.z, q.w))
        self._times = np.asarray(stamps, dtype=np.int64)
        gaps = np.diff(self._times)
        if not stamps or np.any(gaps <= 0) or np.any(gaps > rig.max_pose_gap_ns):
            raise ValueError("missing, nonmonotonic or interrupted odometry")
        self._recent(stamps[-1])
        values = np.asarray(poses, dtype=float)
        norms = np.linalg.norm(values[:, 3:], axis=1)
        if not np.isfinite(values).all() or np.any(abs(norms - 1.) > .01):
            raise ValueError("invalid odometry pose")
        self._positions = values[:, :3]
        self._quaternions = values[:, 3:] / norms[:, None]
        self._child_from_body = inverse(rig.body_from_child)

    def _recent(self, stamp_ns):
        if not 0 <= self.now_ns - stamp_ns <= self.rig.max_age_ns:
            raise ValueError("future or stale measurement")

    def _at(self, times):
        if times.min() < self._times[0] or times.max() > self._times[-1]:
            raise ValueError("unbracketed pose, no extrapolation")
        right = np.searchsorted(self._times, times)
        left = np.where(times == self._times[right], right, right - 1)
        span = self._times[right] - self._times[left]
        fraction = ((times - self._times[left]) / np.maximum(1, span))[:, None]
        p = self._positions
        q = self._quaternions
        return (p[left] + fraction * (p[right] - p[left]),
                _slerp(q[left], q[right], fraction))

    def _register(self, start, xyz, offsets):
        if np.any(np.diff(offsets) < 0) or offsets[-1] >= self.rig.max_scan_ns:
            raise ValueError("out-of-order or excessive firing offsets")
        end = msg.integer(start + int(offsets[-1]))
        self._recent(end)
        ranges = np.linalg.norm(xyz, axis=1)
        if (not np.isfinite(ranges).all() or np.any(ranges < self.rig.min_range_m) or
                np.any(ranges > self.rig.max_range_m)):
            raise ValueError("invalid measured return")
        stamps = start + offsets
        positions, rotations = self._at(stamps)
        # Interpolate the actual odometry child before applying the lever arm.
        mount = self._child_from_body @ self.rig.body_from_lidar
        world = self.rig.enu_from_parent
        origins = positions + _rotate(rotations, mount[:3, 3])
        origins = origins @ world[:3, :3].T + world[:3, 3]
        rays = _rotate(rotations, xyz @ mount[:3, :3].T) @ world[:3, :3].T
        cloud = Cloud(end, origins + rays, origins[-1])
        return RayBatch(cloud, stamps, origins, self.rig, self.clock_id)

    @_checked
    def livox(self, message, *, lidar_id: int, accepted_tags) -> RayBatch:
        """Read livox_ros_driver2/CustomMsg with integer nanosecond firing offsets."""
        start = msg.stamp(message, self.rig.lidar_frame)
        return self._register(start, *msg.livox(message, start, lidar_id, accepted_tags))

    @_checked
    def point_cloud2(self, message, *, offset_field_ns: Optional[str]) -> RayBatch:
        """Pass None explicitly only for a sensor-local, single-time XYZ cloud."""
        start = msg.stamp(message, self.rig.lidar_frame)
        return self._register(start, *msg.point_cloud2(message, offset_field_ns))

    def _body_at(self, exposure):
        position, rotation = self._at(np.array([exposure], dtype=np.int64))
        return (self.rig.enu_from_parent @ transform(position[0], quat_matrix(rotation[0])) @
                self._child_from_body)

    def _geometry(self, rgb, info, intrinsics, scans):
        frame = self.rig.optical_frame
        exposure = msg.stamp(rgb, frame)
        self._recent(exposure)
        if msg.stamp(info, frame) != exposure:
            raise ValueError("unsynchronized CameraInfo")
        (height, width), k = msg.camera_intrinsics(rgb, info, intrinsics)
        body = self._body_at(exposure)
        optical = body @ self.rig.body_from_optical
        camera = CameraModel(exposure, width, height, k, optical[:3, 3], optical[:3, :3], frame)
        clouds = []
        for batch in scans:
            if batch.rig is not self.rig or batch.clock_id != self.clock_id:
                raise ValueError("mixed calibration or clock session")
            if not 0 <= exposure - batch.cloud.stamp_ns <= 1_000_000_000:
                raise ValueError("incomplete or expired scan at exposure")
            if clouds and batch.stamps_ns[0] <= clouds[-1].stamp_ns:
                raise ValueError("overlapping or reordered scan packets")
            clouds.append(batch.cloud)
        return body, camera, tuple(clouds)

    @_checked
    def target_view(self, rgb, info, box, *, intrinsics: str, scans=(), depth=None) -> TargetView:
        """Pair one detector box with its exposure, completed scans and optional depth."""
        _, camera, clouds = self._geometry(rgb, info, intrinsics, scans)
        slant = None
        if depth is not None:
            if msg.stamp(depth, camera.name) != camera.stamp_ns:
                raise ValueError("unsynchronized depth")
            slant = msg.slant_depth(depth, camera, self.rig.uint16_unit_m)
        return TargetView(camera, box, clouds, slant)

    @_checked
    def exposure(self, rgb, info, *, clock, intrinsics: str, scans=(),
                 depth=None, depth_registered=False, depth_info=None):
        """Freeze a color exposure before detection, without subscribing or publishing."""
        from navigation_core.outdoor.exposure import CaptureClock, Exposure, Sweep

        if (not isinstance(clock, CaptureClock) or clock.clock_id != self.clock_id
                or clock.now_ns != self.now_ns or clock.max_age_ns > self.rig.max_age_ns):
            raise ValueError("different clock session, snapshot or age limit")
        batches = tuple(scans)
        if any(not isinstance(batch, RayBatch) for batch in batches):
            raise ValueError("expected registered RayBatch")
        self._check_rectification(info, intrinsics)
        body, camera, clouds = self._geometry(rgb, info, intrinsics, batches)
        sweeps = tuple(Sweep(cloud, batch.stamps_ns, batch.origins_enu)
                       for cloud, batch in zip(clouds, batches))
        # Recheck the whole registered interval, including batches supplied by callers.
        if any(not len(s.stamps_ns) or s.cloud.stamp_ns - int(s.stamps_ns[0]) >= self.rig.max_scan_ns
               for s in sweeps):
            raise ValueError("registered firing span exceeds scan calibration")
        native, issue = None, None
        if depth is not None:
            try:
                native = self._aligned(depth, depth_info, depth_registered, rgb, camera, intrinsics)
            except (ValueError, BufferError, AttributeError, TypeError, OverflowError) as error:
                # A failed optional depth check must leave the original laser input intact.
                issue = str(error) if isinstance(error, ValueError) else "malformed depth packet"
        return Exposure(camera, body, clock, sweeps, rgb.encoding, msg.integer(rgb.step),
                        rgb.data, "ros", native, issue)

    @staticmethod
    def _check_rectification(info, intrinsics):
        # The fixed optical mount is calibrated for this axis. Never apply a hidden
        # second rotation from a stereo rectifier or accept an uninitialized matrix.
        if intrinsics == "P":
            rotation = info.R if hasattr(info, "R") else info.r
            if not np.allclose(np.asarray(rotation, float).reshape(3, 3), np.eye(3), rtol=0., atol=1e-7):
                raise ValueError("different rectified optical axes")

    def _aligned(self, depth, info, registered, rgb, camera, intrinsics):
        from navigation_core.outdoor.exposure import RangeImage

        if registered is not True:
            raise ValueError("unconfirmed depth registration")
        if msg.stamp(depth, camera.name) != camera.stamp_ns:
            raise ValueError("unsynchronized depth")
        if depth.encoding == "16UC1" and isinstance(self.rig.uint16_unit_m, (bool, np.bool_)):
            raise ValueError("invalid depth unit")
        if info is not None:
            self._check_rectification(info, intrinsics)
            if (msg.stamp(info, camera.name) != camera.stamp_ns or
                    not np.allclose(msg.camera_intrinsics(rgb, info, intrinsics)[1], camera.K,
                                    rtol=0., atol=1e-7)):
                raise ValueError("different aligned depth intrinsics")
        slant = msg.slant_depth(depth, camera, self.rig.uint16_unit_m, reject_constant=True)
        return RangeImage(camera, slant)

    def suggest(self, rgb, info, box, *, intrinsics: str, scans=()) -> approach.Advice:
        """Read-only F1 suggestion using the body and camera at the same exposure."""
        view = self.target_view(rgb, info, box, intrinsics=intrinsics, scans=scans)
        body = self._body_at(view.camera.stamp_ns)[:3, 3]
        return approach.suggest(view, body)

    def offer_scan(self, batch: RayBatch, *, sink: Optional[ScanDestination] = None,
                   confirmed: bool = False) -> int:
        """Deliver measured origins only on an explicit, separate request by the caller."""
        if confirmed is not True or sink is None:
            return 0
        if not isinstance(batch, RayBatch) or batch.rig is not self.rig or batch.clock_id != self.clock_id:
            raise ValueError("mixed calibration or clock session")
        self._recent(batch.cloud.stamp_ns)
        return mapping.offer_scan(batch.map_groups(), sink=sink, confirmed=confirmed)
