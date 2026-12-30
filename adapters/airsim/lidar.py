"""Opt-in AirSim LiDAR. Only local hit vectors and scan time enter the estimator frame."""
from collections import Counter, deque
from dataclasses import dataclass
import json
import threading
import time

import numpy as np

from .geometry import FRD_FLU, Reject
from .lidar_profile import MAX_POINTS, NAME, settings
from .stream import DRONE, connect

NS_WINDOW = 1_000_000_000


def verify_settings(rpc, outdoor=False, height=None):
    """Refuse mismatched frames, missing sensors and stale scene settings before arming."""
    try:
        scene = json.loads(rpc.getSettingsString())
        cfg = scene["Vehicles"][DRONE]["Sensors"][NAME]
        expected = settings()
        if outdoor:
            from .outdoor import profile
            expected = profile(height)
        for key, value in expected.items():
            if cfg[key] != value or isinstance(cfg[key], bool) != isinstance(value, bool):
                raise ValueError(key)
    except (ValueError, TypeError, KeyError, AttributeError) as exc:
        raise RuntimeError("AirSim did not load the expected local LiDAR settings") from exc


def hits_flu(raw):
    """Packed AirSim sensor-local FRD hit points. Empty sectors carry no free-space evidence."""
    if not isinstance(raw, (list, tuple, np.ndarray)) or not 24 <= len(raw) <= 3 * MAX_POINTS:
        raise Reject("lidar_point_count")
    try:
        data = np.asarray(raw)
        if data.ndim != 1 or data.size % 3 or data.dtype.kind not in "fiu":
            raise Reject("lidar_layout")
        xyz = data.reshape(-1, 3).astype(np.float64)
    except (TypeError, ValueError, OverflowError) as exc:
        raise Reject("lidar_layout") from exc
    if not np.isfinite(xyz).all() or np.max(np.abs(xyz)) > 100.01:
        raise Reject("lidar_nonfinite_or_out_of_range")
    length = np.linalg.norm(xyz, axis=1)
    if np.any(length < .05) or np.any(length > 100.01):
        raise Reject("lidar_range")
    # Detect an inertial-frame payload even if a renderer echoed our requested settings.
    # A 1 degree tolerance allows for floating point ray-intersection error.
    if np.any(np.abs(xyz[:, 2]) > length * np.sin(np.radians(25.))):
        raise Reject("lidar_vertical_field")
    return np.ascontiguousarray(xyz @ FRD_FLU, dtype="<f4")


@dataclass
class Scan:
    stamp: int
    sim_stamp: int
    body: np.ndarray
    attitude: np.ndarray
    points: np.ndarray


class ScanClock:
    """getLidarData returns the last scan, often older than the current RPC.

    Keep a short history of low-RTT simulator clock anchors. No timestamp from
    message arrival, no extrapolation, no assumption of real-time lockstep.
    """
    def __init__(self):
        self.anchors = deque(maxlen=24)
        self.last = 0

    def anchor(self, sim, before, after):
        if type(sim) is not int or min(sim, before) <= 0 or not 0 <= after-before <= 40_000_000:
            raise Reject("lidar_clock_rtt")
        mid = (before+after)//2
        if self.anchors:
            prev, wall = self.anchors[-1]
            if sim < prev or mid <= wall:
                raise RuntimeError("LiDAR simulator or local clock reset")
            if sim == prev:
                return
        self.anchors.append((sim, mid))

    def map(self, stamp, now):
        if type(stamp) is not int or stamp <= 0 or stamp < self.last:
            raise Reject("lidar_scan_order")
        if stamp == self.last:
            return None
        for i in range(len(self.anchors)-1, 0, -1):
            a, b = self.anchors[i-1]
            c, d = self.anchors[i]
            if a <= stamp <= c and d-b <= 250_000_000:
                mapped = b + (stamp-a)*(d-b)//(c-a)
                if not 0 <= now-mapped <= 200_000_000:
                    raise Reject("lidar_stale")
                self.last = stamp
                return mapped
        raise Reject("lidar_unbracketed")


class Reader:
    def __init__(self, rpc, telemetry, outdoor=False):
        self.rpc, self.telemetry = rpc, telemetry
        self.clock = ScanClock()
        self.outdoor = outdoor
        self.convert = hits_flu
        if outdoor:
            from .outdoor import points_flu
            self.convert = points_flu

    def read(self):
        data = self.rpc.getLidarData(lidar_name=NAME, vehicle_name=DRONE)
        before = time.time_ns()
        state = self.rpc.getMultirotorState(vehicle_name=DRONE)
        after = time.time_ns()
        if self.outdoor:
            # The published /clock, MAVROS headers and cloud acquisition now
            # share the actual simulator nanoseconds. Never extrapolate.
            stamp=data.time_stamp
            if type(stamp) is not int or stamp<=0 or stamp<self.clock.last:
                raise Reject("lidar_scan_order")
            if stamp==self.clock.last:
                return None
            if not 0<=state.timestamp-stamp<=200_000_000 or after-before>40_000_000:
                raise Reject("lidar_stale")
            self.clock.last=stamp
        else:
            self.clock.anchor(state.timestamp, before, after)
            stamp = self.clock.map(data.time_stamp, after)
        if stamp is None:
            return None
        # Never read data.pose, data.segmentation or any simulator world position.
        points = self.convert(data.point_cloud)
        body, attitude = self.telemetry.history.at(stamp, wait=.12)
        return Scan(stamp, data.time_stamp, body, attitude, points)


def preflight(rpc, telemetry, check, log, outdoor=False, height=None):
    verify_settings(rpc, outdoor, height)
    reader = Reader(rpc, telemetry, outdoor)
    end = time.monotonic()+5.
    counts, last = [], "no new scans"
    while time.monotonic() < end:
        check()
        try:
            scan = reader.read()
            if scan is not None:
                counts.append(len(scan.points))
                if len(counts) == 3:
                    log("lidar_preflight", sensor=NAME, points=counts, armed=False)
                    return
        except Reject as exc:
            last = str(exc)
        time.sleep(.035)
    raise RuntimeError("LiDAR preflight failed: "+last)


class LidarWorker:
    """Own a separate RPC client so acquisition never serializes depth or control."""
    def __init__(self, planner):
        self.planner = planner
        self.done, self.error = threading.Event(), None
        self.last = time.monotonic()
        self.drops = Counter()
        self.outdoor = getattr(planner.lidar, "outdoor", False)
        self.window = deque(maxlen=15)
        self.recent = threading.Lock()
        self.thread = threading.Thread(target=self.loop, daemon=True)

    def at_exposure(self, sim_ns):
        """Only scans acquired no later than the observation, with their own pose."""
        with self.recent:
            return tuple(s for s in self.window if 0 <= sim_ns-s.sim_stamp <= NS_WINDOW)

    def loop(self):
        rpc = None
        try:
            rpc = connect(timeout=3)
            reader = Reader(rpc, self.planner.telemetry, self.outdoor)
            while not self.done.is_set():
                tick = time.monotonic()
                center = self.planner.center
                if center is None:
                    self.last = tick
                    self.done.wait(.035)
                    continue
                try:
                    scan = reader.read()
                    if scan is not None and center is self.planner.center:
                        if self.planner.lidar.publish(scan, center):
                            self.last = time.monotonic()
                            if self.outdoor:
                                with self.recent:
                                    self.window.append(scan)
                                self.planner.log("lidar_sent", stamp_ns=scan.stamp,
                                     sim_ns=scan.sim_stamp, body=scan.body.tolist(),
                                     rotation=scan.attitude.tolist(), n=len(scan.points),
                                     max_m=float(np.linalg.norm(scan.points,axis=1).max()))
                except Reject as exc:
                    self.drops[str(exc)] += 1
                if time.monotonic()-self.last > 1. and center is self.planner.center:
                    raise RuntimeError("no usable LiDAR scans for one second")
                self.done.wait(max(.002, .04-(time.monotonic()-tick)))
        except BaseException as exc:
            self.error = exc
        finally:
            if rpc is not None:
                rpc.client.close()

    def check(self):
        if self.error:
            raise RuntimeError("planning LiDAR failed") from self.error
        if self.planner.center is not None and time.monotonic()-self.last > 1.:
            raise RuntimeError("stale planning LiDAR")

    def stop(self):
        self.done.set()
        self.thread.join(7.)
        if self.thread.is_alive():
            raise TimeoutError("LiDAR worker did not exit")
        self.planner.lidar.seal()
        self.planner.log("lidar_summary", rejected=dict(self.drops), **self.planner.lidar.summary())
