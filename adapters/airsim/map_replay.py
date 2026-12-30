"""Feed a recorded outdoor AirSim scan to the same offline receiver as Livox."""
from hashlib import sha256
import json

import numpy as np

from navigation_core.outdoor.contracts import Cloud
from navigation_core.outdoor.map_replay import Session
from navigation_core.outdoor.mapping import offer_scan
from .outdoor import mount_z, profile


def airsim_session(clock_id, height, min_interval_ns):
    if height is None:
        raise ValueError("explicit measured LiDAR height required")
    calibrated = profile(mount_z(height))
    digest = sha256(json.dumps(calibrated, sort_keys=True, separators=(",", ":")).encode())
    return Session(clock_id, digest.hexdigest(), min_interval_ns, 1, .14999, 70.05)


def offer_airsim(grid, scan, packet, *, clock_id, height, min_interval_ns, confirmed=False):
    """Input is the existing lidar.Reader Scan in local estimated coordinates."""
    if confirmed is not True:
        return None
    source = airsim_session(clock_id, height, min_interval_ns)
    if (type(scan.stamp) is not int or type(scan.sim_stamp) is not int
            or scan.sim_stamp != scan.stamp or packet.start_ns != scan.stamp or packet.count < 8):
        raise ValueError("unpaired AirSim scan")
    p, r, xyz = np.asarray(scan.body, float), np.asarray(scan.attitude, float), np.asarray(scan.points)
    if (p.shape != (3,) or r.shape != (3, 3) or not np.isfinite(p).all() or not np.isfinite(r).all()
            or not np.allclose(r.T @ r, np.eye(3), rtol=0., atol=1e-6) or np.linalg.det(r) < .999999
            or xyz.dtype != np.dtype("<f4") or xyz.shape != (packet.count, 3) or not np.isfinite(xyz).all()):
        raise ValueError("invalid AirSim pose or scan")
    xyz = xyz.astype(float)
    ranges = np.linalg.norm(xyz, axis=1)
    if (np.any(ranges < source.min_range_m) or np.any(ranges > source.max_range_m)
            or np.any(xyz[:, 2]/ranges < -.79863561) or np.any(xyz[:, 2]/ranges > .13917321)):
        raise ValueError("invalid local AirSim returns")
    origin = p+r[:, 2]*mount_z(height)
    rays = xyz @ r.T
    cloud = Cloud(scan.stamp, origin+rays, origin)
    sink = grid.receiver(source, packet, measured_rays=rays, measured_ranges=ranges)
    offer_scan((cloud,), sink=sink, confirmed=True)
    return grid.latest
