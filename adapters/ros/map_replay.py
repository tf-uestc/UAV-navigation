"""Offline Livox packet handoff. Only raw measurements and calibrated messages."""
from dataclasses import asdict
from hashlib import sha256
import json

import numpy as np

from navigation_core.outdoor.map_replay import Session
from . import _messages as msg
from .outdoor import SensorReader, SensorRig, _rotate


def livox_session(rig: SensorRig, clock_id, lidar_id, accepted_tags, min_interval_ns):
    params = asdict(rig)
    for name in ("enu_from_parent", "body_from_child", "body_from_lidar", "body_from_optical"):
        params[name] = params[name].tolist()
    tags = sorted(set(msg.integer(tag, 255) for tag in accepted_tags))
    if not tags:
        raise ValueError("missing accepted return tags")
    source = ["Livox CustomMsg", params, msg.integer(lidar_id, 255), tags]
    digest = sha256(json.dumps(source, sort_keys=True, separators=(",", ":"), allow_nan=False).encode())
    return Session(clock_id, digest.hexdigest(), min_interval_ns, rig.max_scan_ns,
                   rig.min_range_m, rig.max_range_m)


def offer_livox(grid, reader: SensorReader, message, packet, *, lidar_id, accepted_tags,
                min_interval_ns, confirmed=False, grouped=False):
    """Decode exactly one original CustomMsg. Never substitute a split scan or a view."""
    if confirmed is not True:
        return None
    tags = tuple(accepted_tags)
    source = livox_session(reader.rig, reader.clock_id, lidar_id, tags, min_interval_ns)
    if (reader.now_ns != packet.arrival_ns or packet.start_ns != msg.integer(message.timebase)
            or packet.count != msg.integer(message.point_num)
            or (hasattr(message.header, "seq") and msg.integer(message.header.seq) != packet.sequence)):
        raise ValueError("wrong Livox packet identity")
    batch = reader.livox(message, lidar_id=lidar_id, accepted_tags=tags)
    # Reuse the original odometry-child interpolation and lever arm, before
    # Cloud reduces the world coordinates to float32. The sink also checks
    # these displacements against each timestamped registered endpoint.
    _, rotations = reader._at(batch.stamps_ns)
    xyz = np.asarray([(p.x, p.y, p.z) for p in message.points], dtype=float)
    mount = reader._child_from_body @ reader.rig.body_from_lidar
    rays = _rotate(rotations, xyz @ mount[:3, :3].T) @ reader.rig.enu_from_parent[:3, :3].T
    sink = grid.receiver(source, packet, measured_rays=rays, measured_ranges=np.linalg.norm(xyz, axis=1))
    if grouped:
        reader.offer_scan(batch, sink=sink, confirmed=True)
    else:
        sink.integrate_registered(batch.cloud, batch.stamps_ns, batch.origins_enu)
    return grid.latest
