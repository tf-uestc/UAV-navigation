"""Offline Livox packet handoff. Only raw measurements and calibrated messages."""
from dataclasses import asdict
from hashlib import sha256
from itertools import chain
import json
from operator import attrgetter

import numpy as np

from navigation_core.outdoor.contracts import Cloud
from navigation_core.outdoor.map_replay import Session
from . import _messages as msg
from .outdoor import SensorReader, SensorRig, _checked, _rotate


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


def _offsets(points, allowed):
    # Check integer types before NumPy conversion. A uint32 cast would wrap
    # negative offsets, and a floating-point aggregate would accept booleans.
    for p in points:
        dt, tag, line, value = p.offset_time, p.tag, p.line, p.reflectivity
        if type(dt) is not int or type(tag) is not int or type(line) is not int or type(value) is not int:
            dt, tag, line, value = map(msg.integer, (dt, tag, line, value))
        if not (0 <= dt < 2**32 and tag in allowed and 0 <= line <= 255 and 0 <= value <= 255):
            raise ValueError("invalid Livox timing or quality fields")
        yield dt


@_checked
def _bulk(reader, message, packet, lidar_id, tags):
    """Original decoder and registration constraints, retaining the initial float64 rays."""
    rig = reader.rig
    if (msg.stamp(message, rig.lidar_frame) != packet.start_ns
            or msg.integer(message.lidar_id, 255) != lidar_id
            or len(message.points) != packet.count or packet.count > msg.MAX_POINTS):
        raise ValueError("unpaired Livox message")
    offsets = np.fromiter(_offsets(message.points, frozenset(tags)), np.int64, count=packet.count)
    if np.any(offsets[1:] < offsets[:-1]) or offsets[-1] >= rig.max_scan_ns:
        raise ValueError("out-of-order or excessive firing offsets")
    end = msg.integer(packet.start_ns+int(offsets[-1]))
    reader._recent(end)
    values = chain.from_iterable(map(attrgetter("x", "y", "z"), message.points))
    xyz = np.fromiter(values, float, count=3*packet.count).reshape(-1, 3)
    lengths = np.linalg.norm(xyz, axis=1)
    if (not np.isfinite(xyz).all() or np.any(lengths < rig.min_range_m)
            or np.any(lengths > rig.max_range_m)):
        raise ValueError("invalid measured return")
    stamps = packet.start_ns+offsets
    # The same child-frame slerp, mount and ENU transform as SensorReader.
    # Keep these arrays from this single interpolation for both origins and rays.
    positions, rotations = reader._at(stamps)
    mount = reader._child_from_body @ rig.body_from_lidar
    world = rig.enu_from_parent
    origins = positions + _rotate(rotations, mount[:3, 3])
    origins = origins @ world[:3, :3].T + world[:3, 3]
    rays = _rotate(rotations, xyz @ mount[:3, :3].T) @ world[:3, :3].T
    return Cloud(end, origins+rays, origins[-1]), stamps, origins, rays, lengths


def _source(reader, message, packet, lidar_id, tags, min_interval_ns):
    source = livox_session(reader.rig, reader.clock_id, lidar_id, tags, min_interval_ns)
    if (reader.now_ns != packet.arrival_ns or packet.start_ns != msg.integer(message.timebase)
            or packet.count != msg.integer(message.point_num)
            or packet.count != len(message.points)
            or (hasattr(message.header, "seq") and msg.integer(message.header.seq) != packet.sequence)):
        raise ValueError("wrong Livox packet identity")
    # A numeric-looking string or a bool in a JSON export can otherwise pass
    # both NumPy float conversion and range checks. Real ROS supplies floats.
    for point in message.points:
        if type(point.x) is not float or type(point.y) is not float or type(point.z) is not float:
            if not all(type(v) in (int, float) or isinstance(v, (np.integer, np.floating))
                       for v in (point.x, point.y, point.z)):
                raise ValueError("nonnumeric Livox return")
    return source


def _prepare_livox(reader, message, packet, *, lidar_id, accepted_tags, min_interval_ns):
    """Freeze one packet without accessing a map. Sequence checks happen at commit."""
    tags = tuple(accepted_tags)
    source = _source(reader, message, packet, lidar_id, tags, min_interval_ns)
    cloud, stamps, origins, rays, lengths = _bulk(reader, message, packet, lidar_id, tags)

    def commit(grid):
        sink = grid.receiver(source, packet, measured_rays=rays, measured_ranges=lengths)
        sink.integrate_registered(cloud, stamps, origins)
        return grid.latest

    return commit


def offer_livox(grid, reader: SensorReader, message, packet, *, lidar_id, accepted_tags,
                min_interval_ns, confirmed=False, grouped=False):
    """Decode exactly one original CustomMsg. Never substitute a split scan or a view."""
    if confirmed is not True:
        return None
    if not grouped:
        return _prepare_livox(reader, message, packet, lidar_id=lidar_id, accepted_tags=accepted_tags,
                              min_interval_ns=min_interval_ns)(grid)
    # The original grouped adapter remains the end-to-end comparison path.
    tags = tuple(accepted_tags)
    source = _source(reader, message, packet, lidar_id, tags, min_interval_ns)
    batch = reader.livox(message, lidar_id=lidar_id, accepted_tags=tags)
    # Reuse the original odometry-child interpolation and lever arm, before
    # Cloud reduces the world coordinates to float32. The sink also checks
    # these displacements against each timestamped registered endpoint.
    _, rotations = reader._at(batch.stamps_ns)
    xyz = np.asarray([(p.x, p.y, p.z) for p in message.points], dtype=float)
    mount = reader._child_from_body @ reader.rig.body_from_lidar
    rays = _rotate(rotations, xyz @ mount[:3, :3].T) @ reader.rig.enu_from_parent[:3, :3].T
    sink = grid.receiver(source, packet, measured_rays=rays, measured_ranges=np.linalg.norm(xyz, axis=1))
    reader.offer_scan(batch, sink=sink, confirmed=True)
    return grid.latest
