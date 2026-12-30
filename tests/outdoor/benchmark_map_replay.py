"""Paired, synthetic-only CPU timings. Recorded times are fixture data, not throughput."""
import argparse
from dataclasses import asdict
from hashlib import sha256
import json
from statistics import median
from time import perf_counter_ns

import numpy as np

from adapters.ros.map_replay import livox_session, offer_livox
from navigation_core.outdoor.map_replay import Geometry, Packet
from tests.outdoor.test_ros_sensors import START, custom, odom, reader, rig
from tools.outdoor.map_window import compiled_window, offline_grid


def benchmark(points, frames):
    if not 1 <= points <= 65536 or not 1 <= frames <= 500:
        raise ValueError("invalid benchmark size")
    cfg = rig()
    options = dict(lidar_id=0, accepted_tags=[16], min_interval_ns=100_000_000)
    session = livox_session(cfg, "fixture", **options)
    geom = Geometry((-56., -56., -4.), (1120, 1120, 80), .1, (8., 8., 4.), .4, 3.8, 7.5)
    rng = np.random.default_rng(8034)
    times = {False: [], True: []}
    costs = {"grouped": [], "vector": []}
    receipts = []
    digest = sha256()
    with compiled_window() as exe, offline_grid(exe, geom, session, timings=times[False]) as vector, \
            offline_grid(exe, geom, session, timings=times[True]) as grouped:
        for i in range(frames+1):  # same warmup packet on each independent C++ process
            start = START+i*100_000_000
            arrival = start+80_000_000
            wall = 10_000_000_000+i*100_000_000
            meta = Packet(i, start, points, arrival, wall, arrival+10_000_000, wall+10_000_000)
            sensor = reader(cfg, [odom(start, .03*i, .02*i), odom(arrival, .03*i+.024, .02*i+.016)],
                            now=arrival)
            angles = rng.uniform(-np.pi, np.pi, points)
            elevation = rng.uniform(-.9, .11, points)
            ranges = rng.uniform(.3, 24., points)
            horizontal = ranges*np.cos(elevation)
            raw = np.column_stack((horizontal*np.cos(angles), horizontal*np.sin(angles),
                                   ranges*np.sin(elevation))).astype(np.float32)
            offsets = np.arange(points, dtype=np.int64)*80_000_000//points
            # The ROS Python wire decoder exposes FLOAT32 values as Python floats.
            message = custom([(*xyz, start+int(dt)) for xyz, dt in zip(raw.tolist(), offsets)], start)
            message.header.seq = i
            for mode in ((False, True) if i % 2 else (True, False)):
                before = perf_counter_ns()
                offer_livox(grouped if mode else vector, sensor, message, meta,
                             confirmed=True, grouped=mode, **options)
                total = perf_counter_ns()-before
                bridge, cpp = times[mode][-1]
                if i:
                    costs["grouped" if mode else "vector"].append(
                        (total, total-bridge, cpp, bridge-cpp))
            # Equality includes the full byte grid, bounds, packet times, ordered
            # original stamps/origins/vector/range digest, source and freshness.
            a, b = grouped.latest, vector.latest
            if (a != b or a.packet != meta or a.first_ns != start
                    or a.last_ns != start+int(offsets[-1]) or a.groups != points):
                raise AssertionError("grouped and vector snapshots differ")
            digest.update(a.rays_sha.encode()+a.data)
            if i:
                receipts.append(dict(packet=asdict(meta), first_ns=a.first_ns, last_ns=a.last_ns,
                                     groups=a.groups, lo=a.lo, shape=a.shape, rays_sha=a.rays_sha,
                                     grid_sha=sha256(a.data).hexdigest(),
                                     grouped_ns=costs["grouped"][-1], vector_ns=costs["vector"][-1]))

    def summary(rows):
        return {name: dict(median=round(median(values)*1e-6, 3), maximum=round(max(values)*1e-6, 3))
                for name, values in zip(("total_ms", "python_ms", "cpp_window_ms", "transfer_and_copy_ms"),
                                        zip(*rows))}

    return dict(points_per_scan=points, timed_frames=frames, warmup=1, history_sha=digest.hexdigest(),
                timing_columns=["total", "python", "cpp_window", "transfer_and_copy"], receipts=receipts,
                cells_per_frame=len(a.data), **{key: summary(rows) for key, rows in costs.items()})


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--points", type=int, default=16384)
    parser.add_argument("--frames", type=int, default=8)
    args = parser.parse_args()
    print(json.dumps(benchmark(args.points, args.frames), sort_keys=True))
