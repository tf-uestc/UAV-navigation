"""Paired, synthetic-only CPU timings. Recorded times are fixture data, not throughput."""
import argparse
from dataclasses import asdict
from hashlib import sha256
import json
from pathlib import Path
from statistics import median
from time import perf_counter_ns

import numpy as np

from adapters.ros.map_replay import livox_session, offer_livox
from navigation_core.outdoor.map_replay import Geometry, Packet
from tests.outdoor.test_ros_sensors import START, custom, odom, reader, rig
from tools.outdoor.map_window import compiled_window, offline_grid


def setup():
    cfg = rig()
    options = dict(lidar_id=0, accepted_tags=[16], min_interval_ns=100_000_000)
    session = livox_session(cfg, "fixture", **options)
    geom = Geometry((-56., -56., -4.), (1120, 1120, 80), .1, (8., 8., 4.), .4, 3.8, 7.5)
    return cfg, options, session, geom


def samples(cfg, points, frames):
    rng = np.random.default_rng(8034)
    for i in range(frames+1):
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
        yield sensor, message, meta


def benchmark(points, frames, *, check_baseline=False):
    if not 1 <= points <= 65536 or not 1 <= frames <= 500:
        raise ValueError("invalid benchmark size")
    baseline = None
    if check_baseline:
        path = Path(__file__).resolve().parents[2]/"docs/outdoor/map-replay-baseline.json"
        baseline = json.loads(path.read_bytes())
        if points != baseline["points_per_scan"] or frames < baseline["timed_frames"]:
            raise ValueError("baseline requires 16384 points and at least 10 timed frames")
    cfg, options, session, geom = setup()
    final_offset = (points-1)*80_000_000//points
    times = {False: [], True: []}
    costs = {"grouped": [], "vector": []}
    receipts = []
    digest = sha256()
    with compiled_window() as exe, offline_grid(exe, geom, session, timings=times[False]) as vector, \
            offline_grid(exe, geom, session, timings=times[True]) as grouped:
        for i, (sensor, message, meta) in enumerate(samples(cfg, points, frames)):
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
            if (a != b or a.packet != meta or a.first_ns != meta.start_ns
                    or a.last_ns != meta.start_ns+final_offset or a.groups != points):
                raise AssertionError("grouped and vector snapshots differ")
            digest.update(a.rays_sha.encode()+a.data)
            if i:
                receipts.append(dict(packet=asdict(meta), first_ns=a.first_ns, last_ns=a.last_ns,
                                     groups=a.groups, lo=a.lo, shape=a.shape, rays_sha=a.rays_sha,
                                     grid_sha=sha256(a.data).hexdigest(),
                                     grouped_ns=costs["grouped"][-1], vector_ns=costs["vector"][-1]))
                if baseline and i <= baseline["timed_frames"]:
                    old = baseline["receipts"][i-1]
                    current = json.loads(json.dumps(receipts[-1]))
                    if any(current[k] != old[k] for k in old if k not in ("grouped_ns", "vector_ns")):
                        raise AssertionError("registered rays or grid differ from frozen baseline")
                    if i == baseline["timed_frames"] and digest.hexdigest() != baseline["history_sha"]:
                        raise AssertionError("frozen sequence mismatch")

    def summary(rows):
        result = {name: dict(median=round(median(values)*1e-6, 3), maximum=round(max(values)*1e-6, 3))
                for name, values in zip(("total_ms", "python_ms", "cpp_window_ms", "transfer_and_copy_ms"),
                                        zip(*rows))}
        result["total_ms"]["over_100"] = sum(r[0] > 100_000_000 for r in rows)
        result["total_ms"]["mean"] = round(sum(r[0] for r in rows)*1e-6/len(rows), 3)
        return result

    return dict(points_per_scan=points, timed_frames=frames, warmup=1, history_sha=digest.hexdigest(),
                baseline_sha=baseline["history_sha"] if baseline else None,
                timing_columns=["total", "python", "cpp_window", "transfer_and_copy"], receipts=receipts,
                cells_per_frame=len(a.data), **{key: summary(rows) for key, rows in costs.items()})


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--points", type=int, default=16384)
    parser.add_argument("--frames", type=int, default=8)
    parser.add_argument("--check-baseline", action="store_true")
    args = parser.parse_args()
    print(json.dumps(benchmark(args.points, args.frames, check_baseline=args.check_baseline), sort_keys=True))
