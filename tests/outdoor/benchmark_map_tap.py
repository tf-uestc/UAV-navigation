"""Synthetic 10 Hz callback study. Never imports ROS, connects to a driver or publishes."""
from dataclasses import asdict
import argparse
from hashlib import sha256
import json
from pathlib import Path
from statistics import mean, median
from threading import Event, Thread
import time

from adapters.ros.map_replay import _bulk
from adapters.ros.map_tap import MapTap, TapConfig, Tick, Stopped
from adapters.ros.outdoor import SensorReader
from tests.outdoor.benchmark_map_replay import samples, setup
from tests.outdoor.test_ros_sensors import START, odom
from tools.outdoor.map_tap_store import event
from tests.outdoor.map_tap_wire import compiled_shared, shared_grid
from tools.outdoor.map_window import compiled_window, offline_grid


class _Point:
    """Use ROS-like fixed fields, preserving each decoded Python scalar exactly."""
    __slots__ = ("offset_time", "x", "y", "z", "reflectivity", "tag", "line")

    def __init__(self, p):
        self.offset_time, self.x, self.y, self.z = p.offset_time, p.x, p.y, p.z
        self.reflectivity, self.tag, self.line = p.reflectivity, p.tag, p.line


def fixture():
    path = Path(__file__).resolve().parents[2]/"docs/outdoor/map-replay-optimized.json"
    baseline = json.loads(path.read_bytes())
    rig, settings, session, geometry = setup()
    cfg = TapConfig(rig, geometry, session.clock_id, **settings, lidar_topic="/raw",
                    odom_topic="/loc", lidar_source="/sensor", odom_source="/estimate",
                    max_poses=64, max_wait_ns=100_000_000, clock_error_ns=1_000_000)
    lidar = dict(callerid=cfg.lidar_source)
    pose = dict(callerid=cfg.odom_source)
    rows = []
    for i, (_, cloud, p) in enumerate(samples(rig, baseline["points_per_scan"], baseline["timed_frames"])):
        cloud._connection_header = lidar
        cloud.points = [_Point(point) for point in cloud.points]
        a = odom(p.start_ns, .03*i, .02*i)
        b = odom(p.arrival_ns, .03*i+.024, .02*i+.016)
        a._connection_header = b._connection_header = pose
        a.header.seq, b.header.seq = 2*i, 2*i+1
        rows.append((p, a, b, cloud))
    return cfg, rows, baseline


def timing_ns(arrays):
    return dict(values=arrays, median_ms=[round(median(col)*1e-6, 3) for col in zip(*arrays)],
                mean_ms=[round(mean(col)*1e-6, 3) for col in zip(*arrays)],
                max_ms=[round(max(col)*1e-6, 3) for col in zip(*arrays)])


def compare(exe, cfg, rows, baseline, factory):
    """Use fixed measurement clocks for the equality check, actual wall time for costs."""
    perf = time.perf_counter_ns
    costs, worker = [], []
    digest = sha256()
    with factory(exe, cfg.geometry, cfg.session, timings=worker) as grid:
        now = START
        tap = MapTap(cfg, grid, lambda: Tick(now, now-START+9_920_000_000))
        for i, (p, first, last, cloud) in enumerate(rows):
            t0 = perf()
            now = p.start_ns
            tap.pose(first)
            now = p.arrival_ns
            tap.pose(last)
            t1 = perf()
            tap.scan(cloud)
            t2 = perf()
            now = p.finish_ns
            receipt, _ = tap.step()
            t3 = perf()
            info = event(receipt)
            t4 = perf()
            total, cpp = worker.pop()
            snap = receipt.snapshot
            digest.update(snap.rays_sha.encode()+snap.data)
            if not i:
                continue
            ref = baseline["receipts"][i-1]
            if (asdict(snap.packet) != ref["packet"] or list(snap.lo) != ref["lo"]
                    or list(snap.shape) != ref["shape"] or any(info[key] != ref[key] for key in
                       ("grid_sha", "rays_sha", "groups", "first_ns", "last_ns"))):
                raise AssertionError("reference mismatch at %d" % i)
            costs.append((t4-t0, t1-t0, t2-t1, t3-t2-total, total-cpp, cpp, t4-t3))
    if digest.hexdigest() != baseline["history_sha"]:
        raise AssertionError("different full history including warmup")
    return dict(history_sha=digest.hexdigest(), columns=["serial", "poses", "register", "submit",
                "pipe_and_copy", "cpp", "summary"], **timing_ns(costs))


def paced(exe, cfg, rows, baseline, factory, *, full):
    """Pose and scan callbacks run on one producer. The consumer commits sequentially."""
    perf = time.perf_counter_ns
    worker, measurements, arrivals, snapshots = [], [], [], []
    signal = Event()
    digest = sha256()
    with factory(exe, cfg.geometry, cfg.session, timings=worker) as grid:
        initial = perf()
        def clock():
            t = perf()
            return Tick(START+t-initial, t)
        tap = MapTap(cfg, grid, clock)
        def inject():
            try:
                for p, first, last, message in rows:
                    for when, pose in ((p.start_ns, first), (p.arrival_ns, last)):
                        remaining = when-clock().sensor
                        if remaining > 0:
                            time.sleep(remaining*1e-9)
                        tap.pose(pose)
                    tap.scan(message)
                    signal.set()
            except Exception as exc:
                tap.stop(str(exc))
                signal.set()
        feeder = Thread(target=inject, daemon=True)
        feeder.start()
        failure = None
        try:
            for i in range(len(rows)):
                item = tap.step()
                while item is None:
                    signal.wait(.002)
                    signal.clear()
                    item = tap.step()
                receipt, _ = item
                event(receipt, full=full)
                end = perf()
                tap.current()
                snapshot = receipt.snapshot
                snapshots.append(snapshot)
                arrivals.append(receipt.received.mono)
                _, cpp = worker.pop()
                if i:
                    measurements.append((end-receipt.received.mono, end-initial-(snapshot.packet.start_ns-START),
                                         receipt.received.sensor-rows[i][0].arrival_ns,
                                         receipt.queued.mono-receipt.received.mono,
                                         receipt.submitted.mono-receipt.queued.mono,
                                         receipt.finished.mono-receipt.submitted.mono, cpp,
                                         end-receipt.finished.mono))
        except Stopped as exc:
            failure = str(exc)
        finally:
            tap.stop(failure or "benchmark complete")
            feeder.join(timeout=2.)
    for i, snapshot in enumerate(snapshots):
        digest.update(snapshot.rays_sha.encode()+snapshot.data)
        if i:
            ref = baseline["receipts"][i-1]
            if (snapshot.rays_sha != ref["rays_sha"] or snapshot.groups != ref["groups"]
                    or sha256(snapshot.data).hexdigest() != ref["grid_sha"]):
                raise AssertionError("paced map mismatch")
    if not failure and digest.hexdigest() != baseline["history_sha"]:
        raise AssertionError("paced full history mismatch")
    n = len(measurements)
    return dict(failure=failure, received_including_warmup=len(arrivals), complete=n == len(rows)-1,
                packets_per_second=round(n*1e9/(end-arrivals[1]), 3) if n else 0.,
                over_100ms=sum(row[0] > 100_000_000 for row in measurements),
                history_sha=digest.hexdigest(), columns=["callback_to_summary", "sensor_age",
                "delivery_late", "register", "queued", "submit", "cpp_inside_submit", "summary"],
                **timing_ns(measurements))


def crossover(cfg, rows, baseline):
    """Matched inputs, alternating the submission order. No ROS or worker warm-start reuse."""
    source = cfg.session
    costs = [[], []]
    workers = [[], []]
    digest = sha256()
    with compiled_window() as pipe, compiled_shared() as shm, \
            offline_grid(pipe, cfg.geometry, source, timings=workers[0]) as a, \
            shared_grid(shm, cfg.geometry, source, timings=workers[1]) as b:
        for i, (packet, first, last, cloud) in enumerate(rows):
            reader = SensorReader(cfg.rig, [first, last], clock_id=cfg.clock_id, now_ns=packet.arrival_ns)
            beams = _bulk(reader, cloud, packet, cfg.lidar_id, cfg.accepted_tags)
            for k in ((1, 0) if i % 2 else (0, 1)):
                grid = (a, b)[k]
                start = time.perf_counter_ns()
                sink = grid.receiver(source, packet, measured_rays=beams[3], measured_ranges=beams[4])
                sink.integrate_registered(*beams[:3])
                elapsed = time.perf_counter_ns()-start
                worker, cpp = workers[k].pop()
                if i:
                    costs[k].append((elapsed, elapsed-worker, worker-cpp, cpp))
            if a.latest != b.latest:
                raise AssertionError("transport changed the snapshot")
            digest.update(a.latest.rays_sha.encode()+a.latest.data)
        if digest.hexdigest() != baseline["history_sha"]:
            raise AssertionError("different full paired history")
        pressure = [paced(exe, cfg, rows, baseline, factory, full=False)
                    for exe, factory in ((pipe, offline_grid), (shm, shared_grid),
                                         (shm, shared_grid), (pipe, offline_grid))]
    return dict(history_sha=digest.hexdigest(), columns=["submit", "python", "handoff", "cpp"],
                pipe=timing_ns(costs[0]), shared=timing_ns(costs[1]),
                order=["pipe", "shared", "shared", "pipe"], runs=pressure)


def benchmark(mode="pipe"):
    cfg, rows, baseline = fixture()
    if mode == "paired":
        return crossover(cfg, rows, baseline)
    compile_fn, factory = (compiled_shared, shared_grid) if mode == "shared" else (compiled_window, offline_grid)
    with compile_fn() as exe:
        comparison = compare(exe, cfg, rows, baseline, factory)
        full = paced(exe, cfg, rows, baseline, factory, full=True)
        pressure = paced(exe, cfg, rows, baseline, factory, full=False)
    return dict(mode="synthetic", rate_hz=10, warmup=1, points=baseline["points_per_scan"],
                frames=baseline["timed_frames"], comparison=comparison, full=full, paced=pressure)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("pipe", "shared", "paired"), default="pipe")
    print(json.dumps(benchmark(parser.parse_args().mode), sort_keys=True))
