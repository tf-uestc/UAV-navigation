"""Offline comparison of serial and one-packet preparation using frozen synthetic inputs."""
from dataclasses import asdict
from hashlib import sha256
from itertools import islice
import json
from pathlib import Path
from statistics import mean, median
from time import perf_counter_ns

from navigation_core.outdoor.map_delta import changed_rows
from tests.outdoor.benchmark_map_replay import samples, setup
from tools.outdoor.map_series import recorded_livox
from tools.outdoor.map_window import compiled_window


def _summary(durations, rows):
    total_ms = [r[0]*1e-6 for r in rows]
    return dict(block_ns=durations, elapsed_per_packet_ms=round(sum(durations)/len(rows)*1e-6, 3),
                packets_per_second=round(len(rows)*1e9/sum(durations), 3),
                latency_mean_ms=round(mean(total_ms), 3), latency_median_ms=round(median(total_ms), 3),
                latency_max_ms=round(max(total_ms), 3), latency_over_100=sum(m > 100 for m in total_ms))


def benchmark():
    path = Path(__file__).resolve().parents[2]/"docs/outdoor/map-replay-optimized.json"
    baseline = json.loads(path.read_bytes())
    cfg, options, session, geom = setup()
    count, points = baseline["timed_frames"], baseline["points_per_scan"]
    if count != 60 or points != 16384 or len(baseline["receipts"]) != count:
        raise ValueError("unexpected benchmark reference")
    records = samples(cfg, points, count)
    times = [[], []]
    blocks = [[], []]
    digest, receipts = sha256(), []
    with compiled_window() as exe, \
            recorded_livox(exe, geom, session, **options, timings=times[0]) as serial, \
            recorded_livox(exe, geom, session, **options, timings=times[1], prepare_next=True) as ahead:
        warmup = next(records)
        before, = serial([warmup], confirmed=True)
        other, = ahead([warmup], confirmed=True)
        if before != other:
            raise AssertionError("warmup mismatch")
        digest.update(before.rays_sha.encode()+before.data)
        for costs in times:
            costs.clear()
        for block in range(6):
            items = list(islice(records, 10))  # raw message construction outside both timers
            results = [[], []]
            for mode in ((1, 0) if block % 2 else (0, 1)):
                fn = ahead if mode else serial
                start = perf_counter_ns()
                results[mode] = list(fn(items, confirmed=True))
                blocks[mode].append(perf_counter_ns()-start)
            if len(results[0]) != 10 or results[0] != results[1]:
                raise AssertionError("serial and buffered snapshots differ")
            for current in results[0]:
                i = len(receipts)
                ref = baseline["receipts"][i]
                if (asdict(current.packet) != ref["packet"] or current.rays_sha != ref["rays_sha"]
                        or current.first_ns != ref["first_ns"] or current.last_ns != ref["last_ns"]
                        or current.groups != ref["groups"] or list(current.lo) != ref["lo"]
                        or list(current.shape) != ref["shape"] or sha256(current.data).hexdigest() != ref["grid_sha"]):
                    raise AssertionError("changed sensor or grid at packet %d" % (i+1))
                digest.update(current.rays_sha.encode()+current.data)
                start = perf_counter_ns()
                delta = changed_rows(before, current)
                delta_ns = perf_counter_ns()-start
                if delta.reconstruct(before) != current.data:
                    raise AssertionError("incorrect incremental rows")
                receipts.append(dict(sequence=current.packet.sequence, serial_ns=times[0][i],
                                     ahead_ns=times[1][i], delta_ns=delta_ns,
                                     delta_bytes=len(delta.indices)+len(delta.codes), full_bytes=len(current.data)))
                before = current
            del results, items
    if digest.hexdigest() != baseline["history_sha"]:
        raise AssertionError("different replay history")
    return dict(points_per_scan=points, timed_frames=count, history_sha=digest.hexdigest(), warmup=1,
                timing_columns=["latency", "prepare", "wait", "submit_python", "worker_inclusive",
                                "cpp_window_within_worker"],
                serial=_summary(blocks[0], times[0]), prepare_next=_summary(blocks[1], times[1]),
                delta_median_ms=round(median(r["delta_ns"] for r in receipts)*1e-6, 3),
                delta_payload_fraction=round(sum(r["delta_bytes"] for r in receipts) /
                                             sum(r["full_bytes"] for r in receipts), 4),
                receipts=receipts)


if __name__ == "__main__":
    print(json.dumps(benchmark(), sort_keys=True))
