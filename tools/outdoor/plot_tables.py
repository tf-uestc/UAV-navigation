"""Generate bounded, relative, aggregated charts from pinned flight scores on the recording host.

No engine coordinates, individual sensor rows, UTC, log text or images are exported.
The timeline is only an aid to reading the original score, never a substitute for it.
"""
import argparse
import hashlib
import math
from pathlib import Path
import re
from statistics import fmean

from . import flight_bundle as bundle
from . import flight_figure as charts
from .flight_figure import require


def finite_round(number, digits=3):
    return round(charts.number(number), digits)


def check_id(run):
    require(isinstance(run, str) and re.fullmatch("[a-zA-Z0-9_-]{1,96}", run), "invalid run")
    return run


def timeline(meta, data, raw):
    """Equal-time bins with speed extrema. Preserve scorer-derived stop intervals separately."""
    times, points, speeds = data["times"], data["points"], data["speeds"]
    require(len(raw) == len(times) == len(points) == len(speeds), "sample count")
    span = meta["flight_s"]
    unique = [i for i,t in enumerate(times) if 0 <= t <= span and
              (i+1 == len(times) or times[i+1] != t)]
    require(len(unique) == meta["flight_samples"] >= 2 and span > 0, "trajectory interval")
    first = points[unique[0]]
    n = min(120, max(1, math.ceil(span / .25)))
    bins = [[] for _ in range(n)]
    accels = [[] for _ in range(n)]
    previous = None
    for i in unique:
        col = min(n - 1, int(times[i]*n/span))
        bins[col].append(i)
        current = charts.xyz(raw[i]["velocity_ned"])
        if previous is not None:
            t0, v0 = previous
            dt = times[i] - t0
            require(dt > 0, "reversed clock")
            # No derivatives over unobserved gaps.
            if dt <= charts.MAX_GAP:
                accels[col].append(math.dist(v0, current) / dt)
        previous = times[i], current

    def rel(point):
        return [finite_round(v-v0, 2) for v,v0 in zip(charts.xyz(point),first)]

    cells = []
    for ix,indices in enumerate(bins):
        if not indices:
            cells.append(None)
            continue
        mean_p = [fmean(points[i][k] for i in indices) for k in range(3)]
        v = [speeds[i] for i in indices]
        a = accels[ix]
        cells.append([finite_round(fmean(times[i] for i in indices)), *rel(mean_p),
                      *map(finite_round, (min(v),fmean(v),max(v))),
                      finite_round(fmean(a)) if a else None, len(indices)])
    rounded = lambda t: None if t is None else finite_round(t)
    return dict(duration=rounded(span), buckets=cells,
                targets=[rel(g["point"])+[rounded(g["hit_s"])] for g in meta["gates"]],
                replaced=rel(meta["original_targets"][-1]) if meta["retarget_s"] is not None else None,
                stops=[[rounded(s["start_s"]),rounded(s["end_s"])] for s in meta["stops"]],
                events=[[m["event"],rounded(m["time_s"])] for m in meta["events"]
                        if m["event"] in charts.EVENTS],
                switches=[rounded(m["time_s"]) for m in meta["switches"]],
                gaps=[[rounded(a), rounded(b)] for a,b in meta["gaps"] if a < span and b >= 0])


def graph(source, row):
    r = check_id(row["run_id"])
    entry = dict(run=r, score_sha=row["score_sha"])
    if not entry["score_sha"]:
        return dict(entry, unavailable="missing_score")
    route, result, base, events, raw = charts.load(source/r, source/r/"score.json", r)
    require(row["score_sha"] == row["sealed_score_sha"] == base["score_sha"], "unbound score")
    require(row["route_sha"] == result["route_sha"] and row["mode"] == base["mode"], "identity")
    if not raw or not all(any(e["event"] == name for e in events) for name in ("flight_begin","flight_end")):
        require(row["passed"] is False, "passed without a complete trace")
        return dict(entry, unavailable="partial_flight_interval")
    meta, data = charts.analyse(route, result, base, events, raw)
    return dict(entry, **timeline(meta, data, raw))


def export(analysis_path, runs, output, pin):
    raw = Path(analysis_path).read_bytes()
    require(hashlib.sha256(raw).hexdigest() == pin, "analysis mismatch")
    report = bundle.parse(raw)
    flights = report["flights"]
    require(len(flights) == len({r["run_id"] for r in flights}) == report["planned"], "incomplete list")
    items = [graph(Path(runs),row) for row in flights]
    result = dict(schema="outdoor-flight-bins/1", analysis_sha=pin,
                  fields="time_s,mean_e_m,mean_n_m,mean_u_m,min_mps,mean_mps,max_mps,mean_acc_mps2,n",
                  flights=items)
    out = bundle.canonical(result)
    with Path(output).open("xb") as dst:
        dst.write(out)
    print(len(items), sum("unavailable" in x for x in items), len(out),hashlib.sha256(out).hexdigest())


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    for key in ("analysis","runs","output"):
        cli.add_argument(key, type=Path)
    cli.add_argument("--analysis-sha", required=True)
    args = cli.parse_args()
    export(args.analysis,args.runs,args.output,args.analysis_sha)
