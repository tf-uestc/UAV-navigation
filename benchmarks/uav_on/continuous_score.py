"""Local continuous protocol only. Never import this scorer in a navigation policy."""
import math
from statistics import mean

from navigation_core.settings import load
from .dataset import distance_to_goal

SPEC = load("continuous")
RADIUS = load("uav_on")["threshold_m"]


def distance(trace, key="ned"):
    return sum(math.dist(a[key], b[key]) for a, b in zip(trace, trace[1:]))


def evaluate(task, trace, reason, events, calls, load_summary=None):
    if not trace:
        raise ValueError("missing samples")
    for row in trace:
        if (not math.isfinite(row["s"]) or row["s"] < 0 or len(row["ned"]) != 3
                or not all(map(math.isfinite, row["ned"])) or type(row["collision"]) is not bool):
            raise ValueError("invalid sample")
    if any(row["collision"] for row in trace[:-1]):
        raise ValueError("trace must stop on first collision")
    intervals = [b["s"]-a["s"] for a, b in zip(trace, trace[1:])]
    if any(dt <= 0 for dt in intervals):
        raise ValueError("non-monotone time")
    collision = trace[-1]["collision"]
    gap = max(intervals, default=0.)
    if collision:
        reason = "collision"
    elif gap > SPEC["budget"]["max_gap_s"]:
        reason = "sample_gap"
    d = [distance_to_goal(s["ned"], task["pose"]) for s in trace]
    shortest = float(task["info"]["geodesic_distance"])
    if not math.isfinite(shortest) or shortest <= 0 or not all(map(math.isfinite, d)):
        raise ValueError("invalid annotation")
    path = distance(trace)
    sr = int(reason == "stop" and d[-1] <= RADIUS)
    visits = sum(v <= RADIUS and (i == 0 or d[i-1] > RADIUS) for i, v in enumerate(d))
    velocities = [[(y-x)/dt for x, y in zip(a["ned"], b["ned"])]
                  for a, b, dt in zip(trace, trace[1:], intervals)]
    acc = [math.dist(v1, v2)*2/(t1+t2)
           for v1, v2, t1, t2 in zip(velocities, velocities[1:], intervals, intervals[1:])]
    plans = [e for e in events if e["event"] == "plan"]
    valid = sum(bool(p["ok"]) for p in plans)
    latencies = [p["ms"] for p in plans]
    return dict(protocol=SPEC["protocol"], episode_id=str(task["episode_id"]), reason=reason,
                samples=len(trace), max_gap_s=gap, complete_sampling=gap <= SPEC["budget"]["max_gap_s"],
                sr=sr, osr=int(min(d) <= RADIUS), dts=d[-1],
                spl=sr*shortest/max(path, shortest), collision=int(collision),
                path_m=path, wall_s=trace[-1]["s"], start_inside=d[0] <= RADIUS,
                missed_stops=visits-sr, first_detection_s=next(
                    (e["s"] for e in events if e["event"] == "verified_target"), None),
                rms_acceleration_mps2=math.sqrt(mean(v*v for v in acc)) if acc and gap <= .4 else None,
                plans=len(plans), plan_sr=valid/len(plans) if plans else None,
                plan_mean_ms=mean(latencies) if latencies else None,
                replans=sum(e["event"] == "replan" for e in events),
                surveys=sum(e["event"] == "survey" for e in events), vlm_calls=calls.used,
                tokens=calls.tokens if calls.metered else None,
                cost_cny=getattr(calls, "cost_cny", None), resources=load_summary)


def aggregate(rows):
    if not rows:
        return {"n": 0}
    summary = {"n": len(rows)}
    for k in ("sr", "osr", "dts", "spl", "collision", "wall_s", "path_m",
              "missed_stops", "plan_sr", "plan_mean_ms", "replans", "first_detection_s",
              "rms_acceleration_mps2", "vlm_calls", "cost_cny"):
        values = [row[k] for row in rows if row.get(k) is not None]
        summary[k] = mean(values) if values else None
        summary[k+"_n"] = len(values)
    return summary


def bounded(row):
    """Secondary cap analysis. Keep failures and overruns in the denominator."""
    cap = SPEC["budget"]
    limits = {"path_m": cap["distance_m"], "wall_s": cap["wall_s"],
              "surveys": cap["surveys"], "vlm_calls": cap["calls"]}
    failures = [key for key, limit in limits.items() if not 0 <= row[key] <= limit]
    return dict(over_budget=failures, bounded_sr=0 if failures else row["sr"],
                bounded_spl=0. if failures else row["spl"])
