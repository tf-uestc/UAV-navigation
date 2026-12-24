"""Scorer only. The navigation policy never sees these inputs."""

import csv
import json
import math
from statistics import mean

from navigation_core.settings import load
from .dataset import distance_to_goal

SPEC = load("uav_on")
ACTIONS = SPEC["actions"]
MAX_ACTIONS = SPEC["max_actions"]
THRESHOLD = SPEC["threshold_m"]


def evaluate(task, trace, reason, max_actions=MAX_ACTIONS):
    """Mirror env_uav.makeActions and EvalBatchState for fixed-step valset tasks."""
    if not 1 <= max_actions <= MAX_ACTIONS:
        raise ValueError("invalid action limit")
    abstain = reason in ("call_limit", "no_site", "schema_failure")
    if not (0 if abstain else 1) <= len(trace) - 1 <= max_actions or trace[0]["action"] is not None:
        raise ValueError("invalid action count")
    if any(t["collision"] or t["action"] == "stop" for t in trace[:-1]):
        raise ValueError("trajectory continues after termination")
    end = trace[-1]
    expected = (
        "collision"
        if end["collision"]
        else "stop"
        if end["action"] == "stop"
        else "step_limit"
        if len(trace) == max_actions + 1
        else None
    )
    if (expected is None and not abstain) or (expected is not None and reason != expected):
        raise ValueError("incomplete trajectory")
    d = [distance_to_goal(t["ned"], task["pose"]) for t in trace]
    travel = 0.0
    logs = []
    for i, step in enumerate(trace):
        if i:
            travel += math.dist(trace[i - 1]["ned"], step["ned"])
        logs.append(
            dict(
                frame=i,
                action=step["action"],
                steps_size=ACTIONS.get(step["action"], 0),
                move_distance=round(travel, 2),
                distance_to_end=round(d[i], 2),
                is_collision=step["collision"],
                sensors=dict(state=dict(position=step["ned"], yaw=step["yaw"])),
            )
        )
    # Upstream clears oracle on collision, then runs its last-frame check.
    success = reason == "stop" and d[-1] <= THRESHOLD
    oracle = (
        success
        or (reason != "collision" and min(d[1:], default=math.inf) < THRESHOLD)
        or (len(trace) - 1 == MAX_ACTIONS and d[-1] <= THRESHOLD)
    )
    path = logs[-1]["move_distance"]
    shortest = task["info"]["geodesic_distance"]
    if not math.isfinite(shortest) or shortest <= 0:
        raise ValueError("invalid geodesic_distance")
    spl = shortest / max(path, shortest) if success and path > 0 else 0.0
    row = dict(
        episode_id=str(task["episode_id"]),
        reason=reason,
        sr=int(success),
        osr=int(oracle),
        dts=logs[-1]["distance_to_end"],
        spl=spl,
        path_m=path,
        start_m=round(d[0], 4),
        start_inside=d[0] <= THRESHOLD,
        collision=int(reason == "collision"),
        steps=len(trace) - 1,
        turns=sum(t["action"] in ("rotl", "rotr") for t in trace),
    )
    return row, logs


def export(directory, scene, task, row, logs):
    prefix = "success_" if row["sr"] else "oracle_" if row["osr"] else ""
    dest = directory / scene / (prefix + scene + ".json") / ("task_" + row["episode_id"])
    (dest / "log").mkdir(parents=True, exist_ok=True)
    (dest / "object_description.json").write_text(json.dumps(task), encoding="utf-8")
    (dest / "log/trajectory.jsonl").write_text("".join(json.dumps(t) + "\n" for t in logs), encoding="utf-8")


def summarize(rows):
    if not rows:
        return {"count": 0}
    return dict(
        count=len(rows),
        **{
            k: mean(r[k] for r in rows)
            for k in (
                "sr",
                "osr",
                "dts",
                "spl",
                "path_m",
                "collision",
                "steps",
                "turns",
                "elapsed_s",
                "vlm_calls",
            )
        },
    )


def report(root, manifest):
    rows = []
    for key in manifest["episodes"]:
        done = root / "episodes" / key / "result.json"
        if done.exists():
            rows.append(json.loads(done.read_bytes()))
    if rows:
        with (root / "trials.csv").open("w", newline="", encoding="utf-8") as f:
            out = csv.DictWriter(f, fieldnames=list(rows[0]))
            out.writeheader()
            out.writerows(rows)
    summary = dict(
        scene=manifest["scene"],
        policy=manifest["policy"],
        mode=manifest["mode"],
        planned=len(manifest["episodes"]),
        pending=len(manifest["episodes"]) - len(rows),
        all=summarize(rows),
        start_inside=summarize([r for r in rows if r["start_inside"]]),
        start_outside=summarize([r for r in rows if not r["start_inside"]]),
    )
    (root / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    return summary
