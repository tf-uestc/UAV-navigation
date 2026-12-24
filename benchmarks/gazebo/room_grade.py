"""Independent outcome grading. Reads the completed flight, RGB-D and Gazebo evidence only."""

import argparse
import json
import math
from pathlib import Path

from adapters.gazebo.room_world import dimensions, room_world
from navigation_core.storage import write_json


def load(path, default=None):
    return json.loads(path.read_text()) if path.exists() else default


def grade(folder, kind, seed, mirror, goal):
    run = folder / "run"
    flight = load(run / "flight.json", {})
    target_sign = (-1 if mirror else 1) * (-1 if goal == "table" else 1)
    layout = dimensions(seed)
    truth = (layout["target_x"], 1 + target_sign * layout["target_y"])
    steps = flight.get("steps", [])
    end = flight.get("end_world_xy")
    odom = flight.get("end_map_xy")
    offset = [end[i] - odom[i] for i in (0, 1)] if end and odom else None
    poses = []
    trace = run / "trace.jsonl"
    if trace.exists() and offset:
        with trace.open() as fp:
            for line in fp:
                _, label, msg = json.loads(line)
                if label == "odom":
                    pos = msg["position"]
                    poses.append((pos[0] + offset[0], pos[1] + offset[1], pos[2]))
    independent = load(folder / "truth-trajectory.json", {})
    if independent.get("rows"):
        poses = [p[1:] for p in independent["rows"]]
    # Sum horizontal motion on a 5 cm grid so stationary estimator noise is
    # not accumulated as path length at odometry rate.
    path = 0.0
    if poses:
        last = poses[0][:2]
        for p in poses[1:]:
            distance = math.dist(last, p[:2])
            if distance >= 0.05:
                path += distance
                last = p[:2]
    entered = [p for p in poses if p[0] > layout["entry"] + 0.15]
    room_sides = {1 if p[1] > 1 else -1 for p in entered}
    # Absence requires an actual camera survey with an unobstructed line
    # to the evaluation location, not just crossing the door threshold.
    walls = []
    for m in room_world(kind, seed, mirror, False).getroot().find("world").findall("model"):
        name = m.get("name")
        if not (name.startswith("entry_panel") or name in ("room_screen", "room_separator")):
            continue
        cx, cy = map(float, m.findtext("pose").split()[:2])
        dx, dy = map(float, m.findtext("link/visual/geometry/box/size").split()[:2])
        walls.append((cx, cy, dx / 2, dy / 2))
    inspected = False
    candidate_records = []
    all_views = True
    for step in steps:
        site = run / ("step-%02d" % step["index"])
        survey = load(site / "views.json", {})
        frames = survey.get("frames", [])
        bins = {round(f["pose"][3] / 0.2) for f in frames}
        all_views = all_views and len(frames) == 8 and len(bins) == 8
        if frames and offset:
            x = frames[0]["pose"][0] + offset[0]
            y = frames[0]["pose"][1] + offset[1]
            if x > layout["entry"] + 0.15 and (y - 1) * target_sign > 0:
                ray = [(x + (truth[0] - x) * i / 100, y + (truth[1] - y) * i / 100) for i in range(101)]
                if not any(
                    abs(a - cx) <= hx + 0.02 and abs(b - cy) <= hy + 0.02
                    for a, b in ray
                    for cx, cy, hx, hy in walls
                ):
                    inspected = True
        if step.get("choice"):
            opts = load(site / "choices.json", [])
            candidate_records.append(
                any(o == step["choice"] for o in opts) and (site / "decision.json").exists()
            )
    contacts = load(folder / "physics-contacts.json", {})
    observations = load(folder / "detections/observations.json", {}).get("rows", [])
    mission = flight.get("terminal_mission")
    exact = (
        any(
            o.get("result", {}).get("mission_id") == mission
            and o.get("result", {}).get("status") == "SUCCEEDED"
            and o.get("exact_frame")
            and o.get("exact_depth")
            for o in observations
        )
        if mission
        else False
    )
    surface_error = center_distance = object_error = None
    if flight.get("target_point") and offset:
        pt = flight["target_point"]
        world_pt = [pt[i] + offset[i] for i in (0, 1)]
        object_error = math.dist(world_pt, truth)
        center_distance = math.dist(end, truth)
        surface_error = abs(math.dist(flight["terminal_position"][:2], pt[:2]) - 2.4)
    n_api = sum(
        1
        for pattern in ("step-*/cloud-*.json", "step-*/verify-*.json", "step-*/reference-crop-*.json")
        for _ in run.glob(pattern)
    )
    # Detector records represent logical observations; include detector-level
    # network retries if the ROS detector logged them, otherwise label separately.
    n_api += len(list(run.glob("parse-*.json")))
    detects = len(observations)
    checks = dict(
        takeoff=flight.get("takeoff", [""])[0] == "DONE",
        observed=all_views and len(steps) >= 2,
        selected_from_map=bool(candidate_records) and all(candidate_records),
        no_collision=contacts.get("passed") is True and not contacts.get("iris_obstacle_contacts"),
        landed=bool(flight.get("grounded") and (folder / "ground.txt").exists()),
    )
    if kind == "absent":
        checks.update(
            no_false_success=not flight.get("found"),
            inspected_requested_room=inspected,
            explained_exit=flight.get("outcome")
            in ("no_reachable_unobserved_view", "view_budget_unconfirmed", "time_budget_unconfirmed"),
        )
    else:
        checks.update(
            found=bool(flight.get("found")),
            correct_room=target_sign in room_sides and inspected,
            target=object_error is not None and object_error <= 0.50,
            observed_range=surface_error is not None and surface_error <= 0.12,
            truth_range=center_distance is not None and abs(center_distance - 2.4) <= 0.5,
            exact_rgbd=exact,
            hold=flight.get("hold_max_drift", 99) < 0.20,
        )
    if (folder / "case.json").exists():
        checks["independent_path"] = len(independent.get("rows", [])) >= 25
    api_calls = len(independent.get("detector_calls", [])) if independent else None
    report = dict(
        attempt=folder.name,
        kind=kind,
        seed=seed,
        mirror=mirror,
        goal=goal,
        arm=flight.get("arm"),
        checks=checks,
        passed=all(checks.values()),
        outcome=flight.get("outcome", "setup_failed"),
        failure=flight.get("failure") or flight.get("landing_error"),
        first_entry_correct=((entered[0][1] - 1) * target_sign > 0 if entered else None),
        rooms_reached=sorted(room_sides),
        survey_with_clear_sightline=inspected,
        observation_sites=len(steps),
        path_m=round(path, 2),
        seconds=flight.get("elapsed_s"),
        search_api_attempts=n_api,
        detector_api_attempts=api_calls,
        api_attempts=(n_api + api_calls if api_calls is not None else None),
        detector_observations=detects,
        object_error_m=object_error,
        true_distance_m=center_distance,
        standoff_error_m=surface_error,
    )
    write_json(folder / "independent-grade.json", report)
    return report


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("folder", type=Path)
    p.add_argument("--kind", choices=("single", "dual", "absent"), required=True)
    p.add_argument("--seed", type=int, required=True)
    p.add_argument("--mirror", action="store_true")
    p.add_argument("--goal", choices=("single", "shelf", "table"), required=True)
    args = p.parse_args()
    report = grade(args.folder, args.kind, args.seed, args.mirror, args.goal)
    print(json.dumps(report))
    raise SystemExit(0 if report["passed"] else 1)
