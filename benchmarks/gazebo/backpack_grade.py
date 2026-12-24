"""Independent, post-flight evaluation of the table/floor backpack task."""

import json
import math

import cv2
import numpy as np

from benchmarks.gazebo.backpack_visibility import classify, read
from adapters.gazebo import scene_specs


def optional(path, default):
    return read(path) if path.is_file() else default


def terminal_evidence(root, row, offset, world):
    result = row["result"]
    if (
        not row.get("exact_frame")
        or not row.get("exact_depth")
        or not row.get("camera_geometry")
        or not result.get("point")
        or result["capture_stamp"] < row["request"]["capture_after"]
    ):
        return None
    rgb = cv2.imread(str(root / row["exact_frame"]))
    depth_file = root / row["exact_depth"]
    if rgb is None or not depth_file.exists():
        return None
    depth = np.load(str(depth_file))["depth"]
    geom = row["camera_geometry"]
    k = geom["K"]
    hsv = cv2.cvtColor(rgb, cv2.COLOR_BGR2HSV)
    red = ((hsv[:, :, 0] < 11) | (hsv[:, :, 0] >= 170)) & (hsv[:, :, 1] > 85) & (hsv[:, :, 2] > 45)
    rr, cc = np.nonzero(red & np.isfinite(depth))
    d = depth[rr, cc]
    optical = np.array([(cc - k[2]) * d / k[0], (rr - k[5]) * d / k[4], d, np.ones(len(d))])
    mapped = (np.array(geom["map_from_optical"]) @ optical)[:3].T
    target = np.array(world["red"]) - [offset[0], offset[1], 0]
    within = (np.linalg.norm(mapped - np.array(result["point"]), axis=1) < 0.24) & (
        np.linalg.norm(mapped - target, axis=1) < 0.40
    )
    return dict(
        frame=row["exact_frame"],
        depth=row["exact_depth"],
        stamp=result["capture_stamp"],
        supporting_red_pixels=int(within.sum()),
        passed=int(within.sum()) >= 12,
    )


def judgment_history(run, offset, world):
    seq = []
    batches = sorted(
        (p.parent for p in run.glob("step-*/views.json")),
        key=lambda p: read(p / "views.json")["frames"][0]["stamp"],
    )
    for number, site in enumerate(batches, 1):
        views = read(site / "views.json")
        proposals = []
        for receipt in sorted(site.glob("cloud-*.json")):
            try:
                val = json.loads(read(receipt)["reply"])
                if isinstance(val, list):
                    val = val[0]
                if "target" in val:
                    proposals.append(("proposal", val["target"]))
                    break
            except (KeyError, ValueError, TypeError, IndexError):
                continue
        recognition = optional(site / "recognition.json", {})
        if recognition:
            proposals.append(("verification", recognition["response"].get("target")))
        for role, box in proposals:
            seq.append(
                dict(
                    batch=number,
                    stage=role,
                    folder=site.name,
                    label=classify(site, views, box, offset, world),
                    box=box,
                )
            )
    return batches, seq


def score(folder, policy, condition, layout, seed, exitcode, scene="two_room_backpacks"):
    run = folder / "run"
    flight = optional(run / "flight.json", {})
    contact = optional(folder / "physics-contacts.json", {})
    trajectory = optional(folder / "truth-trajectory.json", {}).get("rows", [])
    observations = optional(folder / "detections/observations.json", {}).get("rows", [])
    world = scene_specs.geometry(scene, seed, layout == "right", condition)
    end, odom = flight.get("end_world_xy"), flight.get("end_map_xy")
    offset = [end[i] - odom[i] for i in (0, 1)] if end and odom else None
    batches, history = judgment_history(run, offset, world)
    first = history[0]["label"] if history else "uncertain"
    recovery = (
        next((p["batch"] - history[0]["batch"] for p in history if p["label"] == "red"), None)
        if history
        else None
    )
    point = flight.get("target_point")
    xyz = [point[0] + offset[0], point[1] + offset[1], point[2]] if point and offset else None
    error = round(math.dist(xyz, world["red"]), 3) if xyz else None
    doors = world.get("doors") or []
    if doors:
        _, value, center, width = doors[0]
        crossed = False
        for p, q in zip(trajectory, trajectory[1:]):
            if p[1] <= value < q[1]:
                u = (value - p[1]) / (q[1] - p[1])
                y = p[2] + u * (q[2] - p[2])
                crossed |= abs(y - center) < width / 2
        entered = bool(crossed and any(p[1] > value + 0.15 for p in trajectory))
    else:
        entered = bool(trajectory and any(p[1] > world["entry_x"] for p in trajectory))
    path_length = (
        round(sum(math.dist(p[1:4], q[1:4]) for p, q in zip(trajectory, trajectory[1:])), 3)
        if trajectory
        else None
    )
    mission = flight.get("terminal_mission")
    terminal = [
        r
        for r in observations
        if mission
        and r.get("result", {}).get("mission_id") == mission
        and r["result"].get("status") == "SUCCEEDED"
        and r["result"].get("point")
    ]
    evidence = (
        terminal_evidence(folder / "detections", terminal[-1], offset, world) if terminal and offset else None
    )
    grounded = bool(
        flight.get("grounded")
        and (folder / "ground.txt").is_file()
        and trajectory
        and trajectory[-1][3] < 0.4
    )
    clear = contact.get("passed") is True and not contact.get("iris_obstacle_contacts")
    ledger = folder / "provider.jsonl"
    calls = [json.loads(s) for s in ledger.read_text().splitlines()] if ledger.exists() else []
    starts = [p for p in calls if p["event"] == "start"]
    checks = dict(
        found=flight.get("found") is True,
        entered=entered or scene == "blind_corner_backpacks",
        location=error is not None and error <= 0.50,
        supported=bool(evidence and evidence["passed"]),
        landed=grounded,
        no_collision=clear,
    )
    outcome = flight.get("outcome", "")
    failure = str(flight.get("failure", ""))
    infra = []
    limited = exitcode == 124 or any(r["event"] == "limit" for r in calls)
    need_event = scene == "two_room_backpacks" and condition == "change"
    if (
        not trajectory
        or not contact.get("positive_control_contacts")
        or not flight
        or (need_event and not (folder / "scene-event.json").exists())
    ):
        infra.append("missing simulator evidence")
    if flight.get("found") and (not evidence or not offset):
        infra.append("missing terminal recorder evidence")
    if outcome == "error" and not limited:
        finishes = [r for r in calls if r["event"] == "finish"]
        if finishes and (finishes[-1].get("error") or finishes[-1].get("http", 200) >= 400):
            infra.append("provider unavailable")
        elif not any(
            x in failure
            for x in (
                "verification unavailable",
                "interpretation unavailable",
                "unknown site",
                "grounding",
                "observation unavailable",
                "bounded cloud retries exhausted",
            )
        ):
            infra.append("execution error: " + failure)
    if not starts and not limited:
        infra.append("no provider requests")
    success = all(checks.values()) and not limited
    status = "infrastructure" if infra else "passed" if success else "task_failed"
    row = dict(
        policy=policy,
        condition=condition,
        layout=layout,
        seed=seed,
        scene=scene,
        status=status,
        success=success if not infra else None,
        first_judgment=first,
        final_world_xyz=json.dumps(xyz) if xyz else None,
        target_error_m=error,
        entered=entered,
        landed=grounded,
        no_collision=clear,
        elapsed_s=flight.get("elapsed_s"),
        path_length_m=path_length,
        observation_batches=len(batches),
        terminal_observations=len(observations),
        batches_until_first_red=recovery,
        vlm_calls=len(starts),
        reason=" | ".join(infra) if infra else ("budget" if limited else outcome),
        evidence_path=str(folder),
    )
    return dict(
        row=row,
        checks=checks,
        judgments=history,
        terminal_evidence=evidence,
        first_verification=next((p["label"] for p in history if p["stage"] == "verification"), None),
    )
