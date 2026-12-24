"""Run the warehouse search experiment with the existing Gazebo-only SITL acceptance stack."""

import argparse
import json
import math
import os
import time
from pathlib import Path
from types import SimpleNamespace

import cv2
import rospy
from gazebo_msgs.srv import GetWorldProperties, GetModelState
from benchmarks.gazebo.evaluator import score_warehouse
from navigation_core.perception.ranking import INSTRUCTION, run
from adapters.gazebo.sensors import LiveSearch, Trial, decode
from navigation_core.interfaces import Action, Task
from navigation_core.exploration.frontiers import candidates
from navigation_core.policies.verification import ObservationPolicy


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out", type=Path)
    ap.add_argument("--mode", choices=("eight", "map", "memory", "memory-map", "geometry"), default="map")
    ap.add_argument("--target", default=INSTRUCTION)
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    rospy.init_node("phase2_sitl_search_trial", anonymous=True)
    if not rospy.get_param("/use_sim_time", False):
        raise RuntimeError("simulation required")
    world = rospy.ServiceProxy("/gazebo/get_world_properties", GetWorldProperties)()
    if not {"iris_depth_camera", "divider", "shelf", "table"} <= set(world.model_names):
        raise RuntimeError("warehouse Gazebo simulation required")
    trial = Trial(SimpleNamespace(mock=False, live=True, target=Task(args.target).instruction, yaw=None))
    trial.initial()
    live = LiveSearch(trial, args.out)
    summary = dict(target=args.target, mode=args.mode, passed=False)

    def flush():
        (args.out / "flight.json").write_text(json.dumps(summary, indent=2))

    try:
        # The executor requires two fresh ground reports after the last motion.
        # Initial ROS readiness alone can precede the second report.
        stable_since = None
        last_ground = 0.0
        consecutive = 0
        deadline = time.monotonic() + 45.0
        while time.monotonic() < deadline:
            v = trial.odom.twist.twist.linear
            if math.hypot(v.x, v.y, v.z) < 0.13 and trial.landed.landed_state == 1 and not trial.state.armed:
                if stable_since is None:
                    stable_since = time.monotonic()
                stamp = trial.landed.header.stamp.to_sec()
                if stamp > last_ground:
                    last_ground = stamp
                    consecutive += 1
                if consecutive >= 3 and time.monotonic() - stable_since >= 3.2:
                    break
            else:
                stable_since = None
                consecutive = 0
            time.sleep(0.05)
        else:
            raise TimeoutError("fresh stationary ground reports did not arrive")
        p, _ = decode(trial.odom.pose.pose)
        take = trial.new("phase2-takeoff", takeoff=True, waypoint=(p[0], p[1], 1.6))
        phase = trial.wait_phase(take, ("DONE", "FAILED"), 65)
        if phase["phase"] != "DONE":
            raise RuntimeError("takeoff: " + str(phase.get("reason")))
        live.survey()
        options, canvas = candidates(args.out)
        if len(options) < 2:
            raise RuntimeError("insufficient distinct reachable candidates")
        (args.out / "choices.json").write_text(json.dumps(options, indent=2))
        cv2.imwrite(str(args.out / "map.png"), canvas)
        if args.mode == "geometry":
            pick = options[0]
        else:
            if args.mode.startswith("memory") or args.mode == "map":
                from navigation_core.perception.landmarks import extract

                extract(args.out, args.target)
            record = run(args.out, args.mode, args.out / "live-rank.json", args.target, 19)
            if "parsed" not in record:
                raise RuntimeError("rank failed: " + str(record.get("failure")))
            pick = next(o for o in options if o["id"] == record["parsed"]["site"])
        summary["picked"] = pick
        flush()
        # Turn toward the selected route so the existing EGO depth map can refresh.
        here, _ = decode(trial.odom.pose.pose)
        live.turn(math.atan2(pick["y"] - here[1], pick["x"] - here[0]))
        move = live.dispatch(Action("visit", xy=(pick["x"], pick["y"])), "phase2-observe")
        phase = trial.wait_phase(move, ("DONE", "FAILED"), 145)
        summary["move"] = [phase["phase"], phase.get("reason")]
        if phase["phase"] != "DONE":
            raise RuntimeError("observation move: " + str(phase.get("reason")))
        live.turn(pick["yaw"])
        # Preserve relation words as context, but restrict the returned geometry to the referent.
        trial.args.target = (
            args.target
            + " Box only the requested object itself. Use the landmark only to choose between instances. "
            "Exclude landmark surfaces, wall and shadows. Return not found if identity is uncertain."
        )
        summary["grounding_instruction"] = trial.args.target
        # Verify the selected object independently at the reached viewpoint.
        from navigation_core.perception.verifier import check

        association = args.out / "instance-check"
        association.mkdir()
        live.out = association
        live.survey()
        _, local_map = candidates(association)
        cv2.imwrite(str(association / "map.png"), local_map)
        views = json.loads((association / "views.json").read_text())
        if os.environ.get("PHASE2_POLICY"):
            sensor_marks = args.out / "landmarks.json"
            marks = json.loads(sensor_marks.read_text()) if sensor_marks.exists() else []
            subject = ObservationPolicy(os.environ["PHASE2_POLICY"], live).verify(
                association, views, args.target, exact_relation=True, landmarks=marks
            )
        else:
            subject = check(association, views, args.target, exact_relation=True)
        if subject is None:
            raise RuntimeError("requested instance not confirmed at observation site")
        live.turn(subject["yaw"])
        mission = trial.new("phase2-find")
        phase = trial.wait_phase(mission, ("DONE", "FAILED"), 280)
        if phase.get("reason") == "observation_too_close":
            # The ray hits the front surface, so even a well-chosen observation
            # site can fall inside the stopping radius. Preserve the original
            # failure, back off using measured coordinates and re-observe.
            recent = [
                d
                for _, lab, d in trial.trace
                if lab == "detect_result"
                and d.get("mission_id") == mission
                and d.get("status") == "SUCCEEDED"
            ]
            if recent:
                pos, _ = decode(trial.odom.pose.pose)
                point = recent[-1]["point"]
                dx, dy = pos[0] - point[0], pos[1] - point[1]
                norm = math.hypot(dx, dy)
                if 0.5 < norm < 2.4:
                    retreat = min(1.0, max(0.4, 2.9 - norm))
                    heading = math.atan2(-dy, -dx)
                    newpos = (pos[0] + dx * retreat / norm, pos[1] + dy * retreat / norm, 1.6)
                    summary["first_visual"] = [mission, phase["phase"], phase.get("reason")]
                    summary["backoff"] = {"measured_range": norm, "distance": retreat, "waypoint": newpos}
                    flush()
                    move = trial.new("phase2-backoff", waypoint=newpos)
                    moved = trial.wait_phase(move, ("DONE", "FAILED"), 90)
                    if moved["phase"] != "DONE":
                        raise RuntimeError("backoff: " + str(moved.get("reason")))
                    live.turn(heading)
                    mission = trial.new("phase2-reobserve")
                    phase = trial.wait_phase(mission, ("DONE", "FAILED"), 200)
        if phase["phase"] == "DONE":
            estimate = next(
                (
                    d["point"]
                    for _, lab, d in reversed(trial.trace)
                    if lab == "detect_result"
                    and d.get("mission_id") == mission
                    and d.get("status") == "SUCCEEDED"
                    and d.get("point")
                ),
                None,
            )
            if estimate is None or math.dist(estimate[:2], (subject["x"], subject["y"])) > 0.65:
                raise RuntimeError("terminal object differs from verified instance")
        summary["visual"] = [phase["phase"], phase.get("reason")]
        # Evaluation data are read only after the navigation policy terminates.
        truth = rospy.ServiceProxy("/gazebo/get_model_state", GetModelState)

        def point(model):
            r = truth(model, "world")
            if not r.success:
                raise RuntimeError("missing evaluation object")
            return (r.pose.position.x, r.pose.position.y)

        score_warehouse(summary, point, trial.trace, mission, phase, lambda: decode(trial.odom.pose.pose)[0])
    except Exception as exc:
        summary["failure"] = str(exc)
    finally:
        try:
            trial.stop_and_land()
            summary["grounded"] = bool(
                trial.landed and trial.landed.landed_state == 1 and not trial.state.armed
            )
        except Exception as exc:
            summary["landing_failure"] = str(exc)
        summary["passed"] = bool(summary.get("found") and summary.get("grounded"))
        flush()
        with (args.out / "trace.jsonl").open("w") as f:
            for t, k, v in trial.trace:
                if k in (
                    "mission",
                    "flight",
                    "flight_command",
                    "plan_result",
                    "detect_result",
                    "extended_state",
                    "fcu",
                ):
                    f.write(json.dumps([t, k, v]) + "\n")
    print(json.dumps(summary), flush=True)
    return 0 if summary["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
