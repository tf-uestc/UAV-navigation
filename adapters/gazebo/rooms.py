"""One Gazebo-only instruction, continuous exploration, target verification and landing."""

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

from adapters.gazebo.sensors import RoomCamera, Trial, decode
from navigation_core.interfaces import Action, Task
from navigation_core.exploration.frontiers import candidates
from navigation_core.policies.verification import ObservationPolicy
from navigation_core.exploration.branches import restore_branches
from navigation_core.exploration.routes import KnownRoutes
from navigation_core.memory.semantic import merge
from navigation_core.perception.proposal import observe
from navigation_core.storage import write_json


def ready(t):
    start = None
    last_stamp = None
    count = 0
    deadline = time.monotonic() + 45
    while time.monotonic() < deadline:
        v = t.odom.twist.twist.linear
        if t.landed.landed_state == 1 and not t.state.armed and math.hypot(v.x, v.y, v.z) < 0.13:
            stamp = t.landed.header.stamp.to_sec()
            if stamp != last_stamp:
                count += 1
                last_stamp = stamp
            if start is None:
                start = time.monotonic()
            if count >= 3 and time.monotonic() - start >= 3.2:
                return
        else:
            start = None
            count = 0
        time.sleep(0.05)
    raise RuntimeError("fresh stationary ground feedback unavailable")


class Search:
    def __init__(self, args):
        self.args = args
        self.t = Trial(SimpleNamespace(mock=False, live=True, target=Task(args.target).instruction, yaw=None))
        self.t.initial()
        self.live = RoomCamera(self.t, args.out)
        self.verifier = None
        if os.environ.get("PHASE2_POLICY"):
            self.verifier = ObservationPolicy(os.environ["PHASE2_POLICY"], self.live)
        self.fence = rospy.get_param("/uav/segment_config/fence")
        self.log = dict(
            instruction=args.target,
            arm=os.environ.get("PHASE2_POLICY", args.mode),
            search_mode=args.mode,
            limit=args.steps,
            steps=[],
            stage="ground",
            found=False,
        )
        self.memory = []
        self.visited = []
        self.history = []
        self.excluded = []
        self.branches = []
        self.reviewed = []
        self.started = time.monotonic()
        self.adaptive = None
        variant = os.environ.get("UAV_SIM_VARIANT", "B0")
        if variant != "B0":
            from navigation_core.exploration.adaptive import Adaptive
            if self.log["arm"] != "A" or variant not in ("B1", "B2", "B3", "B7", "B8"):
                raise ValueError("unsupported simulation navigation variant")
            self.adaptive = Adaptive(variant, "continuous")
            self.log["variant"] = variant

    def save(self):
        self.log["elapsed_s"] = round(time.monotonic() - self.started, 2)
        write_json(self.args.out / "flight.json", self.log)

    def pos(self):
        return decode(self.t.odom.pose.pose)[0]

    def move(self, name, xy):
        p = self.pos()
        if math.dist(p[:2], xy) < 0.22:
            return "DONE", "already_at_site"
        self.live.turn(math.atan2(xy[1] - p[1], xy[0] - p[0]))
        time.sleep(0.5)
        mission = self.live.dispatch(Action("visit", xy=(xy[0], xy[1])), name)
        result = self.t.wait_phase(mission, ("DONE", "FAILED"), 120)
        return result["phase"], result.get("reason")

    def confirm(self, target, row):
        self.live.turn(target["yaw"])
        self.t.args.target = (
            self.args.target + " Return a tight box around the requested object itself. Use landmarks "
            "for identity only. If the requested instance cannot be identified, return not found."
        )
        if self.verifier:
            self.t.args.target = self.args.target
        mission = self.t.new("room-ground")
        result = self.t.wait_phase(mission, ("DONE", "FAILED"), 260)
        row.setdefault("confirmations", []).append([mission, result["phase"], result.get("reason")])
        self.save()
        verified_xy = (target["x"], target["y"])
        recovery_reasons = ("observation_too_close", "initial_target_unconfirmed", "target_jump")
        if result.get("reason") in recovery_reasons:
            # A discordant terminal detection may belong to a distractor. Use the
            # independently identified panorama point only to select a new view.
            attempted = []
            anchor = verified_xy
            for _ in range(2):
                if result.get("reason") not in recovery_reasons:
                    break
                # A consistent fresh terminal depth is the surface used for the
                # final range test. Never pivot to a different detected object.
                current = [
                    d["point"]
                    for _, kind, d in self.t.trace
                    if kind == "detect_result"
                    and d.get("mission_id") == mission
                    and d.get("status") == "SUCCEEDED"
                    and d.get("point")
                ]
                if current and math.dist(current[-1][:2], verified_xy) <= 0.65:
                    anchor = current[-1][:2]
                routes = KnownRoutes(self.live.out, self.pos())
                candidates = routes.standoffs(anchor)
                row.setdefault("standoff_surveys", []).append(candidates)
                if not attempted:
                    row["standoff_candidates"] = candidates
                candidate = next(
                    (c for c in candidates if all(math.dist(c["xy"], xy) >= 0.48 for xy in attempted)), None
                )
                if candidate is None:
                    if not attempted and result.get("reason") in (
                        "initial_target_unconfirmed",
                        "target_jump",
                    ):
                        # Reacquire a conflicting depth only from a freshly settled view.
                        # The original verified point remains the identity gate on completion.
                        pos = self.pos()
                        self.live.turn(math.atan2(verified_xy[1] - pos[1], verified_xy[0] - pos[0]))
                        mission = self.t.new("room-reacquire")
                        result = self.t.wait_phase(mission, ("DONE", "FAILED"), 230)
                        row["confirmations"].append([mission, result["phase"], result.get("reason")])
                    break
                attempted.append(candidate["xy"])
                legs = []
                row.setdefault("standoff_attempts", []).append(legs)
                for xy in candidate["route"]:
                    phase, reason = self.move("room-backoff", xy)
                    legs.append([xy, phase, reason])
                    self.save()
                    if phase != "DONE":
                        break
                if not legs or legs[-1][1] != "DONE":
                    continue
                pos = self.pos()
                self.live.turn(math.atan2(anchor[1] - pos[1], anchor[0] - pos[0]))
                mission = self.t.new("room-reobserve")
                result = self.t.wait_phase(mission, ("DONE", "FAILED"), 230)
                row["confirmations"].append([mission, result["phase"], result.get("reason")])
        self.save()
        if result["phase"] != "DONE" or result.get("reason") != "observation_standoff_reached":
            return False
        observations = [
            d
            for _, kind, d in self.t.trace
            if kind == "detect_result"
            and d.get("mission_id") == mission
            and d.get("status") == "SUCCEEDED"
            and d.get("point")
        ]
        if not observations:
            raise RuntimeError("completed mission without fresh target localization")
        if math.dist(observations[-1]["point"][:2], verified_xy) > 0.65:
            row["terminal_identity"] = "different_from_verified_subject"
            return False
        pos = self.pos()
        self.log.update(
            target_point=observations[-1]["point"],
            terminal_position=pos,
            terminal_mission=mission,
            stage="hold",
        )
        self.save()
        poses = []
        until = time.monotonic() + 4.0
        while time.monotonic() < until:
            poses.append(self.pos()[:2])
            time.sleep(0.1)
        self.log["hold_max_drift"] = max(math.dist(q, pos[:2]) for q in poses)
        return True

    def search(self):
        ready(self.t)
        p = self.pos()
        self.log["stage"] = "takeoff"
        self.save()
        mission = self.t.new("room-takeoff", takeoff=True, waypoint=(p[0], p[1], 1.6))
        take = self.t.wait_phase(mission, ("DONE", "FAILED"), 65)
        self.log["takeoff"] = [take["phase"], take.get("reason")]
        if take["phase"] != "DONE":
            raise RuntimeError("takeoff: " + str(take.get("reason")))
        for index in range(self.args.steps):
            if time.monotonic() - self.started > self.args.seconds:
                self.log["outcome"] = "time_budget_unconfirmed"
                return
            folder = self.args.out / ("step-%02d" % index)
            folder.mkdir()
            row = dict(index=index, position=self.pos(), t=round(time.monotonic() - self.started, 2))
            self.log["steps"].append(row)
            self.log["stage"] = "observe"
            self.save()
            self.live.out = folder
            self.live.survey()
            self.visited.append(self.pos()[:2])
            options, canvas = candidates(
                folder, self.history, self.visited, self.fence, excluded=self.excluded
            )
            if not options:
                options = restore_branches(
                    folder, canvas, self.pos, self.branches, self.visited, self.excluded
                )
                if options:
                    row["option_source"] = "previously_observed_branch"
            cv2.imwrite(str(folder / "map.png"), canvas)
            write_json(folder / "choices.json", options)
            self.log["stage"] = "interpret"
            self.save()
            try:
                decision, target, landmarks = observe(
                    folder, self.args.target, options, self.memory, self.args.mode, self.verifier
                )
            except RuntimeError as exc:
                from navigation_core.exploration.adaptive import allow_recovery, abstention
                if (not self.adaptive or "repair" not in self.adaptive.features
                        or not allow_recovery(folder, exc)):
                    raise
                decision, target, landmarks = abstention()
            write_json(folder / "decision.json", dict(decision=decision, target=target, landmarks=landmarks))
            merge(self.memory, landmarks, index)
            write_json(folder / "memory.json", self.memory)
            row["target_observed"] = target is not None
            row["reason"] = decision.get("reason")
            self.history.append(folder)
            if target:
                if self.adaptive:
                    write_json(folder / "adaptive.json",
                               dict(variant=self.adaptive.name, events=[], candidates=[],
                                    action=dict(kind="confirm", reason="continuous_terminal_controller")))
                self.log["stage"] = "confirm"
                self.save()
                if self.confirm(target, row):
                    self.log.update(found=True, outcome="target_confirmed")
                    return
            if self.adaptive:
                from navigation_core.interfaces import Observation
                from navigation_core.exploration.scoring import supported_grid
                observation = Observation.load(folder)
                origin = list(self.visited[-1]) + observation.frames[0].pose.values()[2:]
                if math.dist(origin[:2], self.pos()[:2]) > .25:
                    row["adaptive"] = "resurvey_after_motion"
                    continue
                grid = supported_grid(folder, origin, (), False)
                result = self.adaptive.plan(origin, grid, options, decision, None, self.memory,
                                            self.args.steps-index, None, excluded=self.excluded)
                chosen = result["action"]
                row["adaptive"] = chosen
                write_json(folder / "adaptive.json", result)
                if chosen["kind"] == "visit":
                    decision = dict(decision)
                    decision["site"] = chosen["site"]
                    if not any(o["id"]==chosen["site"] for o in options):
                        xy = chosen["route"][-1]
                        options.append(dict(id=chosen["site"], route=chosen["route"], x=xy[0], y=xy[1],
                                            path_m=math.dist(origin[:2], xy), gain=0))
                elif options or decision.get("rejected"):
                    self.log["outcome"] = "no_reachable_unobserved_view"
                    return
            if not options:
                judged = self.verifier.previous if self.verifier and self.verifier.previous else folder
                identity = json.loads((judged / "identity.json").read_text())
                subject = identity.get("subject")
                if subject and identity["verdict"] not in ("matched", "appearance_conflict"):
                    xy = [subject["x"], subject["y"]]
                    if not any(math.dist(xy, p) < 0.85 for p in self.reviewed):
                        self.reviewed.append(xy)
                        poses = KnownRoutes(folder, self.pos()).standoffs(xy)
                        if poses:
                            row["identity_review"] = poses[0]
                            moved = True
                            for point in poses[0]["route"]:
                                phase, reason = self.move("room-inspect", point)
                                if phase != "DONE":
                                    moved = False
                                    break
                            if moved:
                                continue
                self.log["outcome"] = (
                    "target_confirmation_failed"
                    if target
                    and row.get("confirmations", [[None, None, None]])[-1][2] != "observation_too_close"
                    else "observed_target_no_safe_standoff"
                    if target
                    else "no_reachable_unobserved_view"
                )
                return
            option = next((c for c in options if c["id"] == decision.get("site")), None)
            if option is None:
                if not target:
                    raise RuntimeError("no accepted choice")
                option = options[0]
                row["fallback"] = "visual_confirmation_failed_geometry_choice"
            if index == 0 and self.args.test_first_site:
                injected = next((o for o in options if o["id"] == self.args.test_first_site), None)
                if self.args.test_first_site in ("low-y", "high-y") and len(options) >= 2:
                    ordered = sorted(options, key=lambda o: o["y"])
                    injected = ordered[0 if self.args.test_first_site == "low-y" else -1]
                if self.args.test_first_site in ("low-y-forward", "high-y-forward"):
                    # In this diagnostic fixture the adjacent rooms lie east of launch.
                    # Choose a currently reachable forward site on the requested side;
                    # letters and the nearest lateral site change with each RGB-D survey.
                    origin_x, origin_y = self.visited[0][:2]
                    side = -1 if self.args.test_first_site == "low-y-forward" else 1
                    forward = [
                        o for o in options if o["x"] > origin_x + 1.6 and (o["y"] - origin_y) * side > 0.35
                    ]
                    injected = max(forward, key=lambda o: o["x"], default=None)
                if not injected:
                    raise RuntimeError("requested diagnostic candidate unavailable")
                row["test_override"] = [option["id"], injected["id"]]
                option = injected
            self.branches.extend(o for o in options if o["id"] != option["id"])
            row["choice"] = option
            self.log["stage"] = "transit"
            self.save()
            row["transit"] = []
            for xy in option["route"]:
                phase, reason = self.move("room-explore", xy)
                row["transit"].append([xy, phase, reason, self.pos()])
                self.save()
                if phase != "DONE":
                    self.excluded.append([option["x"], option["y"]])
                    break
        self.log["outcome"] = "view_budget_unconfirmed"

    def finish(self):
        # Evaluator-only Gazebo query after the policy has terminated. Object
        # coordinates are evaluated from the fixture by a separate program.
        gt = rospy.ServiceProxy("/gazebo/get_model_state", GetModelState)("iris_depth_camera", "world")
        if gt.success:
            self.log["end_world_xy"] = [gt.pose.position.x, gt.pose.position.y]
            self.log["end_map_xy"] = self.pos()[:2]
        self.t.stop_and_land()
        self.log["grounded"] = self.t.landed.landed_state == 1 and not self.t.state.armed

    def run(self):
        try:
            self.search()
        except Exception as exc:
            self.log.update(failure=repr(exc), outcome="error")
        finally:
            try:
                self.finish()
            except Exception as exc:
                self.log["landing_error"] = repr(exc)
            self.save()
            with (self.args.out / "trace.jsonl").open("w") as f:
                for stamp, kind, data in self.t.trace:
                    if kind in {
                        "mission",
                        "flight",
                        "flight_command",
                        "plan_result",
                        "detect_result",
                        "odom",
                        "room_turn",
                        "fcu",
                        "extended_state",
                    }:
                        f.write(json.dumps([stamp, kind, data]) + "\n")
        print(json.dumps({k: v for k, v in self.log.items() if k != "steps"}), flush=True)
        return self.log.get("grounded") and self.log.get("outcome") not in ("error", None)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("out", type=Path)
    p.add_argument("--mode", choices=("A", "B"), required=True)
    p.add_argument("--target", required=True)
    p.add_argument("--steps", type=int, default=7)
    p.add_argument("--seconds", type=int, default=960)
    p.add_argument(
        "--test-first-site",
        choices=("A", "B", "C", "D", "low-y", "high-y", "low-y-forward", "high-y-forward"),
        help="Gazebo wrong-branch recovery test only",
    )
    args = p.parse_args()
    args.out.mkdir()
    rospy.init_node("room_search_sitl", anonymous=True)
    if not rospy.get_param("/use_sim_time", False):
        raise RuntimeError("Gazebo SITL required")
    names = rospy.ServiceProxy("/gazebo/get_world_properties", GetWorldProperties)().model_names
    if not {"iris_depth_camera", "landing_pad", "room_west"} <= set(names):
        raise RuntimeError("expected Gazebo room fixture")
    raise SystemExit(0 if Search(args).run() else 1)
