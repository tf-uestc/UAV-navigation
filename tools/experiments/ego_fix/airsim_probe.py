"""One unscored CabinLake smoke test for an idle, dedicated x86_64 simulator.

The default only validates the pinned local annotation and camera configuration.
No model, task goal, remote endpoint, scoring code or formal pool is accepted.
"""
import argparse
import json
import math
import os
from pathlib import Path
from types import SimpleNamespace

from adapters.airsim.field import scene_declination
from adapters.airsim.instances import SLOT
from adapters.airsim.sim import Pose
from adapters.airsim.stack import profile
from adapters.airsim.stream import DRONE
from benchmarks.uav_on.dataset import read_tasks
from benchmarks.uav_on.session import trial
from navigation_core.continuous import MOTION, fly_route
from navigation_core.storage import write_json


# Body-forward and body-left displacements from the first settled pose, in m.
CORNERS = ((.26, 0.), (.61, 0.), (3.21, 0.), (3.21, 2.), (0., 2.), (0., 0.))
TURNS = (0, 90, 180, 270, 360)


def route(pose):
    x, y, _, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return [[x + c*u - s*v, y + s*u + c*v] for u, v in CORNERS]


def evaluate_yaw(flight, turn, log):
    # Evaluator only. No simulator ground truth ever becomes an input to route().
    measured = flight.rpc.simGetObjectPose(DRONE)
    world = flight.api.to_eularian_angles(measured.orientation)[2]
    estimated = math.pi/2 - flight.pose()[3]
    log("probe_yaw", relative_deg=turn,
        signed_deg=math.degrees(math.remainder(estimated-world, 2*math.pi)))


def probe(flight, camera, folder, log):
    if flight.planner is None or flight.telemetry is None or not flight.stack.ego:
        raise RuntimeError("missing EGO / SITL telemetry")
    initial = flight.pose()
    for angle in TURNS:
        flight.turn(initial[3]+math.radians(angle))
        evaluate_yaw(flight, angle, log)
    camera.out = folder/"before"
    camera.out.mkdir()
    camera.survey()
    fly_route(flight, route(initial), initial[2], 1, log)
    flight.turn(initial[3])
    camera.out = folder/"after"
    camera.out.mkdir()
    camera.survey()
    log("probe_return", closure_m=math.dist(initial[:3], flight.pose()[:3]))


def evaluate(result, events, trace):
    """Fail closed. A rejected spline, stalled leg or empty flight cannot pass."""
    def rows(name):
        return [r for r in events if r["event"] == name]
    yaw = rows("probe_yaw")
    angles = [abs(r["signed_deg"]) for r in yaw]
    gaps = [r["gap_m"] for r in rows("settled_leg")]
    plans = rows("plan")
    errors = [p["reason"] for p in plans if not p["ok"]]
    limits = rows("spline_limits")
    closure, = rows("probe_return")
    registered, = rows("registered")
    gate, = rows("heading_gate")
    displacement = [math.dist(q["ned"], trace[0]["ned"]) for q in trace]
    checks = {
        "unscored": result["stage"] == "smoke" and result["scored"] is False and result["model_calls"] == 0,
        "clear": len(trace) == result["samples"] and len(trace) > 1 and not any(q["collision"] for q in trace),
        "genuine_motion": max(displacement, default=0.) > 2.5,
        "world_closure": bool(displacement) and displacement[-1] <= .5,
        "heading": [r["relative_deg"] for r in yaw] == list(TURNS) and all(e <= 3. for e in angles),
        "registration": abs(gate["residual_deg"]) <= 3. and registered["transform"] == [[1,0,0],[0,1,0],[0,0,1]],
        "settled": len(gaps) == len(CORNERS) and all(0. <= d <= MOTION["ego_settled_m"] for d in gaps),
        "return": 0. <= closure["closure_m"] <= MOTION["ego_settled_m"],
        "planner": (len(plans)-len(errors) >= len(CORNERS) and not rows("request_skipped")
                    and all(r == "unknown_trajectory" for r in errors)),
        "limits": len(limits) >= len(CORNERS) and not any(q["exceeded"] for q in limits),
    }
    return dict(checks=checks, passed=all(checks.values()), yaw_errors_deg=angles,
                leg_gaps_m=gaps, plans=len(plans), rejections=errors,
                estimated_return_m=closure["closure_m"],
                simulated_return_m=displacement[-1] if displacement else None)


def run(args):
    # read_tasks checks the local file against the UAV-ON manifest. Keep only
    # its first prescribed start. No reference target or language prompt.
    pose = Pose.start(read_tasks(args.data, "CabinLake")[0]["start_pose"])
    lidar = getattr(args, "lidar", False)
    cfg = profile(args.upstream, "CabinLake", pose, "px4_sitl", ego=True, lidar=lidar)
    plan = dict(scene="CabinLake", start_index=0, controller="px4_sitl", motion="ego",
                call_limit=0, stage="smoke", scored=False, turns_deg=TURNS,
                offsets_m=CORNERS, declination_deg=scene_declination(cfg), lidar=lidar)
    if not args.execute:
        return dict(plan, executed=False)
    if SLOT or any(os.environ.get(k) for k in ("UAV_EGO_POOL", "UAV_EGO_JOB", "UAV_EGO_SOCKET", "UAV_EGO_WALLET")):
        raise RuntimeError("use a dedicated idle simulator outside any experimental pool")
    if not all([args.out, args.ue_bin, args.ue_user, args.sitl_build]):
        raise ValueError("--execute needs --out, --ue-bin, --ue-user and --sitl-build")
    args.out.mkdir(parents=True, exist_ok=False)
    write_json(args.out/"probe.json", plan)
    session = SimpleNamespace(**plan, upstream=args.upstream, ue_bin=args.ue_bin,
                              ue_user=args.ue_user, sitl_build=args.sitl_build)
    def log(name):
        return [json.loads(line) for line in (args.out/name).read_bytes().splitlines()]
    try:
        result = trial(session, pose, "Local planner smoke test", args.out, smoke_probe=probe)
        from benchmarks.uav_on.continuous import check_fusion
        events = log("events.jsonl")
        check_fusion(events, lidar)
        checks = evaluate(result, events, log("trajectory.jsonl"))
        if lidar:
            checks["lidar_summary"] = next(e for e in events if e["event"] == "lidar_summary")
    except Exception as exc:
        write_json(args.out/"probe-result.json", dict(passed=False, error=type(exc).__name__, scored=False))
        raise
    record = dict(executed=True, **result, **checks)
    write_json(args.out/"probe-result.json", record)
    if not checks["passed"]:
        raise RuntimeError("failed smoke checks: "+str([k for k,v in checks["checks"].items() if not v]))
    return record


def parser():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--data", type=Path, default=Path("outside/UAV-ON-data"))
    p.add_argument("--upstream", type=Path, default=Path("outside/UAV_ON"))
    p.add_argument("--out", type=Path)
    p.add_argument("--ue-bin", type=Path)
    p.add_argument("--ue-user")
    p.add_argument("--sitl-build", type=Path)
    p.add_argument("--lidar", action="store_true", help="require verified depth + LiDAR fusion")
    mode = p.add_mutually_exclusive_group()
    mode.add_argument("--dry-run", dest="execute", action="store_false")
    mode.add_argument("--execute", action="store_true")
    p.set_defaults(execute=False)
    return p


if __name__ == "__main__":
    print(json.dumps(run(parser().parse_args()), allow_nan=False, indent=2))
