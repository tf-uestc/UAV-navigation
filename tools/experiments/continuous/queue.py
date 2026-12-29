"""Local experiment matrix, never a cloud power or rental API. Default is preview only."""
import argparse
import csv
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import time

from adapters.airsim.sim import Pose, SimClient
from adapters.airsim.stack import Stack
from benchmarks.uav_on.continuous import revision, planning_sensors
from benchmarks.uav_on.dataset import read_tasks, instruction, FLAGGED
from benchmarks.uav_on.evaluator import evaluate, export
from benchmarks.uav_on.continuous_score import aggregate, bounded
from benchmarks.uav_on.runner import run_one
from benchmarks.uav_on.session import Meter
from navigation_core.continuous import Journal, CFG
from navigation_core.storage import write_json
from .resources import Monitor

ROOT = Path(__file__).resolve().parents[3]
ARMS = {
    "A4-fixed": ("B0", "discrete", "simpleflight"),
    "A4-waypoint": ("B0", "waypoint", "simpleflight"),
    "A4-ego": ("B0", "ego", "px4_sitl"),
    "B9-fixed": ("B9", "discrete", "simpleflight"),
    "B9-ego": ("B9", "ego", "px4_sitl"),
}
EXTRA = {"A4-waypoint-px4": ("B0", "waypoint", "px4_sitl"),
         "B1-ego": ("B1", "ego", "px4_sitl")}
PILOT = ["0", "11", "18"]


def matrix(data, scene, phase):
    if scene in FLAGGED or scene not in ["CabinLake", *CFG["generalization"]]:
        raise ValueError("select one of the five planned 1.0 scenes")
    rows = read_tasks(data, scene)
    ids = sorted((str(r["episode_id"]) for r in rows), key=int)
    if len(set(ids)) != len(rows) or (scene == "CabinLake" and len(ids) != 51):
        raise ValueError("missing or duplicate validation task")
    pilot = PILOT if scene == "CabinLake" else ids[:3]
    if not set(pilot) <= set(ids):
        raise ValueError("pilot IDs missing")
    selected = ids if phase == "full" else pilot if phase in ("pilot", "controls") else pilot[:1]
    for i, episode in enumerate(selected):
        arms = EXTRA if phase == "controls" else ARMS
        names = list(arms)
        # Rotate the five-arm order, staying strictly serial.
        for name in names[i % len(names):]+names[:i % len(names)]:
            variant, motion, controller = arms[name]
            if phase in ("stationary", "smoke") and name not in ("A4-waypoint", "A4-ego"):
                continue
            yield dict(scene=scene, episode=episode, arm=name, variant=variant,
                       motion=motion, controller=controller,
                       stage=phase if phase in ("stationary", "smoke") else "mission")


def directory(root, row):
    return root/row["scene"]/row["stage"]/row["arm"]/row["episode"]


def result_file(root, row):
    path = directory(root, row)
    if row["motion"] != "discrete":
        path = path/row["scene"]/(row["motion"]+"-"+row["controller"])/row["variant"]/"legacy"/row["stage"]/row["episode"]
    return path/"result.json"


def continuous_cmd(args, row):
    cmd = [sys.executable, str(ROOT/"run.py"), "--platform", "airsim", "--scene", row["scene"],
           "--episode", row["episode"], "--motion", row["motion"], "--controller", row["controller"],
           "--stage", row["stage"], "--variant", row["variant"], "--data", str(args.data),
           "--upstream", str(args.upstream), "--ue-bin", str(args.ue_bin), "--ue-user", args.ue_user,
           "--out", str(directory(args.out, row)), "--resume", "--model", args.model]
    if row["controller"] == "px4_sitl":
        cmd += ["--sitl-build", str(args.sitl_build)]
    if row["motion"] == "ego" and getattr(args, "lidar", False):
        cmd.append("--lidar")
    return cmd


def fixed(args, row):
    """Preserve the original discrete policy, simulator API, 150 actions and official export."""
    task, = [t for t in read_tasks(args.data, row["scene"]) if str(t["episode_id"]) == row["episode"]]
    dest = directory(args.out, row)
    attempt = dest/("attempt-%d" % time.time_ns())
    attempt.mkdir(parents=True)
    journal = Journal(attempt/"events.jsonl")
    calls = Meter(CFG["budget"]["calls"], journal)
    # The parent may be a mixed queue with --lidar for EGO arms only.
    args.controller, args.motion, args.lidar = "simpleflight", "discrete", False
    os.environ["VLM_MODEL"] = args.model
    with Monitor(attempt/"load.jsonl") as monitor, Stack(args, Pose((0., 0., 0.), 0.), attempt):
        client = SimClient(41451)
        t0 = time.monotonic()
        trace, reason = run_one(client, task["start_pose"], instruction(task), "A", "official4",
                                attempt, calls, 150, row["variant"])
        elapsed = time.monotonic()-t0
    metrics, logs = evaluate(task, trace, reason, 150)
    metrics.update(elapsed_s=elapsed, wall_s=elapsed, vlm_calls=calls.used, cost_cny=calls.cost_cny,
                   surveys=len(list(attempt.glob("step-*/views.json"))), resources=monitor.summary(),
                   protocol="fixed-150-original", attempt=attempt.name)
    export(dest/"official", row["scene"], task, metrics, logs)
    write_json(dest/"result.json", metrics)


def preview(args, jobs):
    print(json.dumps(dict(scene=args.scene, phase=args.phase, tasks=len(jobs), concurrent=1,
                          first=jobs[:2], execute=False), ensure_ascii=False))
    if args.write:
        args.write.parent.mkdir(parents=True, exist_ok=True)
        with args.write.open("x", encoding="utf-8", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(jobs[0]))
            w.writeheader()
            w.writerows(jobs)


def summary(root, jobs):
    by_arm = {}
    for row in jobs:
        path = result_file(root, row)
        if path.is_file():
            by_arm.setdefault(row["arm"], []).append(json.loads(path.read_bytes()))
    result = {}
    for arm, rows in by_arm.items():
        caps = [bounded(r) for r in rows]
        result[arm] = dict(aggregate(rows), over_budget=sum(bool(c["over_budget"]) for c in caps),
                           bounded_sr=sum(c["bounded_sr"] for c in caps)/len(rows),
                           bounded_spl=sum(c["bounded_spl"] for c in caps)/len(rows))
    return result


def dispatch(args, jobs):
    import fcntl
    if not args.ue_bin or not args.sitl_build or not args.out:
        raise ValueError("supply --ue-bin, --sitl-build and --out")
    args.out.mkdir(parents=True, exist_ok=True)
    lock = (args.out/".serial.lock").open("a+")
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    paid = jobs[0]["stage"] == "mission"
    if paid:
        if not os.environ.get("VLM_API_KEY") and os.environ.get("UAV_ON_KEY_FILE"):
            os.environ["VLM_API_KEY"] = Path(os.environ["UAV_ON_KEY_FILE"]).read_text().strip()
        if not args.allow_model or not os.environ.get("VLM_API_KEY"):
            raise ValueError("model experiments require --allow-model and a local credential")
    manifest = dict(scene=args.scene, revision=revision(), model=args.model, ego_sensors=planning_sensors(args),
                    config=CFG, arms=dict(ARMS, **EXTRA), binary=str(args.ue_bin.resolve()),
                    annotations=hashlib.sha256(json.dumps(read_tasks(args.data, args.scene),
                                                           sort_keys=True).encode()).hexdigest())
    manifest = json.loads(json.dumps(manifest))
    frozen = args.out/(args.scene+"-manifest.json")
    if frozen.exists() and json.loads(frozen.read_bytes()) != manifest:
        raise ValueError("experiment changed; use a new result directory")
    if not frozen.exists():
        write_json(frozen, manifest)
    previous = {"smoke": "stationary", "single": "smoke", "pilot": "smoke",
                "controls": "smoke", "full": "pilot"}.get(args.phase)
    if previous:
        expected = list(matrix(args.data, args.scene, previous))
        if any(not result_file(args.out, job).is_file() for job in expected):
            raise ValueError("incomplete prerequisite phase: "+previous)
    for index, row in enumerate(jobs):
        dest = directory(args.out, row)
        dest.mkdir(parents=True, exist_ok=True)
        if result_file(args.out, row).exists():
            continue
        pending = list(dest.rglob("attempt-*"))
        if paid and pending and not args.retry_interrupted:
            raise RuntimeError("interrupted paid attempt; review receipts before --retry-interrupted")
        if row["motion"] == "discrete":
            cmd = [sys.executable, "-m", "tools.experiments.continuous.queue", *sys.argv[1:],
                   "--fixed-index", str(index)]
        else:
            cmd = continuous_cmd(args, row)
        with (dest/"worker.log").open("ab") as log:
            proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            try:
                if proc.wait(timeout=1600) or not result_file(args.out, row).exists():
                    raise RuntimeError("episode failed; see "+str(dest/"worker.log"))
            finally:
                if proc.poll() is None:
                    proc.terminate()
                    try:
                        proc.wait(timeout=15)
                    except subprocess.TimeoutExpired:
                        proc.kill()
                        proc.wait()
        print(index+1, len(jobs), row["arm"], row["episode"], flush=True)
    if paid:
        write_json(args.out/(args.scene+"-"+args.phase+"-summary.json"), summary(args.out, jobs))
    lock.close()


def main():
    from navigation_core.policies import SETTINGS
    p = argparse.ArgumentParser()
    p.add_argument("--scene", default="CabinLake")
    p.add_argument("--phase", choices=["stationary", "smoke", "single", "pilot", "full", "controls"],
                   default="stationary")
    p.add_argument("--data", type=Path, default=Path("outside/UAV-ON-data"))
    p.add_argument("--upstream", type=Path, default=Path("outside/UAV_ON"))
    p.add_argument("--out", type=Path)
    p.add_argument("--ue-bin", type=Path)
    p.add_argument("--sitl-build", type=Path)
    p.add_argument("--ue-user", default="uavsim")
    p.add_argument("--lidar", action="store_true", help="add LiDAR to EGO arms only")
    p.add_argument("--model", default=SETTINGS["model"])
    mode = p.add_mutually_exclusive_group()
    mode.add_argument("--dry-run", action="store_true")
    mode.add_argument("--write", type=Path, help="export CSV only, no launch")
    mode.add_argument("--execute", action="store_true")
    p.add_argument("--retry-interrupted", action="store_true")
    p.add_argument("--allow-model", action="store_true")
    p.add_argument("--fixed-index", type=int, help=argparse.SUPPRESS)
    args = p.parse_args()
    jobs = list(matrix(args.data, args.scene, args.phase))
    if args.lidar:
        for job in jobs:
            job["lidar"] = job["motion"] == "ego"
    if not args.execute:
        return preview(args, jobs)
    if args.fixed_index is not None:
        row = jobs[args.fixed_index]
        if row["motion"] != "discrete" or not args.allow_model or not os.environ.get("VLM_API_KEY"):
            raise ValueError("fixed worker requires the authorized discrete job")
        return fixed(args, row)
    dispatch(args, jobs)


if __name__ == "__main__":
    main()
