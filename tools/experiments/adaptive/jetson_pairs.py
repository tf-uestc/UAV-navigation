"""Single-vehicle, counterbalanced Gazebo pairs. Run from the isolated install above project/."""
import argparse
import fcntl
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT))
from benchmarks.gazebo.backpack_grade import score
from benchmarks.replay.dataset import save, read
from navigation_core.exploration.adaptive import SPEC
from navigation_core.settings import load

LEVELS = [
    ("three_room_backpacks", "near"), ("two_room_backpacks", "partial"),
    ("blind_corner_backpacks", "high"), ("three_room_backpacks", "far"),
    ("two_room_backpacks", "clear"), ("same_room_backpacks", "near"),
    ("two_room_backpacks", "change"), ("blind_corner_backpacks", "low"),
]


def pairs():
    for block, (scene, condition) in enumerate(LEVELS):
        for mirror in (False, True):
            pair = 2*block + int(mirror) + 1
            order = ["B0","B8"]
            if (block + int(mirror))%2:
                order.reverse()
            for variant in order:
                yield dict(scene=scene, condition=condition, seed=251+block, mirror=mirror,
                           variant=variant, pair=pair, name="pair%02d-%s" % (pair, variant))


def health():
    if shutil.disk_usage(".").free < 5 * 2**30:
        raise RuntimeError("less than 5 GiB available")
    lines = Path("budget.jsonl").read_text().splitlines()
    if lines and json.loads(lines[-1])["total"] > 19_000_000:
        raise RuntimeError("stop before reserve ceiling")
    if Path("pause").exists():
        raise RuntimeError("operator paused after trial")
    if subprocess.call(["pgrep", "-x", "rosmaster|gzserver|mavros_node|px4"],
                       stdout=subprocess.DEVNULL) == 0:
        raise RuntimeError("occupied ROS master or SITL")
    for _ in range(10):
        if int(Path("/sys/class/thermal/thermal_zone8/temp").read_text()) < 80000:
            return
        time.sleep(30)
    raise RuntimeError("device too hot")


def run(job, trial, sha):
    base = Path("trials") / trial
    manifest = Path("logs")/(trial+".json")
    if manifest.is_file():
        item = read(manifest)
        if item["sha"]!=sha or item["job"]!=job:
            raise RuntimeError("experiment mismatch")
        return item["grade"]["row"]
    if base.exists():
        raise RuntimeError("ungraded trial left in place " + trial)
    health()
    args = ["bash", "project/tools/experiments/adaptive/jetson_trial.sh", trial,
            "--scene",job["scene"],"--condition",job["condition"],"--variant",job["variant"],
            "--seed", str(job["seed"]), "--call-limit","32","--model","qwen3.8-omni-flash"]
    if job["mirror"]:
        args.append("--mirror")
    print(time.strftime("%F %T"), "starting", trial, flush=True)
    with (Path("logs")/(trial+".log")).open("x") as log:
        rc = subprocess.call(args, stdout=log, stderr=subprocess.STDOUT)
    if not (base/"complete").is_file():
        raise RuntimeError("incomplete shutdown or preflight " + trial)
    side = "right" if job["mirror"] else "left"
    folder = base/"data"/job["scene"]/"A"/(job["condition"]+"-"+side)/("seed-%s"%job["seed"])
    report = score(folder, "A", job["condition"], side, job["seed"], rc, scene=job["scene"])
    item = dict(job=job, trial=trial, sha=sha, rc=rc, command=args, grade=report)
    save(manifest, item)
    save(base/"grade.json", item)
    print(time.strftime("%F %T"), trial, report["row"]["status"],report["row"]["reason"],flush=True)
    return report["row"]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--through", type=int, default=16)
    p.add_argument("--plan", action="store_true")
    args = p.parse_args()
    jobs = list(pairs())
    if args.plan:
        print(json.dumps(jobs,indent=2))
        return
    if Path.cwd().resolve() != ROOT.parent or ROOT.name!="project":
        raise RuntimeError("wrong directory")
    with open("pairs.lock","a+") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX|fcntl.LOCK_NB)
        sha = subprocess.check_output(["git","-C",str(ROOT),"rev-parse","HEAD"],text=True).strip()
        manifest = dict(jobs=jobs,sha=sha,settings=SPEC,platform=load("gazebo"),
                        model="qwen3.8-omni-flash",required_budgets=[32,600])
        queue = Path("pairs.json")
        if queue.is_file() and read(queue)!=manifest:
            raise RuntimeError("configuration changed")
        save(queue,manifest)
        for j in jobs:
            if j["pair"]>args.through:
                break
            if subprocess.check_output(["git","-C",str(ROOT),"rev-parse","HEAD"],text=True).strip()!=sha:
                raise RuntimeError("revision changed during the experiment")
            for i in (1,2):
                row = run(j,j["name"]+"-t%d"%i,sha)
                if row["status"]!="infrastructure":
                    break
            else:
                raise RuntimeError("two infrastructure errors, investigate before continuing")
    print("batch complete",flush=True)


if __name__=="__main__":
    main()
