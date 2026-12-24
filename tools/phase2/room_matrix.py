"""Run paired, frozen Gazebo room flights; preserve failures and allow a stopped batch to resume."""
import argparse
import csv
import fcntl
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import time

from room_grade import grade,load
from room_policy import write_json
from room_replay import SHELF,SINGLE,TABLE

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
TARGETS=dict(shelf=SHELF,single=SINGLE,table=TABLE)


def plan():
    rows=[]
    for pair in range(5):
        for k,kind in enumerate(("single","dual","absent")):
            # The first two dual pairs change only the language, to test
            # whether the same initial scene leads to opposite choices.
            seed=211+pair if kind!="dual" else (233,233,251,251,277)[pair]
            mirror=bool(pair%2) if kind!="dual" else pair in (2,3)
            task="single" if kind=="single" else ("table" if kind=="dual" and pair in (1,3) else "shelf")
            for arm in ("AB" if (k+pair)%2==0 else "BA"):
                rows.append(dict(id=f"{kind}-{pair+1}-{arm}",pair=pair+1,kind=kind,seed=seed,
                                 mirror=mirror,task=task,arm=arm))
    return rows


def sources():
    # Hash the files actually being run in addition to recording the Git SHA.
    names=sorted(p for p in HERE.iterdir() if p.suffix in (".py",".sh"))
    from benchmarks.provenance import code_hash
    return dict({p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in names}, architecture_sha256=code_hash())


def report(root):
    manifest=load(root/"manifest.json",{})
    rows=[]
    for case in manifest.get("cases",[]):
        folder=root/case["id"]
        grade_report=load(folder/"independent-grade.json")
        if not grade_report:
            continue
        rows.append({**case,**{k:v for k,v in grade_report.items() if k not in {"checks","kind","seed","mirror"}},
                     "failed_checks":" ".join(k for k,v in grade_report["checks"].items() if not v)})
    if rows:
        with (root/"flights.csv").open("w",newline="") as fp:
            writer=csv.DictWriter(fp,fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
    for arm in "AB":
        arm_rows=[r for r in rows if r["arm"]==arm]
        print(arm,len(arm_rows),"completed",sum(r["passed"] for r in arm_rows),"passed",flush=True)


def run(root,cases):
    root.mkdir(parents=True,exist_ok=True)
    lock=(root/"batch.lock").open("a")
    fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    version=subprocess.check_output(["git","-C",str(ROOT),"rev-parse","HEAD"],text=True).strip()
    shared=root/"task-specifications"
    build=os.environ.get("PHASE2_SITL_INSTALL","/root/autodl-tmp/uav/validation/combined-20261126/install06")
    prepare=('set -eo pipefail; source "$1/runtime.env"; set -a; source "$UAV_SECRET_ENV"; set +a; '
             'unset PHASE2_SHARED_TASK_DIR; exec /usr/bin/python3 "$2" "$3" "$4"')
    for goal in sorted({c["task"] for c in cases}):
        subprocess.run(["bash","-c",prepare,"room-parse",build,str(HERE/"room_task.py"),str(shared),TARGETS[goal]],check=True)
    task_hashes={f.name:hashlib.sha256(f.read_bytes()).hexdigest() for f in shared.glob("task-*.json")}
    manifest=dict(commit=version,sources=sources(),task_hashes=task_hashes,cases=cases)
    path=root/"manifest.json"
    if path.exists() and load(path)!=manifest:
        raise RuntimeError("Frozen batch inputs changed")
    write_json(path,manifest)
    for case in cases:
        folder=root/case["id"]
        if (folder/"independent-grade.json").exists():
            continue
        if folder.exists():
            raise RuntimeError("Interrupted case requires inspection: "+str(folder))
        if (root/"stop-after-current").exists():
            print("Stopped scheduling at a grounded case boundary",flush=True)
            return
        if sources()!=manifest["sources"]:
            raise RuntimeError("Flight source changed during the batch")
        if shutil.disk_usage(root).free<3*1024**3:
            raise RuntimeError("Insufficient evidence disk space")
        env=dict(os.environ,PHASE2_CORE="cold",PHASE2_SHARED_TASK_DIR=str(shared),PHASE2_ROOM_KIND=case["kind"],
                 PHASE2_ROOM_SEED=str(case["seed"]),PHASE2_LAYOUT="right" if case["mirror"] else "left")
        command=["bash",str(HERE/"run_flight.sh"),str(folder),"--target",TARGETS[case["task"]],
                 "--mode",case["arm"]]
        started=time.time()
        print("START",case["id"],flush=True)
        with (root/(case["id"]+".log")).open("x") as fp:
            outcome=subprocess.run(command,env=env,stdout=fp,stderr=subprocess.STDOUT)
        if not folder.exists():
            raise RuntimeError("No output: "+case["id"])
        write_json(folder/"case.json",dict(**case,commit=version,started=started,ended=time.time(),exit=outcome.returncode))
        result=grade(folder,case["kind"],case["seed"],case["mirror"],case["task"])
        report(root)
        print("END",case["id"],result["passed"],result["outcome"],flush=True)
        if not (folder/"ground.txt").exists():
            raise RuntimeError("Grounded state requires inspection: "+case["id"])
        # Keep the raw contact stream, losslessly compressed.
        raw=folder/"physics-contacts.txt"
        if raw.exists():
            subprocess.run(["gzip","-1",str(raw)],check=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("mode",choices=("run","report","plan"))
    p.add_argument("root",type=Path)
    args=p.parse_args()
    if args.mode=="run":
        run(args.root,plan())
    elif args.mode=="plan":
        print(json.dumps(plan(),indent=2))
    else:
        report(args.root)
