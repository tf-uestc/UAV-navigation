"""Run and resume paired Gazebo trials, retaining every interrupted attempt."""
import argparse
import csv
import hashlib
import json
import os
import subprocess
import time
from pathlib import Path

from backpack_grade import score
from room_policy import write_json


HERE=Path(__file__).resolve().parent
REPO=HERE.parents[1]


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def save_csv(path,rows):
    cols=list(dict.fromkeys(k for row in rows for k in row))
    tmp=path.with_suffix(".tmp")
    with tmp.open("w",newline="",encoding="utf-8-sig") as f:
        writer=csv.DictWriter(f,fieldnames=cols)
        writer.writeheader()
        writer.writerows(rows)
    tmp.replace(path)


def main(root,plan,qualification):
    import fcntl
    task=json.loads(plan.read_text())
    configs=task["trials"]
    keys=[(i["policy"],i.get("scene","two_room_backpacks"),i["condition"]) for i in configs]
    if len(set(keys))!=len(keys) or {i["policy"] for i in configs}!=set("ABCDEFG"):
        raise ValueError("The frozen matrix must contain unique paired trials covering all seven policies")
    if not all(v["passed"] for v in json.loads(qualification.read_text()).values()):
        raise RuntimeError("The six visual qualification flights must pass")
    root.mkdir(parents=True,exist_ok=True)
    lock=(root/"matrix.lock").open("a")
    fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    commit=subprocess.check_output(["git","rev-parse","HEAD"],text=True,cwd=str(REPO)).strip()
    changes=subprocess.check_output(["git","status","--porcelain","--untracked-files=no"],text=True,cwd=str(REPO))
    if changes: raise RuntimeError("Checkout differs from frozen commit")
    freeze=dict(commit=commit,plan=task,qualification_sha256=sha(qualification),wall_limit_seconds=600,
                call_limit=32,steps=task.get("steps",8),model=os.environ["VLM_MODEL"],
                scene=task.get("scene","multi_topology"),
                files={str(p.relative_to(REPO)):sha(p) for p in
                       [HERE/"two_room_world.py",HERE/"three_room_world.py",HERE/"same_room_world.py",
                        HERE/"blind_corner_world.py",HERE/"scene_specs.py",HERE/"install_scene.py",
                        HERE/"backpack_fixture.py",HERE/"backpack-unit.dae",
                        HERE/"backpack_grade.py",HERE/"backpack_visibility.py",HERE/"visual_policy.py",
                        HERE/"run_flight.sh",HERE/"experiment.py",HERE/"trial_meter/sitecustomize.py"]})
    from benchmarks.provenance import code_hash
    freeze["architecture_sha256"]=code_hash()
    frozen=root/"frozen.json"
    if frozen.exists() and json.loads(frozen.read_text())!=freeze: raise RuntimeError("Freeze differs")
    if not frozen.exists(): write_json(frozen,freeze)
    attempts=[]; scored=[]
    for spec in configs:
        condition,layout=spec["condition"].split("-")
        policy=spec["policy"]
        ident="%02d-%s-%s"%(spec["order"],policy,spec["condition"])
        for n in range(1,4):
            folder=root/(ident+"-attempt%d"%n)
            grade_path=folder/"grade.json"
            if not grade_path.exists():
                if not folder.exists():
                    folder.mkdir()
                    start=time.time()
                    env=dict(os.environ,UAV_GUI="0")
                    cmd=["/usr/bin/python3",str(HERE/"experiment.py"),str(folder/"flight"),
                         "--policy",policy,"--scene",spec.get("scene","two_room_backpacks"),
                         "--condition",condition,"--seed",str(spec.get("seed",task["layout_seed"]))]
                    if layout=="right": cmd.append("--mirror")
                    with (folder/"wrapper.log").open("w") as f:
                        code=subprocess.call(cmd,env=env,stdout=f,stderr=subprocess.STDOUT)
                    write_json(folder/"execution.json",dict(returncode=code,wall_seconds=round(time.time()-start,2)))
                execution=json.loads((folder/"execution.json").read_text()) if (folder/"execution.json").exists() else {}
                grade=score(folder/"flight",policy,condition,layout,spec.get("seed",task["layout_seed"]),
                            execution.get("returncode"),scene=spec.get("scene","two_room_backpacks"))
                grade["row"].update(order=spec["order"],block=spec["block"],attempt=n,
                                    wall_seconds=execution.get("wall_seconds"),commit=commit)
                if not execution:
                    grade["row"].update(status="infrastructure",success=None,reason="interrupted wrapper")
                write_json(grade_path,grade)
            row=json.loads(grade_path.read_text())["row"]
            attempts.append(row)
            save_csv(root/"attempts.csv",attempts)
            if row["status"]!="infrastructure":
                scored.append(row)
                save_csv(root/"trials.csv",scored)
                print(ident,row["status"],row["first_judgment"],row["elapsed_s"],row["vlm_calls"],flush=True)
                break
            print(ident,"infrastructure",n,row["reason"],flush=True)
        else:
            print(ident,"pending after three infrastructure interruptions",flush=True)
    write_json(root/"batch-status.json",dict(trials=len(scored),attempts=len(attempts),expected=len(configs)))
    return len(scored)==len(configs)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("root",type=Path)
    p.add_argument("plan",type=Path)
    p.add_argument("qualification",type=Path)
    a=p.parse_args()
    raise SystemExit(0 if main(a.root.resolve(),a.plan.resolve(),a.qualification.resolve()) else 1)
