"""Freeze 15 paired CabinLake cases from the first stage only, before new scoring."""
import argparse
from contextlib import closing
import csv
import hashlib
import json
from pathlib import Path
import random
import sqlite3
from types import SimpleNamespace

from benchmarks.uav_on.continuous import planning_sensors

ARMS = {"F1": ("P1",False), "F3": ("P3",False), "L1": ("P1",True), "L3": ("P3",True)}
TASKS = (0,1,2,17,18,19,22,24,25,32,34,37,44,46,47)
SEED = 42
PRIOR = dict(calls=2279, units=36_546_160,
             digest="f676faa2cbf0667d8bf0caebe19dad98b43a97f439216d7273905f9b0450d835")


def selection(trials):
    table={}
    with Path(trials).open("r",encoding="utf-8-sig",newline="") as stream:
        for row in csv.DictReader(stream):
            if row["arm"] in ("P1","P3","A4"):
                key=row["arm"],int(row["episode"])
                if key in table:
                    raise ValueError("repeated first-stage trial")
                table[key]=row
    if set(table)!={(arm,i)for arm in ("A4","P1","P3")for i in range(51)}:
        raise ValueError("require all 153 first stage cases")

    def label(i,k):
        row=table[k,i]
        return row["detail"] if row["failure"]=="planner" else ("success" if int(row["sr"]) else row["failure"])
    def count(i):
        return sum(int(table[k,i]["unknown_plans"]) for k in ("P1","P3"))

    chosen={i:"unknown_trajectory" for i in range(51)
            if any(label(i,k)=="unknown_trajectory" for k in ("A4","P1","P3"))}
    if len(chosen)!=9:
        raise ValueError("unexpected unknown-space stratum")
    slow,limit,occupied="planner_timeout","spline_outside_limits","invalid_or_occupied_goal"
    for a,b,n in [(slow,slow,2),(limit,limit,1),(limit,slow,1),(slow,limit,1),(slow,occupied,1)]:
        options=[i for i in range(51) if i not in chosen and (label(i,"P1"),label(i,"P3"))==(a,b)]
        if len(options)<n:
            raise ValueError("missing failure stratum")
        for i in sorted(options,key=lambda i:(-count(i),i))[:n]:
            chosen[i]=a+" / "+b
    if tuple(sorted(chosen))!=TASKS:
        raise ValueError("new population differs from preregistered cases")
    return [dict(episode=i,reason=chosen[i],A4=label(i,"A4"),P1=label(i,"P1"),P3=label(i,"P3"),
                 unknown_P1_P3=count(i)) for i in TASKS]


def jobs():
    tasks=list(TASKS)
    random.Random(SEED).shuffle(tasks)
    result=[]
    for i,episode in enumerate(tasks):
        # Interleave adjacent paired tasks and rotate position in a balanced order.
        for offset in (0,1,3,2):
            arm=list(ARMS)[(i+offset)%4]
            prompt,lidar=ARMS[arm]
            result.append(dict(id="%s-%02d"%(arm,episode),policy=arm,episode=str(episode),
                               phase=3,variant="B0",prompt=prompt,lidar=lidar))
    return result


def profiles():
    return {key:planning_sensors(SimpleNamespace(lidar=lidar)) for key,(_,lidar) in ARMS.items()}


def assert_job(job):
    if (job["phase"]!=3 or job["policy"] not in ARMS or job["variant"]!="B0" or
            type(job["lidar"]) is not bool or ARMS[job["policy"]]!=(job["prompt"],job["lidar"]) or
            job["id"]!="%s-%02d"%(job["policy"],int(job["episode"])) or int(job["episode"]) not in TASKS):
        raise ValueError("wrong treatment or episode")


def check_carry(path):
    with closing(sqlite3.connect(Path(path).resolve().as_uri()+"?mode=ro",uri=True)) as db:
        rows=db.execute("SELECT id,job,attempt,n,digest,units,status FROM spend WHERE id<=? ORDER BY id",
                        (PRIOR["calls"],)).fetchall()
        digest=hashlib.sha256(json.dumps(rows,separators=(",",":")).encode()).hexdigest()
        if dict(calls=len(rows),units=sum(r[-2] for r in rows),digest=digest)!=PRIOR or any(r[-1]!="billed" for r in rows):
            raise ValueError("previous ledger changed")
        for key, in db.execute("SELECT DISTINCT job FROM spend WHERE id>?",(PRIOR["calls"],)):
            if key not in {j["id"] for j in jobs()}:
                raise ValueError("outside job in shared budget")


def carry(previous, target):
    """Take one consistent copy, never write to the sealed earlier ledger."""
    previous, target=Path(previous).resolve(), Path(target).resolve()
    if target.exists() or previous==target:
        raise ValueError("fresh ledger required")
    check_carry(previous)
    target.parent.mkdir(parents=True,exist_ok=True)
    with closing(sqlite3.connect(previous.as_uri()+"?mode=ro",uri=True)) as src:
        with closing(sqlite3.connect(target)) as dest:
            src.backup(dest)
            if dest.execute("SELECT COUNT(*) FROM spend").fetchone()!=(PRIOR["calls"],):
                raise ValueError("unexpected additional claims")
    check_carry(target)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    action=p.add_mutually_exclusive_group(required=True)
    action.add_argument("--select",type=Path)
    action.add_argument("--carry",type=Path)
    p.add_argument("--out",type=Path,required=True)
    a=p.parse_args()
    if a.select:
        evidence=selection(a.select)
        for name, rows in [("selection",evidence),("queue",jobs())]:
            with (a.out/(name+".csv")).open("x",encoding="utf-8-sig",newline="") as f:
                w=csv.DictWriter(f,fieldnames=list(rows[0]))
                w.writeheader()
                w.writerows(rows)
        print(len(evidence),len(jobs()),TASKS)
    else:
        carry(a.carry,a.out)
        print(PRIOR["calls"],PRIOR["units"])
