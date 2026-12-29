"""Exact complement of the sealed 15 x 4 cohort. No sample choice by outcome."""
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
from tools.experiments.ego_phase3 import cohort as earlier

ARMS = {"F3": ("P3", False), "L1": ("P1", True)}
TASKS = tuple(i for i in range(51) if i not in earlier.TASKS)
SEED = 42
PRIOR = dict(calls=2948, units=47_421_609,
             digest="0287af39f00dfa8364c3ddab7226f9ee8385296f1f7dc4685028d0e8b58a5da5")
PREVIOUS = "029522a731c69824111390715d12e6a865a5b7a5612811920c2a2a8e50fd5696"


def check_scores(path):
    raw = Path(path).read_bytes()
    if hashlib.sha256(raw).hexdigest() != PREVIOUS:
        raise ValueError("unexpected previous data")
    rows = json.loads(raw)
    if (len(rows) != 60 or len(TASKS) != 36 or
            {r["id"] for r in rows} != {j["id"] for j in earlier.jobs()} or
            {r["id"] for r in rows}.intersection(j["id"] for j in jobs())):
        raise ValueError("previous assignment or complement changed")


def jobs():
    tasks=list(TASKS)
    random.Random(SEED).shuffle(tasks)
    result=[]
    for i,episode in enumerate(tasks):
        # Interleave adjacent paired tasks and rotate position in a balanced order.
        for offset in (0,1):
            arm=list(ARMS)[(i+offset)%2]
            prompt,lidar=ARMS[arm]
            result.append(dict(id="%s-%02d"%(arm,episode),policy=arm,episode=str(episode),
                               phase=4,variant="B0",prompt=prompt,lidar=lidar))
    return result


def profiles():
    return {key:planning_sensors(SimpleNamespace(lidar=lidar)) for key,(_,lidar) in ARMS.items()}


def assert_job(job):
    if (job["phase"]!=4 or job["policy"] not in ARMS or job["variant"]!="B0" or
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
    check_scores(previous.with_name("scores.json"))
    check_carry(previous)
    target.parent.mkdir(parents=True,exist_ok=True)
    with closing(sqlite3.connect(previous.as_uri()+"?mode=ro",uri=True)) as src:
        with closing(sqlite3.connect(target)) as dest:
            src.backup(dest)
            if dest.execute("SELECT COUNT(*) FROM spend").fetchone()!=(PRIOR["calls"],):
                raise ValueError("unexpected additional claims")
    check_carry(target)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    action = p.add_mutually_exclusive_group(required=True)
    action.add_argument("--scores", type=Path)
    action.add_argument("--carry", type=Path)
    p.add_argument("--out", type=Path, required=True)
    a = p.parse_args()
    if a.scores:
        check_scores(a.scores)
        batch = jobs()
        with a.out.open("x", encoding="utf-8-sig", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(batch[0]), lineterminator="\n")
            w.writeheader()
            w.writerows(batch)
        print(len(TASKS), len(batch), TASKS)
    else:
        carry(a.carry, a.out)
        print(PRIOR["calls"], PRIOR["units"])
