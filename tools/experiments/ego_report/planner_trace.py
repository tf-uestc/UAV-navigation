"""Extract per-request C++ log counters without transferring raw ROS logs.

Run on the simulation host with Python's standard library. Each ordinal is
paired only when accepted goal ids are unique, in sequence and the total
number matches. A gateway rejection before ACCEPTED produces no trigger.
"""
import argparse
import hashlib
import json
import lzma
from pathlib import Path
import sqlite3

TRIGGER = b"[TRIG]: from WAIT_TARGET to GEN_NEW_TRAJ"
NEAR = b"Close to goal"
VERSION = 1
EXPECTED = {
    "planner_manager.cpp":"9bde15c7332e790cb5e462748ed27dc03cb4c83547b072a9ea4588e6cea17673",
    "ego_replan_fsm.cpp":"7227fc00a8469569b39ccbb190d6e8cef71dd26e86053de2b684b9cc5e3e347d",
}


def digest(b):
    return hashlib.sha256(b).hexdigest()


def accepted(events):
    ids = [x["goal"] for x in events if x["event"]=="planner_status" and x["status"]=="ACCEPTED"]
    if ids != sorted(set(ids)):
        raise ValueError("ambiguous accepted sequence")
    return ids


def extract(events, raw):
    ids = accepted(events)
    first, *blocks = raw.split(TRIGGER)
    if len(blocks)!=len(ids) or NEAR in first or raw.count(b"[TRIG]:")!=len(ids):
        raise ValueError("unpaired planner log")
    return [[goal, block.count(NEAR)] for goal,block in zip(ids,blocks)]


def export(root, src, out):
    actual = {k:digest((src/k).read_bytes()) for k in EXPECTED}
    if actual!=EXPECTED:
        raise ValueError("unexpected EGO sources")
    db = sqlite3.connect((root/"state.db").resolve().as_uri()+"?mode=ro",uri=True)
    try:
        rows = list(db.execute("select id,folder from jobs where state='COMPLETED' order by seq"))
    finally:
        db.close()
    records = {}
    for key,rel in rows:
        folder, = (root/rel).glob("CabinLake/*/*/*/mission/*/attempt-*")
        buf = (folder/"events.jsonl").read_bytes()
        log = (folder/"planner.log").read_bytes()
        events = [json.loads(line) for line in buf.splitlines()]
        pairs = extract(events,log)
        records[key] = dict(events=digest(buf), planner_log=digest(log), counted=pairs)
    payload = dict(version=VERSION, sources=actual, records=records)
    tmp = out.with_name(out.name+".new")
    with lzma.open(tmp, "wt", encoding="utf8", preset=3) as f:
        json.dump(payload,f,separators=(",",":"))
    tmp.replace(out)
    print("planner",len(rows),sum(len(v["counted"]) for v in records.values()),
          out.stat().st_size,digest(out.read_bytes()))


def load(path):
    with lzma.open(path,"rt",encoding="utf8") as f:
        data=json.load(f)
    if data["version"]!=VERSION or data["sources"]!=EXPECTED:
        raise ValueError("incorrect planner log inputs")
    return data["records"]


if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("root",type=Path)
    cli.add_argument("src",type=Path)
    cli.add_argument("out",type=Path)
    args=cli.parse_args()
    export(args.root,args.src,args.out)
