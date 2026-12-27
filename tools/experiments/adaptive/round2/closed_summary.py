"""Independent receipt checks and task-paired inference for the CPU-only geometry test."""
from collections import Counter
import gzip
from hashlib import sha256
import json
import math
from pathlib import Path

import numpy as np

from . import synthetic as sim
from .rear import require
from .summarize import OUT, cluster, export, save

ACT = {"F":"forward","L":"rotl","R":"rotr"}
FIELDS = ("fraction","new","actions","forward","looks","look_new","near","contact","scans")


def verify_trace(r):
    boxes,yaw,noise = sim.scene(r["key"],r["family"])
    require(sim.sha([boxes.tolist(),yaw,noise]) == r["scene"],"world mismatch")
    pos = [0.,0.,10.,yaw]
    trace = r["trace"]
    require(0 < len(trace) == r["scans"] <= 12, "scan budget")
    spent = moves = looks = observed = fresh = 0
    near = contact = after = False
    for i, (x,y,heading,points,code) in enumerate(trace):
        require(not contact and spent < sim.LIMIT, "continued beyond contact or budget")
        require(max(abs(x-pos[0]),abs(y-pos[1]),abs(heading-pos[3])) <= .000006, "motion mismatch")
        if i == 0:
            require(points == 0, "initial observation")
        observed += points
        fresh += points if after else 0
        require(code or i == len(trace)-1, "premature halt")
        after = code == "LLLLLL"
        require(not code or after or "F" in code,"incomplete move")
        looks += int(after)
        pos,used,forward,close,contact = sim.motion(pos,[ACT[c] for c in code],
                                                    noise[i] if r["noisy"] else None,boxes)
        near |= close
        spent += used
        moves += forward
    require(spent == r["actions"] <= sim.LIMIT and moves == r["forward"],"action counts")
    require(looks == r["looks"] <= 2 and (not looks or r["arm"]!="no-look"), "look count")
    require(observed == r["new"] <= r["hidden"] and fresh == r["look_new"],"point counts")
    require(contact == r["contact"] and near == r["near"],"collision flag")
    require(math.isclose(r["fraction"],observed/r["hidden"]), "coverage")


def receipt(path):
    with gzip.open(path,"rt") as f:
        data = json.load(f)
    meta = data["provenance"]
    source = Path(sim.__file__).read_bytes().replace(b"\r\n",b"\n")
    require(meta["script"] == sha256(source).hexdigest(), "sensor script")
    rows = data["rows"]
    main = not meta["smoke"]
    start = sim.START if main else sim.START-3
    seeds = list(range(start,start+(sim.N if main else 3)))
    expected = [(i,b,a) for i in seeds for b in (False,True) for a in sim.ARMS]
    require([(r["key"],r["noisy"],r["arm"]) for r in rows] == expected, "missing pair")
    for i, seed in enumerate(seeds):
        subset = rows[i*8:(i+1)*8]
        family = sim.FAMILIES[i//16 if main else i]
        require(all(r["family"] == family for r in subset), "wrong family")
        require(len({(r["initial"],r["hidden"],r["scene"]) for r in subset}) == 1, "unpaired")
    for row in rows:
        verify_trace(row)
    return data


def summarize(data):
    baseline = {(r["key"],r["noisy"]):r for r in data if r["arm"]=="B9"}
    for condition in (False,True):
        for fam in ("all",*sim.FAMILIES):
            for arm in sim.ARMS:
                sub = [r for r in data if r["noisy"] == condition and r["arm"] == arm
                       and (fam == "all" or r["family"] == fam)]
                for k in FIELDS:
                    diffs = [r[k]-baseline[r["key"],condition][k] for r in sub]
                    paired = cluster(sub,lambda r:r[k]-baseline[r["key"],condition][k])
                    yield dict(family=fam,noisy=condition,arm=arm,metric=k,
                               mean=float(np.mean([r[k] for r in sub])), **paired,
                               higher=sum(x>0 for x in diffs),equal=sum(x==0 for x in diffs),
                               lower=sum(x<0 for x in diffs))


def main():
    data = receipt(OUT/"checks/paired.json.gz")
    require(not data["provenance"]["smoke"],"smoke cannot be scored")
    rows = data["rows"]
    report = dict(elapsed=data["elapsed"], **data["provenance"], n=len(rows),
                  actions=sum(r["actions"] for r in rows), scans=sum(r["scans"] for r in rows),
                  reasons=dict(Counter(r["reason"] for r in rows)))
    save(OUT/"metrics/closed-receipt.json",report)
    export("closed", [{k:v for k,v in r.items() if k!="trace"} for r in rows])
    export("closed-stats",summarize(rows))
    worlds = {i:sim.scene(i,sim.FAMILIES[(i-sim.START)//16])[0].round(4).tolist()
              for i in range(sim.START,sim.START+sim.N)}
    save(OUT/"metrics/layouts.json",worlds)
    save(OUT/"metrics/traces.json",[r["trace"] for r in rows])
    from .dashboard import track
    save(OUT/"metrics/paths.json",[track(r) for r in rows])
    print(report["n"],report["actions"],report["scans"],report["reasons"])


if __name__ == "__main__":
    main()
