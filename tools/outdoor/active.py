"""Generate and resolve a single real additional view. This process cannot open truth files."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import time

from navigation_core.outdoor.reobserve import propose,select
from navigation_core.storage import write_json
from .sensors import read_observation


def read(f):
    return json.loads(f.read_bytes())


def get(folder,base):
    d=read(folder)
    results=[r for r in d["estimates"] if r["mode"]==base]
    if len(results)!=1:
        raise ValueError("unknown base")
    return results[0]


def process(sensor,pred,base,requests,second=None,out=None):
    requests.mkdir(exist_ok=True,parents=True)
    if out is not None:
        out.mkdir(exist_ok=True,parents=True)
    counts=dict(review=0,use=0,all=0)
    for s in sorted(sensor.glob("*/sensor.json")):
        count=s.parent.name
        name=count+".json"
        r=read(s)
        f=pred/name
        first=get(f,base)
        cam,scans=read_observation(s.parent)
        import numpy as np
        digest=sha256(f.read_bytes()).hexdigest()
        saved=requests/name
        t=time.monotonic()
        action=propose(r["first_body_enu"],np.array(r["first_flu_to_enu"]),cam,scans,first)
        ms=(time.monotonic()-t)*1000.
        if saved.exists():
            current=read(saved)
            if current["decision"]!=action or current["input"]!=digest or current["base"]!=base:
                raise ValueError("view decision changed")
        else:
            if out is not None:
                raise ValueError("freeze requests before acquisition")
            current=dict(id=count,base=base,input=digest,decision=action,ms=ms)
            write_json(saved,current)
        counts["all"]+=1
        counts["review"]+=action["review"]
        if out is None:
            continue
        if out==requests or out==pred or out==second:
            raise ValueError("separate the decision and measurement roots")
        alternate=None
        if action["review"] and (second/name).is_file():
            alternate=get(second/name,base)
            if alternate["id"]!=first["id"] or alternate["digest"]==first["digest"]:
                raise ValueError("inconsistent extra view")
        t=time.monotonic()
        use,why=select(first,alternate,cam)
        elapsed=(time.monotonic()-t)*1e3
        chosen=dict(alternate if use else first)
        counts["use"]+=use
        chosen.update(mode="R6",base=base,second_look=action["review"],use_second=use,
                      decision_ms=current["ms"]+elapsed,decision=why,trigger=action["why"],
                      shift_m=action.get("shift_m",0.),initial_detector=first["detector"],
                      initial_ledger_id=first["ledger_id"],initial_digest=first["digest"],
                      ms=first["ms"]+(alternate["ms"] if alternate else 0.)+current["ms"]+elapsed,
                      model_cny=first["model_cny"]+(alternate["model_cny"] if alternate else 0.),
                      model_s=first["model_s"]+(alternate["model_s"] if alternate else 0.),
                      second_digest=alternate["digest"] if alternate else None,
                      second_ledger_id=alternate["ledger_id"] if alternate else None,
                      second_s=alternate["model_s"] if alternate else None)
        write_json(out/name,chosen)
    print(counts)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    for v in ("sensor","pred","requests"):
        p.add_argument(v,type=Path)
    p.add_argument("--base",required=True,choices=("R1","R2","R3","R4","R5"))
    p.add_argument("--second",type=Path)
    p.add_argument("--out",type=Path)
    a=p.parse_args()
    if bool(a.out)!=bool(a.second):
        p.error("provide both --out and --second for selection")
    process(**vars(a))
