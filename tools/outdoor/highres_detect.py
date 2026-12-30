"""Pair a native 1024 RGB re-exposure to the same calibrated central optical station.

Use only the two sensor directories. The native exposure has its own timestamp.
Do not read verification images, renderer poses, target labels or segmentation.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
from hashlib import sha256
import json
from pathlib import Path
import time
import cv2

from navigation_core.storage import write_json
from .grounding import detect, StudyWallet, LOG


def read(root,aux,row):
    from .highres_fixture import load_sensor
    key=row["sensor_id"]
    meta,photo=load_sensor(aux/key,row)
    original=(root/key/"sensor.json").read_bytes()
    query=json.loads(original)["query"]
    if (sha256(original).hexdigest()!=row["central_sha"] or
            sha256(query.encode()).hexdigest()!=meta["query_sha256"]):
        raise ValueError("modified query or sensor")
    registration=dict(central_sha=row["central_sha"],exposure_sha=row["exposure_sha"],
                      native_sha=meta["png_sha"],time_ns=meta["time_ns"],input_size=[1024,1024],
                      packet_sha=sha256((aux/key/"highres.json").read_bytes()).hexdigest())
    return query,photo,registration


def one(root,aux,row):
    key=row["sensor_id"]
    query,photo,registration=read(root,aux,row)
    dst=root/key/"native1024.json"
    previous=None
    if dst.is_file():
        previous=json.loads(dst.read_bytes())
        if previous.pop("registration")!=registration:
            raise ValueError("native detector exposure changed")
    rec,hit=detect(photo,query,key+"-native",previous)
    if rec["query"]!=query:
        raise ValueError("cached query mismatch")
    if previous is None:
        write_json(dst,dict(rec,registration=registration))
    return rec,hit


def registration(rows,aux,keys,expected):
    from .highres_fixture import _plan
    data=(aux.parent/"eligibility.json").read_bytes()
    info=json.loads(data)
    order={r["sensor_id"] for r in rows}
    if (not expected or sha256(data).hexdigest()!=expected or
            info["schema"]!="native-registration-v1" or
            sha256(_plan(rows)).hexdigest()!=info["plan_sha"] or
            info["aligned"]!=sorted(keys) or info["rejected"]!=sorted(order-keys) or
            not keys.issubset(order)):
        raise ValueError("missing or modified registration ledger")
    return set(info["rejected"])


def q4_record(root,row,known_missing,eligibility_sha):
    key=row["sensor_id"]
    folder=root/key
    if key in known_missing:
        if (folder/"native1024.json").exists():
            raise ValueError("unexpected detector on unregistered exposure")
        src=(folder/"sensor.json").read_bytes()
        if sha256(src).hexdigest()!=row["central_sha"]:
            raise ValueError("modified stationary request")
        rec=dict(status="no_registered_view",query=json.loads(src)["query"],
                 box=None,digest=eligibility_sha,elapsed_s=0.,cost_cny=0.,ledger_id=None)
    else:
        rec=json.loads((folder/"native1024.json").read_bytes())
    dst=folder/"q4.json"
    if not dst.is_file():
        write_json(dst,rec)
    if json.loads(dst.read_bytes())!=rec:
        raise ValueError("modified Q4 input")
    return rec


def run(root,aux,workers=1,execute=False,eligibility_sha=None):
    from .highres_fixture import rig_plan
    rows=rig_plan(root)
    keys={p.parent.name for p in aux.glob("*/highres.json")}
    missing=registration(rows,aux,keys,eligibility_sha) if eligibility_sha else set()
    if not rows or keys|missing!={r["sensor_id"] for r in rows} or workers not in (1,2):
        raise ValueError("complete registered group required before API calls")
    cv2.setNumThreads(1)
    for row in rows:
        if row["sensor_id"] not in missing:
            read(root,aux,row)
        elif (root/row["sensor_id"]/"native1024.json").exists():
            raise ValueError("unexpected receipt for unregistered station")
    print("native views",len(keys),"rejected",len(missing),flush=True)
    if not execute:
        return
    def case(i):
        with (aux.parent/("native-%d.jsonl"%i)).open("a") as out:
            for j,row in enumerate(rows[i::workers]):
                obs=dict(id=row["sensor_id"],worker=i,unix_ns=time.time_ns())
                start=time.monotonic()
                try:
                    if row["sensor_id"] in missing:
                        hit=None
                    else:
                        _,hit=one(root,aux,row)
                    rec=q4_record(root,row,missing,eligibility_sha)
                    obs.update(status=rec["status"],cache=hit,ledger_id=rec["ledger_id"],
                               cost_cny=0. if hit else rec["cost_cny"])
                except Exception as exc:
                    obs.update(status="failed",error=type(exc).__name__)
                    raise
                finally:
                    obs["seconds"]=time.monotonic()-start
                    print(json.dumps(obs,separators=(",",":")),file=out,flush=True)
                if j%20==0:
                    print(i,j+1,StudyWallet(LOG).status(),flush=True)
    with ThreadPoolExecutor(max_workers=workers) as pool:
        jobs=[pool.submit(case,i) for i in range(workers)]
        for job in jobs:
            job.result()
    print("finished",len(rows),StudyWallet(LOG).status(),flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("root",type=Path)
    p.add_argument("aux",type=Path)
    p.add_argument("--workers",type=int,choices=(1,2),default=1)
    p.add_argument("--execute",action="store_true")
    p.add_argument("--eligibility-sha",help="verified registration ledger including all rejected stations")
    run(**vars(p.parse_args()))
