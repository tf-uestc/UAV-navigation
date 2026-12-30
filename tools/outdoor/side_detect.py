"""Second readings on real, separately acquired stationary RGB views only."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from hashlib import sha256
import json
from pathlib import Path
import time
import cv2
from navigation_core.storage import write_json
from .grounding import detect,StudyWallet,LOG
from .stereo_fixture import verify_pose,rig_plan


def read_side(root,side,row):
    name=row["name"]
    folder=side/name
    sensor=root/row["sensor_id"]/"sensor.json"
    packet=json.loads((folder/"side.json").read_bytes())
    verify_pose(row,packet)
    path=folder/"image.png"
    original=sha256(path.read_bytes()).hexdigest()
    if packet["png_sha"]!=original or sha256(sensor.read_bytes()).hexdigest()!=row["central_sha"]:
        raise ValueError("exposure mismatch")
    query=json.loads(sensor.read_bytes())["query"]
    photo=cv2.imread(str(path),cv2.IMREAD_COLOR)
    if photo is None or photo.shape!=(512,512,3):
        raise ValueError("unexpected side resolution")
    info=dict(side=packet["side"],image_sha256=original,
              exposure_sha=row["exposure_sha"],input_size=[1024,1024])
    return cv2.resize(photo,(1024,1024),interpolation=cv2.INTER_CUBIC),query,info


def one(root,side,row):
    photo,query,info=read_side(root,side,row)
    path=side/row["name"]/"detector-scale2.json"
    existing=None
    if path.exists():
        existing=json.loads(path.read_bytes())
        if any(existing.pop(k)!=v for k,v in info.items()):
            raise ValueError("side receipt binding failure")
    rec,hit=detect(photo,query,row["name"]+"-scale2",existing)
    if rec["query"]!=query:
        raise ValueError("side query mismatch")
    if existing is None:
        write_json(path,dict(rec,**info))
    return rec,hit


def run(root,side,execute=False,workers=1):
    rows=rig_plan(root)
    if workers not in (1,2) or not rows:
        raise ValueError("invalid worker count or empty group")
    if {p.parent.name for p in side.glob("*/side.json")}!={r["name"] for r in rows}:
        raise ValueError("incomplete lateral group")
    cv2.setNumThreads(1)
    print("sides",len(rows))
    if not execute:
        for r in rows:
            read_side(root,side,r)
        print("checked inputs",len(rows))
        return
    def work(i):
        with (side.parent/("inference-side-%d.jsonl"%i)).open("a") as log:
            for k,r in enumerate(rows[i::workers]):
                item=dict(id=r["name"],worker=i,unix_ns=time.time_ns())
                start=time.monotonic()
                try:
                    rec,hit=one(root,side,r)
                    item.update(ledger_id=rec["ledger_id"],status=rec["status"],cache=hit,
                                cost_cny=0. if hit else rec["cost_cny"])
                except Exception as exc:
                    item.update(status="failed",error=type(exc).__name__)
                    raise
                finally:
                    item["seconds"]=time.monotonic()-start
                    print(json.dumps(item,separators=(",",":")),file=log,flush=True)
                if k%20==0:
                    print(i,k+1,StudyWallet(LOG).status(),flush=True)
    with ThreadPoolExecutor(max_workers=workers) as pool:
        futures=[pool.submit(work,i) for i in range(workers)]
        for future in futures:
            future.result()
    print("finished",len(rows),StudyWallet(LOG).status())


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("root",type=Path)
    p.add_argument("side",type=Path)
    p.add_argument("--execute",action="store_true")
    p.add_argument("--workers",type=int,choices=(1,2),default=1)
    run(**vars(p.parse_args()))
