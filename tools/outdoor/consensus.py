"""Merge frozen genuine model receipts for a single exposure, without labels or range.

Keep a medoid predicted by the model. A tile-only proposal needs an independent
overlapping view. Consensus does not convert a rejected observation to a point.
"""
import argparse
from hashlib import sha256
import json
import math
from pathlib import Path

from navigation_core.storage import write_json
from .tile_detect import WINDOWS,global_box

ORDER=("detector.json","scale2.json")+tuple("tile%d.json"%i for i in range(len(WINDOWS)))
VERSION="overlap-medoid-1"


def overlap(a,b):
    x=max(0.,min(a[2],b[2])-max(a[0],b[0]))
    y=max(0.,min(a[3],b[3])-max(a[1],b[1]))
    area=lambda v:(v[2]-v[0])*(v[3]-v[1])
    return x*y/(area(a)+area(b)-x*y)


def choose(boxes):
    # Full-frame queries see the whole scene. A detection chopped at an
    # internal crop boundary contributes a fraction of a full vote.
    if len(boxes)!=len(ORDER):
        raise ValueError("missing fixed viewport")
    proposals=[]
    for j,box in enumerate(boxes):
        if box is None:
            continue
        if len(box)!=4 or not (0<=box[0]<box[2]<=1000 and 0<=box[1]<box[3]<=1000):
            raise ValueError("invalid returned box")
        cut=False
        if j>=2:
            win=WINDOWS[j-2]
            cut=any(abs(edge-loc)<=12 and px not in (0,512)
                    for loc,edge,px in zip(box,[0,0,1000,1000],win))
        full=box if j<2 else global_box(box,j-2)
        weight=(.85 if j==0 else 1.25) if j<2 else (.28 if cut else 1.)
        proposals.append((j,full,weight,cut))
    ranks=[]
    for j,box,weight,cut in proposals:
        group=[]
        score=0.
        for other,target,v,_ in proposals:
            iou=overlap(box,target)
            if iou>=.35:
                group.append(other)
                score+=v*(.50+.50*iou)
        if j>=2 and (cut or len(group)<2):
            continue
        ranks.append((score,len(group),weight,-j,group,box))
    if not ranks:
        return dict(box=None,selected=None,support=[],vote=0.,status="no_consensus")
    score,_,_,neg_index,group,box=max(ranks)
    return dict(box=box,selected=ORDER[-neg_index],support=[ORDER[k] for k in group],
                vote=score,status="ok")


def aggregate(folder):
    records=[]
    components=[]
    meta=json.loads((folder/"sensor.json").read_bytes())
    for path in ORDER:
        raw=(folder/path).read_bytes()
        rec=json.loads(raw)
        if (rec["query"]!=meta["query"] or type(rec["ledger_id"])!=int or rec["ledger_id"]<1 or
                (rec["box"] is not None)!=(rec["status"]=="ok") or
                not 0<=rec["cost_cny"]<math.inf or not 0<=rec["elapsed_s"]<math.inf):
            raise ValueError("inconsistent genuine receipt")
        if records and any(rec[k]!=records[0][k] for k in ("model","prompt_sha256")):
            raise ValueError("mismatched detection instructions")
        components.append(dict(path=path,sha256=sha256(raw).hexdigest(),
            ledger_id=rec["ledger_id"],digest=rec["digest"],status=rec["status"]))
        records.append(rec)
    result=choose([r["box"] for r in records])
    # Account once per unique receipt if the image is identical in two tiles.
    unique={r["ledger_id"]:r for r in records}
    by_digest={r["digest"]:r for r in records}
    if any(r!=unique[r["ledger_id"]] or r!=by_digest[r["digest"]] for r in records):
        raise ValueError("conflicting ledger or digest reuse")
    body=json.dumps([VERSION,components],sort_keys=True,separators=(",",":")).encode()
    return dict(result,kind=VERSION,query=meta["query"],model=records[0]["model"],
                prompt_sha256=records[0]["prompt_sha256"],components=components,
                ledger_id=list(unique),digest=sha256(body).hexdigest(),calls=len(unique),
                cost_cny=sum(round(r["cost_cny"]*1e7) for r in unique.values())/1e7,
                elapsed_s=sum(r["elapsed_s"] for r in unique.values()))


def run(root):
    files=sorted(root.glob("*/sensor.json"))
    if not files:
        raise ValueError("no packets")
    seen=set()
    for name in files:
        d=name.parent
        rec=aggregate(d)
        path=d/"consensus.json"
        if path.is_file():
            if json.loads(path.read_bytes())!=rec:
                raise ValueError("aggregate changed")
        else:
            write_json(path,rec)
        seen.update(rec["ledger_id"])
    print("cases",len(files),"unique underlying receipts",len(seen))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("sensor",type=Path)
    run(p.parse_args().sensor)
