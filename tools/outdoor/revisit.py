"""Evaluation-only execution and scoring of a previously selected second view."""
import argparse
import math
from pathlib import Path
import hashlib
from .acquire import process
from .judge import read, score, metrics, reference
from navigation_core.storage import write_json


def itinerary(root,requests):
    route=[]
    for row in read(root/"plan.json"):
        item=read(requests/(row["id"]+".json"))
        if item["id"]!=row["id"]:
            raise ValueError("view id mismatch")
        action=item["decision"]
        if action["review"]:
            e,n,u=action["body_enu"]
            route.append(dict(row,ned=[n,e,-u],yaw=math.remainder(math.pi/2-action["yaw_enu"],2*math.pi),
                              channel=action["channel"]))
    return route


def verify(root,second,decisions,out):
    rows=[]
    legs=read(second/"plan.json")
    planned={r["id"] for r in legs}
    costs={}
    for line in (second/"capture.jsonl").read_text().splitlines():
        import json
        r=json.loads(line)
        costs[r["id"]]=costs.get(r["id"],0.)+r["elapsed_s"]
    for row in read(root/"plan.json"):
        i=row["id"]
        r=read(decisions/(i+".json"))
        if (r["id"]!=i or r["second_look"]!=(i in planned) or
                r["use_second"] and not r["second_look"]):
            raise ValueError("invalid view selection")
        gt,mask=reference(root/"evaluation"/i)
        initial=score(row,gt,mask,dict(mode="initial"))
        for path,key in ((root,"initial_digest"),(second,"second_digest")):
            if key=="second_digest" and not r["second_look"]:
                continue
            receipt=path/"sensor"/i/"detector.json"
            if not receipt.exists() and path==second and r[key] is None and not r["use_second"]:
                r["decision"]="missing_reobservation"
                continue
            if r[key]!=read(receipt)["digest"]:
                raise ValueError("wrong observation id")
        if r["use_second"]:
            gt,mask=reference(second/"evaluation"/i)
        if (r["digest"]!=r["second_digest" if r["use_second"] else "initial_digest"]
                or (r["range_m"] is not None and not math.isclose(
                    math.dist(r["eye"],r["surface_enu"]),r["range_m"],abs_tol=1e-7))):
            raise ValueError("measurement/observation mismatch")
        verdict=score(row,gt,mask,r,initial)
        verdict.update(use_second=r["use_second"],decision=r["decision"],trigger=r["trigger"],
                       acquisition_s=costs.get(i,0.),second_ledger_id=r.get("second_ledger_id"))
        rows.append(verdict)
    report=dict(modes={"R6":metrics(rows)},base=r["base"],
                first_plan=hashlib.sha256((root/"plan.json").read_bytes()).hexdigest(),
                additional_plan=hashlib.sha256((second/"plan.json").read_bytes()).hexdigest(),
                requested=len(planned),used=sum(r["use_second"] for r in rows),
                missing=sum(r["decision"]=="missing_reobservation" for r in rows),
                additional_model_s=sum(r["second_s"] or 0. for r in rows),
                acquisition_s=sum(costs.values()),shift_m=sum(r["shift_m"] for r in rows))
    out.mkdir(exist_ok=True,parents=True)
    write_json(out/"summary.json",report)
    write_json(out/"rows.json",rows)
    print(report)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    for v in ("root","requests","second"):
        p.add_argument(v,type=Path)
    p.add_argument("--decisions",type=Path)
    p.add_argument("--out",type=Path)
    a=p.parse_args()
    if a.out:
        verify(a.root,a.second,a.decisions,a.out)
    else:
        process(a.second,itinerary(a.root,a.requests))
