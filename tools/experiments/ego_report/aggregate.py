"""Assemble a portable report dataset on Windows using sealed raw evidence only."""
import argparse
from collections import Counter, defaultdict
import json
import math
import statistics
from pathlib import Path

import numpy as np

from .audit import (trials, verify_batch, revision, read, lines, write_csv, require, enu,
                    goals, session_start, RADIUS)
from .coverage import load as masks
from .evidence import atomic, file_hash
from .historical import baseline
from .framecheck import measure, stamp_marks, collision_window
from .metrics import decorate, failure
from .stats import aggregate, compare
from . import planner_trace, short_legs

ORDER=["A4-fixed","A4","P1","P3","B1","B9"]


def slim(data):
    if isinstance(data,dict):
        return {k:slim(v) for k,v in data.items()}
    if isinstance(data,(tuple,list)):
        return [slim(v) for v in data]
    if isinstance(data,float):
        return round(data,7)
    return data


def reduce_path(trace,goal,tol=.21,mapped=None):
    """Time-aware 3-D line simplification. Keep closest approach and crossings exactly."""
    t=np.asarray([r["s"] for r in trace])
    xyz=np.asarray([enu(r["ned"]) for r in trace])
    distance=np.min([np.linalg.norm(xyz-q,axis=1) for q in goal],axis=0)
    boundaries=np.nonzero(np.diff(distance<=RADIUS))[0].tolist()
    keep={0,len(t)-1,int(np.argmin(distance)),*boundaries,*(x+1 for x in boundaries)}
    indices=sorted(keep)
    todo=list(zip(indices,indices[1:]))
    while todo:
        i,j=todo.pop()
        if j<=i+1:
            continue
        u=(t[i+1:j]-t[i])/(t[j]-t[i])
        predicted=xyz[i]+u[:,None]*(xyz[j]-xyz[i])
        error=np.sum((predicted-xyz[i+1:j])**2,axis=1)
        k=int(np.argmax(error))
        if error[k]>tol*tol:
            mid=k+i+1
            keep.add(mid)
            todo.extend([(i,mid),(mid,j)])
    return [[round(float(v),3) for v in (t[i],*xyz[i],*(mapped[i] if mapped is not None else ()))]
            for i in sorted(keep)]


def timeline(episodes):
    # Events at the same time end before a new start. Integrate occupied slot time.
    changes=sorted((t,d) for a in episodes for t,d in ((a["began"],1),(a["ended"],-1)))
    occupied=0
    prev=changes[0][0]
    seconds=defaultdict(float)
    intervals=[]
    for t,d in changes:
        if t>prev:
            seconds[occupied]+=t-prev
            intervals.append((prev,t,occupied))
        occupied+=d
        require(0<=occupied<=3,"overlapping instances")
        prev=t
    require(not occupied,"unfinished attempts")
    return seconds,intervals


def operations(root,report):
    jobs,attempts,ledger,freeze=verify_batch(root)
    stats=lines(root/"events.jsonl")
    samples=lines(root/"samples.jsonl")
    completed=[x for x in attempts if x["state"]=="COMPLETED"]
    span=attempts[0]["began"],max(x["ended"] for x in attempts)
    time_by_n,intervals=timeline(attempts)
    sent=round(sum(x["units"] for x in ledger if x["status"]=="billed")/1e7,7)
    held=round(sum(x["units"] for x in ledger if x["status"]!="billed")/1e7,7)
    covered={(x["id"], next((root/x["folder"]).glob("CabinLake/*/*/*/mission/*/attempt-*")).name)
             for x in completed}
    loose=[x for x in ledger if (x["job"],x["attempt"]) not in covered]
    extra=Counter(x["job"] for x in loose if x["status"]=="billed")
    res=[s["resources"] for s in samples if s.get("resources")]
    def capacity(key):
        vals=[s.get(key) for s in res if s.get(key) is not None]
        return dict(mean=statistics.mean(vals),max=max(vals)) if vals else {}
    costs=dict(launches=len(attempts),completed=len(completed),infra=len(attempts)-len(completed),
               requests=len(ledger),actual_cny=sent,held_cny=held,extra_calls=len(loose),
               extra_verified=sum(extra.values()),extra_by_job=dict(sorted(extra.items())),
               extra_cny=sum(r["units"] for r in loose if r["status"]=="billed")/1e7,
               states=dict(Counter(x["state"] for x in jobs)),
               warmups=sum(x["event"]=="admission" and x["delay_s"]>0 for x in stats),
               start_epoch=span[0],last_epoch=span[1],run_hours=(span[1]-span[0])/3600,
               by_slots_s=dict(time_by_n),slot_hours=sum(n*s for n,s in time_by_n.items())/3600.,
               drops=sum(x["event"]=="decrease" for x in stats),ups=sum(x["event"]=="increase" for x in stats),
               resources={k:capacity(k) for k in ("vram_mib","gpu_pct","temp_c","cpu_pct")})
    for key in ("vram_mib","gpu_pct","temp_c","cpu_pct"):
        values={n:[r["resources"][key] for r in samples if len(r["active"])==n and
                    key in r["resources"] and r["resources"][key] is not None] for n in (1,2,3)}
        costs.setdefault("load_by_slots",{})[key]={n:round(statistics.median(v),2) for n,v in values.items() if v}
    for r in completed:
        length=r["ended"]-r["began"]
        r["three_share"]=sum(max(0.,min(b,r["ended"])-max(a,r["began"])) for a,b,n in intervals if n==3)/length
    # Do not export machine names, prompt text, authorization headers or account IDs.
    write_csv(report/"attempts.csv",[{k:r[k] for k in ("id","n","slot","began","ended","duration",
             "state","reason","concurrency")} for r in attempts])
    write_csv(report/"invoices.csv",[dict({k:r[k] for k in ("id","job","attempt","n","status","prompt","cached",
              "completion","began","ended","digest")},cny=r["units"]/1e7) for r in ledger])
    write_csv(report/"capacity.csv",[dict(utc=r["utc"],slot_limit=r["workers"],active=len(r["active"]),
               completed=r["states"].get("COMPLETED",0),**r["resources"]) for r in samples])
    atomic(report/"costs.json",slim(costs))
    return costs, {r["id"]: r for r in completed}, freeze, intervals


def subgroups(rows):
    detail=[]
    for arm in ORDER:
        group=[x for x in rows if x["arm"]==arm]
        if not group:
            continue
        for key in ("size","start_inside","split"):
            levels=sorted(set(str(r[key]) for r in group))
            for value in levels:
                records=[x for x in group if str(x[key])==value]
                if not records:
                    continue
                detail.append(dict(arm=arm,stratum=key,value=value,n=len(records),
                              success=sum(r["sr"] for r in records),sr=statistics.mean(r["sr"] for r in records),
                              spl=statistics.mean(r["spl"] for r in records),
                              path_m=statistics.mean(r["path_m"] for r in records)))
    return detail


def make(workspace,dataset,out,partial=False,grid=None,planner=None):
    root=out/"raw"
    target=out/("audit/preview" if partial else "summary")
    target.mkdir(parents=True,exist_ok=True)
    historical=baseline(workspace,dataset)
    prior={r["episode"]:r for r,_ in historical}
    tracks={r["job_id"]:[[n,round(x,3),round(y,3),round(z,3)] for n,x,y,z in path] for r,path in historical}
    for r in prior.values():
        r["failure"],r["detail"]=failure(r["reason"],r["sr"],[])
    if not partial:
        operations_log,attempts,freeze,intervals=operations(root,target)
        coverage=masks(grid or (out/"bundles/masks.xz"))
        diagnostics=planner_trace.load(planner or (out/"bundles/planner.xz"))
        require(set(diagnostics)==set(attempts),"missing or extra planner log")
    else:
        operations_log,attempts,intervals={},{},[]
        freeze=read(root/"winner.json") if (root/"winner.json").exists() else None
        coverage=masks(grid) if grid else {}
        diagnostics=planner_trace.load(planner) if planner else {}
    winner=(freeze or {}).get("winner")
    rows=list(prior.values())
    steps=[]
    subjects={}
    plan_events=[]
    transforms=[]
    contacts=[]
    for row,task,a,ev,tr in trials(root,dataset,partial):
        key=row["job_id"]
        record=prior[row["episode"]]
        coords=[enu(t) for t in goals(task)]
        subjects[row["episode"]]=dict(name=task["true_name"],target=coords,
               origin=enu(task["start_pose"]["start_position"]),distance=row["task_m"],size=record["size"])
        history=decorate(row,task,a,ev,tr,coverage.get(key,{}),record)
        offsets,mapped=measure(ev,tr,coords)
        stamp_marks(history,coords)
        offsets["gap_disagreement"]=int((offsets["estimated_final_gap_m"]<=RADIUS)!=(row["dts"]<=RADIUS))
        offsets["sync_max_s"]=max((s["sync_s"] for s in history if s["sync_s"] is not None),default=None)
        row.update(offsets)
        if row["collision"]:
            segment=history[-1] if history else {}
            contacts.append(dict(job_id=key,arm=row["arm"],episode=row["episode"],slot=row["slot"],
                        triggered=row["triggered"],source=segment.get("source","none"),
                        last_survey_delay_s=(tr[-1]["s"]-segment["capture_s"] if segment else None),
                        path_m=row["path_m"],dts=row["dts"],closest_m=row["closest_m"],
                        **collision_window(ev,tr)))
        transforms.append(dict(job_id=key,arm=row["arm"],episode=row["episode"],path_m=row["path_m"],
                               reason=row["reason"],dts=row["dts"],**offsets))
        if not partial:
            require(key in coverage and all(x["step"] in coverage[key] and x.get("grid_center")
                                          for x in history if x["issued"]),
                    key+" missing masks")
            row.update(total_s=attempts[key]["duration"],three_share=attempts[key]["three_share"])
        times=session_start(ev,tr)
        row["settling_s"]=sum(e["seconds"] for e in ev if e["event"]=="startup_extension")
        row["solver_failures"]=dict(Counter(x.get("reason","unspecified") for x in ev
                                             if x["event"]=="plan" and not x["ok"]))
        plan_events.extend(short_legs.requests(row,a,ev,times,diagnostics.get(key),intervals))
        tracks[key]=reduce_path(tr,coords,mapped=mapped)
        steps.extend(history)
        rows.append(row)
    live=[r for r in rows if r["arm"]!="A4-fixed"]
    if not partial:
        require(len(live)==len(attempts)==len(coverage),"disagreeing row count")
        require(sum(x["vlm_calls"] for x in live)+operations_log["extra_calls"]==operations_log["requests"],
                "missing model receipts")
        require(abs(sum(x["cost_cny"] for x in live)+operations_log["extra_cny"]-operations_log["actual_cny"])<1e-6,
                "unattributed spend")
    totals={arm:aggregate([r for r in rows if r["arm"]==arm]) for arm in ORDER}
    totals={k:v for k,v in totals.items() if v["n"]}
    tests,differences=compare(rows,winner)
    write_csv(target/"historical.csv",list(prior.values()))
    write_csv(target/"trials.csv",live)
    write_csv(target/"observations.csv",steps)
    write_csv(target/"plans.csv",plan_events)
    bands=short_legs.breakdown(plan_events,[k for k in totals if k!="A4-fixed"])
    write_csv(target/"short_legs.csv",bands)
    near=short_legs.interpretation(plan_events,bands)
    if not partial:
        require(bands[0]["checks"]==bands[0]["message_rows"] and
                bands[0]["terminal"]==sum(r["detail"]=="planner_timeout" for r in live),
                "inconsistent planner log pairing")
    write_csv(target/"alignment.csv",transforms)
    write_csv(target/"collisions.csv",contacts)
    write_csv(target/"groups.csv",list(totals.values()))
    write_csv(target/"contrasts.csv",tests)
    write_csv(target/"pairs.csv",differences)
    write_csv(target/"strata.csv",subgroups(rows))
    failures=[dict(arm=k,category=cause,detail=detail,n=n) for k in totals
              for (cause,detail),n in Counter((r["failure"],r["detail"]) for r in rows
                    if r["arm"]==k and not r["sr"]).most_common()]
    write_csv(target/"failures.csv",failures)
    audit=dict(sealed=len(live),fixed=len(prior),revision=revision(),final=not partial,
               paired_winner=winner,complete_matrix=len(live)==255,
               scores_recomputed=len(live)+len(prior),samples=sum(x["samples"] for x in live),
               max_gap_s=max((r["max_gap_s"] for r in live),default=None),
               calls_verified=sum(x["verified_calls"] for x in live),
               setup_checked=sum(x["setup_checked"] for x in live),
               setup_episodes=sorted({x["episode"] for x in live if x["setup_site"]}),
               setup_returns=sum(x["setup_hover"] for x in live),
               old_contacts=sum(x["setup_contact_age_s"] is not None for x in live),
               start_max_m=max((r["start_error_m"] for r in live),default=None),
               start_max_deg=max((r["yaw_error_deg"] for r in live),default=None),
               depth_frames=sum(x["depth_frames"] for x in live),bsplines=sum(x["bsplines"] for x in live),
               evidence=[dict(file=p.name,sha256=file_hash(p),bytes=p.stat().st_size)
                         for p in sorted((out/"bundles").glob("*")) if p.is_file()])
    atomic(target/"validation.json",slim(audit))
    packet=dict(totals=totals,tests=tests,winner=winner,freeze=freeze,ops=operations_log,contacts=contacts,near=near,
                audit=audit,failures=failures,subjects=subjects,rows=rows,steps=steps,tracks=tracks)
    path=target/"dataset.json"
    path.write_text(json.dumps(slim(packet),ensure_ascii=False,separators=(",",":"),allow_nan=False),encoding="utf8")
    print(json.dumps(dict(n=len(live),successes=sum(x["sr"] for x in live),steps=len(steps),
                          samples=audit["samples"],verified=audit["calls_verified"],
                          winner=winner,size=path.stat().st_size)))
    return packet


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("workspace",type=Path)
    p.add_argument("dataset",type=Path)
    p.add_argument("out",type=Path)
    p.add_argument("--partial",action="store_true")
    p.add_argument("--grid",type=Path)
    p.add_argument("--planner",type=Path)
    a=p.parse_args()
    make(a.workspace,a.dataset,a.out,a.partial,a.grid,a.planner)
