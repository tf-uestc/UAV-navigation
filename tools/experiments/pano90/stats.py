"""Paired analyses. Run after audit.py; statistics never feed back into a trial."""
import argparse
from collections import Counter, defaultdict
import heapq
import json
import math
from pathlib import Path
from statistics import mean, median
import numpy as np

from audit import records, read, lines, table, save, REPO, require

METRICS = ("sr","osr","dts","spl","steps","turns","path_m","elapsed_s","vlm_calls","estimated_cny")
CAUSES = ("collision","wrong_stop","no_site","schema_failure","step_limit","call_limit")
HISTORY = REPO/"docs/uav-on/cabinlake/episodes.csv"


def wilson(s,n):
    z=1.95996398454
    p=s/n
    mid=(p+z*z/(2*n))/(1+z*z/n)
    radius=z*math.sqrt(p*(1-p)/n+z*z/(4*n*n))/(1+z*z/n)
    return max(0.,mid-radius), min(1.,mid+radius)


def exact(a,b):
    n=a+b
    return min(1., 2*sum(math.comb(n,k) for k in range(min(a,b)+1))/2**n)


def averaged(items):
    out={k:mean(float(i[k]) for i in items) for k in METRICS}
    out.update(n=len(items),success=sum(int(i["sr"]) for i in items))
    out["low"],out["high"]=wilson(out["success"],len(items))
    return out


def details(rows):
    def total(key):
        return sum(float(r[key]) for r in rows)
    def ratio(a,b):
        return a/b if b else None
    wins=[r for r in rows if int(r["sr"])]
    out=averaged(rows)
    out.update(success_s=mean(float(i["elapsed_s"]) for i in wins) if wins else None,
               turn_budget=ratio(total("turns"),len(rows)*150),
               sweep_budget=ratio(total("scan_steps"),len(rows)*150),
               search_failure=sum(r["cause"] in ("step_limit","no_site","call_limit") for r in rows)/len(rows),
               no_detection=sum(r["first_view"]=="" for r in rows)/len(rows),
               turn_fraction=ratio(total("turns"),total("steps")),
               complete_sweep_steps=total("scan_steps"), sweep_fraction=ratio(total("scan_steps"),total("steps")),
               observations=total("observations")/len(rows),
               latency_s=ratio(total("api_seconds"),total("vlm_calls")),
               api_seconds=total("api_seconds"),input_tokens=total("input_tokens"),output_tokens=total("output_tokens"),
               cached_tokens=total("cached"),api_cny=total("estimated_cny"),calls=total("vlm_calls"),
               feedback=total("feedback"),rear_first=total("rear_first"),rear_first_fraction=total("rear_first")/len(rows),
               entered=total("entered"), stop_given_entry=ratio(len(wins),total("entered")),
               true_stop_given_osr=ratio(len(wins),total("osr")),
               median_s=median(float(r["elapsed_s"]) for r in rows))
    for cause in CAUSES:
        out[cause]=sum(r["cause"]==cause for r in rows)/len(rows)
    return out


def paired(rows):
    by={(r["episode_id"],r["policy"]):r for r in rows}
    ids=sorted({k for k,p in by if (k,"A") in by and (k,"D") in by},key=int)
    pairs=[]
    for k in ids:
        a,d=by[k,"A"],by[k,"D"]
        flag={("1","1"):"both",("1","0"):"A_only",("0","1"):"D_only",("0","0"):"neither"}[a["sr"],d["sr"]]
        item=dict(episode=k,name=a["name"],pair=flag,start_m=a["start_m"],angle=a["angle"],size=a["size"])
        for p,row in (("A",a),("D",d)):
            item.update({p+"_"+field:row[field] for field in METRICS+("cause","first_view","folder")})
        pairs.append(item)
    if not pairs:
        return [],{}
    counts=Counter(i["pair"] for i in pairs)
    rng=np.random.default_rng(42)
    samples=rng.integers(0,len(ids),size=(20000,len(ids)))
    delta={}
    for field in METRICS:
        vals=np.asarray([float(i["D_"+field])-float(i["A_"+field]) for i in pairs])
        low,high=np.percentile(vals[samples].mean(axis=1),[2.5,97.5])
        delta[field]=dict(mean=float(vals.mean()),lo=float(low),hi=float(high))
    return pairs,dict(n=len(pairs),pairs={k:counts[k] for k in ("both","A_only","D_only","neither")},
                      exact_p=exact(counts["A_only"],counts["D_only"]),D_minus_A=delta)


def dispatch(root,rows,price):
    attempts=records(root/"attempts.csv")
    events=list(lines(root/"events.jsonl"))
    samples=list(lines(root/"samples.jsonl"))
    sessions=[]
    for i,e in enumerate(events):
        if e["event"]=="session":
            sessions.append([e["t"],None,e["capacity"]])
        if e["event"]=="end":
            sessions[-1][1]=e["t"]
    for i,s in enumerate(sessions):
        if s[1] is None:
            end=sessions[i+1][0] if i+1<len(sessions) else float("inf")
            s[1]=max([s[0]]+[x["time"] for x in samples if s[0]<=x["time"]<end])
    seconds=sum(end-start for start,end,_ in sessions)
    span=sessions[-1][1]-sessions[0][0]
    workers=[]
    for slot in sorted(set(r["slot"] for r in attempts)):
        at=[r for r in attempts if r["slot"]==slot]
        t=sum(float(r["duration"]) for r in at if r["duration"])
        available=0
        ends=[float(r["ended"]) for r in at if r["ended"]]
        for start,end,cap in sessions:
            if int(slot)>cap:
                continue
            retire=min([e["t"] for e in events if e["event"]=="decrease" and e["capacity"]<int(slot)
                        and start<=e["t"]<=end]+[end])
            available+=max([retire]+[s for s in ends if start<=s<=end])-start
        engines=[e for e in events if e["event"]=="engine" and str(e["slot"])==slot]
        workers.append(dict(slot=slot,n=sum(i["slot"]==slot for i in rows),attempts=len(at),
                            occupied_s=t,available_s=available,idle_s=available-t,
                            utilization=t/available if available else None,
                            restarts=max(0,len(engines)-sum(any(s<=e["t"]<=f for e in engines)
                                                      for s,f,_ in sessions))))
    # Same observed work durations. Compare a blocking, 3-wide barrier and list scheduling.
    durations=[float(a["duration"]) for a in attempts if a["duration"] and a["state"]=="COMPLETED"]
    static=sum(max(durations[i:i+3]) for i in range(0,len(durations),3))
    heap=[0.,0.,0.]
    for d in durations:
        heapq.heapreplace(heap,heap[0]+d)
    dynamic=max(heap)
    resources=[]
    for start,end,_ in sessions:
        bucket=[r for r in samples if start<=r["time"]<=end]
        for i,r in enumerate(bucket):
            resources.append(dict(t=r["time"],weight_s=max(0,(bucket[i+1]["time"] if i+1<len(bucket) else end)-r["time"]),
                                  concurrency=len(r["active"]),completed=r["completed"],success=r["success"],
                                  tokens=r["tokens"],**r["resources"]))
    def weighted(name):
        a=[(r[name],r["weight_s"]) for r in resources if name in r and r["weight_s"]>0]
        return sum(v*t for v,t in a)/sum(t for v,t in a) if a else None
    summary=dict(sessions=sessions,workers=workers,dispatch_s=seconds,span_s=span,
                 avg_gpu=weighted("gpu_pct"),avg_cpu=weighted("cpu_pct"),
                 peak_mib=max((s.get("vram_mib",0) for s in resources),default=0),
                 peak_cpu=max((s.get("cpu_pct",0) for s in resources),default=0),
                 hourly_price=price,dispatch_cny=seconds*price/3600,span_cny=span*price/3600,
                 per_hour=len(rows)*3600/seconds,attempts=len(attempts),
                 infra=sum(a["state"]=="INFRA_ERROR" for a in attempts),
                 retries=sum(int(a["n"])>1 for a in attempts),
                 recovered=sum(int(a["n"])>1 and a["state"]=="COMPLETED" for a in attempts),
                 projected_batch_s=static,projected_dynamic_s=dynamic,projected_saving_cny=(static-dynamic)*price/3600,
                 api_cny=sum(b["estimated_cny"] for f in (root/"raw").glob("*/*/billing.jsonl") for b in lines(f)))
    summary["per_task_cny"]=(summary["dispatch_cny"]+summary["api_cny"])/len(rows)
    summary["per_task_gpu_cny"]=summary["dispatch_cny"]/len(rows)
    summary["restarts"]=sum(w["restarts"] for w in workers)
    summary["downgrades"]=[e for e in events if e["event"]=="decrease"]
    return summary,resources

def analyze(root,dest,price):
    rows=records(dest/"episodes.csv")
    frozen=records(HISTORY)
    subset={r["episode_id"] for r in frozen}
    require(len(subset)==20 and len(frozen)==80,"history")
    groups=[]
    tests={}
    for cohort,members in (("all",rows),("outside",[r for r in rows if r["start_inside"]=="False"]),
                           ("historical",[r for r in rows if r["episode_id"] in subset])):
        for arm in "AD":
            data=[r for r in members if r["policy"]==arm]
            if data:
                groups.append(dict(cohort=cohort,group=arm+"4-90",**details(data)))
        pairs,tests[cohort]=paired(members)
        table(dest/("paired-"+cohort+".csv"),pairs)
    table(dest/"summary.csv",groups)
    save(dest/"paired.json",tests)
    historical=[]
    for name in ("A4","D4","A8","D8"):
        data=[r for r in frozen if r["group"]==name]
        if len([r for r in groups if r["cohort"]=="historical" and r["n"]==20])==2:
            historical.append(dict(group=name,**averaged(data)))
    if historical:
        keys=list(historical[0].keys())
        historical.extend([{k:r[k] for k in keys} for r in groups if r["cohort"]=="historical"])
        table(dest/"historical.csv",historical)
    else:
        print("Waiting for the complete 20-task historical cohort")
    categories=[]
    for dimension in ("direction","distance_bin","size","name"):
        for value in sorted({r[dimension] for r in rows}):
            for arm in "AD":
                data=[r for r in rows if r[dimension]==value and r["policy"]==arm]
                if data:
                    categories.append(dict(dimension=dimension,value=value,group=arm+"4-90",**details(data)))
    table(dest/"categories.csv",categories)
    schedule,samples=dispatch(root,rows,price)
    save(dest/"scheduler.json",schedule)
    table(dest/"resources.csv",samples)
    table(dest/"workers.csv",schedule["workers"])
    print("Paired",tests["all"]["pairs"],"exact p",tests["all"]["exact_p"])


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("root",type=Path)
    p.add_argument("dest",type=Path)
    p.add_argument("--hourly",type=float,required=True)
    args=p.parse_args()
    analyze(args.root,args.dest,args.hourly)
