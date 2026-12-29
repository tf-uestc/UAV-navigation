"""Secondary descriptive analyses. No runtime imports by a policy or launcher."""
from collections import Counter, defaultdict
from itertools import combinations
from math import dist
from statistics import mean, median

import numpy as np

from .audit import require,write_csv
from .stats import rate


def decompose(a,b):
    """Exact symmetric decomposition of the product E * P(success | entry).

    a and b are counts on the common subset (size, entered, stopped in time).
    It is a descriptive identity, not an intervention estimate.
    """
    n,visits,sr=a
    m,visits1,sr1=b
    require(n==m and 0<=sr<=visits<=n and 0<=sr1<=visits1<=n and n>0,"invalid outcome counts")
    q0,q1=rate(sr,visits),rate(sr1,visits1)
    entry=conversion=None
    if q0 is not None and q1 is not None:
        entry=(visits1-visits)*(q0+q1)/(2*n)
        conversion=(visits+visits1)*(q1-q0)/(2*n)
        require(abs((sr1-sr)/n-entry-conversion)<1e-10,"inconsistent decomposition")
    return dict(n=n,entered0=visits,entered1=visits1,sr0=sr,sr1=sr1,conversion0=q0,conversion1=q1,
            entry_component=entry,conversion_component=conversion,delta_sr=(sr1-sr)/n)


def subset(rows):
    n=len(rows)
    return n,sum(x["osr"] for x in rows),sum(x["sr"] for x in rows)


def overlap(rows):
    """Classify by the measured overlap of each entire attempt with three slots.

    A longer trajectory has more opportunity to encounter another worker.
    This is a load diagnostic only, never an outcome filter or a causal test.
    """
    records=[]
    for arm in ["all"]+sorted(set(x["arm"] for x in rows)):
        cases=[x for x in rows if arm=="all" or x["arm"]==arm]
        require(all(0<=x["three_share"]<=1 for x in cases),"invalid overlap")
        for name,test in (("none",lambda f:f==0), ("minority",lambda f:0<f<.5),
                          ("majority",lambda f:f>=.5)):
            group=[x for x in cases if test(x["three_share"])]
            if not group:
                continue
            plans=sum(x["plans"] for x in group)
            timed=sum(x["solver_failures"].get("planner_timeout",0) for x in group)
            unknown=sum(x["solver_failures"].get("unknown_trajectory",0) for x in group)
            drops=sum(x["dropped"] for x in group)
            accepted=sum(x["depth_frames"] for x in group)
            records.append(dict(arm=arm,share=name,n=len(group),success=sum(x["sr"] for x in group),
                planner_end=sum(x["failure"]=="planner" for x in group),
                overlap=mean(x["three_share"] for x in group),wall_median_s=median(x["wall_s"] for x in group),
                plans=plans,timeout=timed,unknown=unknown,timeout_rate=rate(timed,plans),
                unknown_rate=rate(unknown,plans),depth_frames=accepted,depth_dropped=drops,
                drop_rate=rate(drops,accepted+drops),control_gap_p90_s=float(np.percentile(
                    [x["max_control_gap_s"] for x in group],90))))
    require(sum(r["n"] for r in records if r["arm"]=="all")==len(rows),"exposure coverage")
    return records


def first_observations(steps):
    """Exploratory, matched first surveys before the policies move apart.

    Use candidate sets only for matching. No target labels, model replies or
    task outcomes enter the geometry threshold. This does not guarantee pixel
    equality between independently started simulations.
    """
    arms=("A4","P1","P3")
    lookup={k:{} for k in arms}
    for s in steps:
        if s["arm"] not in arms or s["step"]!="step-000":
            continue
        group=lookup[s["arm"]]
        require(s["episode"] not in group,"duplicate first survey")
        group[s["episode"]]=s
    tasks=sorted(set.intersection(*(set(by) for by in lookup.values())))
    common=[]
    similar=[]
    for i in tasks:
        batch=[lookup[k][i] for k in arms]
        if not all(r["opportunity"] for r in batch):
            continue
        common.append(i)
        maps=[{q["id"]:(q["x"],q["y"]) for q in s["options"]} for s in batch]
        require(all(m and len(m)==len(s["options"]) for m,s in zip(maps,batch)), "candidate ids")
        if all(a.keys()==b.keys() and all(dist(a[j],b[j])<=.5 for j in a)
               for a,b in combinations(maps,2)):
            similar.append(i)
    out=[]
    for category,ids in (("offered",common),("near",similar)):
        if not ids:
            continue
        for k in arms:
            st=[lookup[k][i] for i in ids]
            fields="first_valid first_null retry reject model_move score_move geometric_move approach look moved"
            out.append(dict(arm=k,subset=category,n=len(st),episodes=ids,
                excluded=sorted(set(tasks)-set(ids)),common_survey_n=len(tasks),
                gained=[i for i in ids if lookup[k][i]["first_valid"]>lookup["A4"][i]["first_valid"]],
                lost=[i for i in ids if lookup[k][i]["first_valid"]<lookup["A4"][i]["first_valid"]],
                picked_moved=sum(x["moved"] and (x["model_move"] or x["score_move"]) for x in st),
                **{f:sum(s[f] for s in st) for f in fields.split()}))
    return out


def planning_actions(rows,steps):
    """Count one terminal reason per flight and keep partial motion visible.

    A visit may receive many replans. The denominator is the issued high-level
    action, not the raw number of requests submitted to EGO.
    """
    by_job=defaultdict(list)
    for s in steps:
        by_job[s["job_id"]].append(s)
    counts=defaultdict(Counter)
    kinds={"explore":"常规候选航点","approach":"接近复核位置","recovery":"接管后移动",
           "other":"其他规划环节"}
    for r in rows:
        events=by_job[r["job_id"]]
        require(sum(s["plans"] for s in events)==r["plans"],"unassigned plan request")
        for i,s in enumerate(events):
            end=i==len(events)-1 and r["failure"]=="planner"
            if s["action"]!="visit":
                if not (end or s["plans"]):
                    continue
                kind="other"
            else:
                kind="recovery" if s["triggered"] else "approach" if s["approach"] else "explore"
            for arm in ("all",r["arm"]):
                c=counts[arm,kind]
                c.update(n=1,plans=s["plans"],moved=s["moved"],splines=s["splines"])
                if end:
                    cause={"planner_timeout":"timeout","unknown_trajectory":"unknown",
                           "spline_outside_limits":"limits"}.get(r["detail"],"other_end")
                    c.update([cause])
                    c.update(ended=1,earlier_motion=s["moved"],ever_entered=r["osr"],
                             ended_inside=int(r["dts"]<=20.))
    data=[]
    fields="n plans moved splines ended earlier_motion ever_entered ended_inside timeout unknown limits other_end"
    for arm in ["all"]+sorted({r["arm"] for r in rows}):
        for kind,name in kinds.items():
            c=counts.get((arm,kind))
            if c:
                data.append(dict(arm=arm,kind=kind,name=name,**{k:c[k] for k in fields.split()},
                                 end_per_action=rate(c["ended"],c["n"])))
    require(sum(r["ended"] for r in data if r["arm"]=="all")==
            sum(r["failure"]=="planner" for r in rows),"unassigned planning termination")
    return data


def summary(d,dest=None):
    arms=list(d["totals"])
    by={(r["arm"],r["episode"]):r for r in d["rows"]}
    breakdown=[]
    prior=[]
    phases=[]
    for x in d["tests"]:
        b,k=x["base"],x["arm"]
        common=sorted(i for a,i in by if a==k and (b,i) in by)
        left=[by[b,i] for i in common]
        right=[by[k,i] for i in common]
        breakdown.append(dict(base=b,arm=k,**decompose(subset(left),subset(right))))
        for condition,test in (
              ("enters_only_after",lambda u,v:not u["osr"] and v["osr"]),
              ("enters_only_before",lambda u,v:u["osr"] and not v["osr"]),
              ("enters_both",lambda u,v:u["osr"] and v["osr"]),
              ("enters_neither",lambda u,v:not u["osr"] and not v["osr"])):
            ids=[i for i in common if test(by[b,i],by[k,i])]
            phases.append(dict(base=b,arm=k,category=condition,n=len(ids),
               success0=sum(by[b,i]["sr"] for i in ids),success1=sum(by[k,i]["sr"] for i in ids),episodes=ids))
    efficiency=[]
    for k in arms:
        if k=="A4-fixed":
            continue
        rows=[x for x in d["rows"] if x["arm"]==k]
        for condition in ("success","entered_no_stop","outside","invalid_reply","continuous_A4_planner"):
            selected=[]
            for x in rows:
                old=by["A4-fixed",x["episode"]]
                if {"success":old["sr"],"entered_no_stop":old["osr"] and not old["sr"],
                    "outside":not old["osr"],"invalid_reply":old["failure"]=="invalid_reply",
                    "continuous_A4_planner":by.get(("A4",x["episode"]),{}).get("failure")=="planner"}[condition]:
                    selected.append(x)
            n,e,s=subset(selected)
            prior.append(dict(arm=k,group=condition,n=n,entered=e,success=s,rate=rate(s,n)))
        efficiency.append(dict(arm=k,n=len(rows),
            median_wall_s=median(x["wall_s"] for x in rows),q90_wall_s=float(np.percentile([x["wall_s"] for x in rows],90)),
            latency_per_call_s=rate(sum(x["model_seconds"] for x in rows),sum(x["vlm_calls"] for x in rows)),
            model_share=rate(sum(x["model_seconds"] for x in rows),sum(x["wall_s"] for x in rows)),
            proposal_calls=sum(x["proposal_calls"] for x in rows),verifier_calls=sum(x["verifier_calls"] for x in rows),
            motion_trials=sum(bool(x["bsplines"]) for x in rows),three_slot_fraction=mean(x["three_share"] for x in rows)
                  if all("three_share" in x for x in rows) else None,
            odometry_m=mean(x["odometry_path_m"] for x in rows),
            path_delta_m=mean(x["path_m"]-x["odometry_path_m"] for x in rows)))
    ranked=[]
    for k in arms:
        batch=[s for s in d["steps"] if s["arm"]==k and s["scores"]]
        for tag,eligible in (("scored",batch),("throttled",[s for s in batch if s["look"]]),
                 ("selected",[s for s in batch if s["score_move"]]),
                 ("changed",[s for s in batch if s["score_changed"]])):
            if not eligible:
                continue
            confidence=[sorted(s["scores"].values(),reverse=True) for s in eligible]
            gap=[v[0]-v[1] for v in confidence if len(v)>1]
            move=[s for s in eligible if s["moved"]]
            ranked.append(dict(arm=k,subset=tag,n=len(eligible),mean_max=mean(v[0] for v in confidence),
                    n_at_least_two=len(gap),median_gap=median(gap) if gap else None,
                    ties=sum(abs(v)<1e-9 for v in gap),motion=len(move),
                    n_closer=sum(s["net_progress_m"]>0 for s in move),
                    avg_closer_m=mean(s["net_progress_m"] for s in move) if move else None))
    live=[x for x in d["rows"] if x["arm"]!="A4-fixed"]
    planning=planning_actions(live,d["steps"])
    starts=first_observations(d["steps"])
    burden=overlap([x for x in live if "three_share" in x])
    if dest is not None:
        for name,rows in [("decomposition",breakdown),("entry_pairs",phases),("prior_outcomes",prior),
                         ("efficiency",efficiency),("semantic_scores",ranked),("overlap",burden),
                         ("planning_actions",planning),("first_observations",starts)]:
            write_csv(dest/(name+".csv"),rows)
    return dict(decomposition=breakdown,entry_pairs=phases,efficiency=efficiency,history=prior,
                scores=ranked,overlap=burden,planning_actions=planning,first_observations=starts)
