"""Secondary descriptive analyses. No runtime imports by a policy or launcher."""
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
    if dest is not None:
        for name,rows in [("decomposition",breakdown),("entry_pairs",phases),("prior_outcomes",prior),
                           ("efficiency",efficiency),("semantic_scores",ranked)]:
            write_csv(dest/(name+".csv"),rows)
    return dict(decomposition=breakdown,entry_pairs=phases,efficiency=efficiency,history=prior,scores=ranked)
