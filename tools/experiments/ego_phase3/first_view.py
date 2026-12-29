"""Post hoc first-observation diagnostic. Never imported by the queue or navigation pipeline."""
from collections import defaultdict
import math

from tools.experiments.ego_report.audit import read,require
from .cohort import ARMS,TASKS


def request_summary(first):
    """Compare exact client payloads only. Do not export fingerprints or text."""
    def item(file,code):
        if not file.exists():
            return None
        record=read(file)
        key=record[code]
        require(isinstance(key,str) and len(key)==64,"missing request fingerprint")
        views=record.get("outgoing_image_hashes",[])
        if code=="hash":
            require(len(views)==4 and all(len(v)==64 for v in views),"unverified first image count")
        return (record["prompt"],key,views)
    return {kind:item(first/name,field) for kind,name,field in (
        ("proposal","cloud-1.json","input_sha256"),("verifier","verify-1.json","hash"))}


def compare_inputs(x,y):
    result={}
    for key in ("proposal","verifier"):
        a,b=x[key],y[key]
        available=a is not None and b is not None
        result[key+"_available"]=int(available)
        result[key+"_identical_text"]=int(a[0]==b[0]) if available else None
        result[key+"_identical_input"]=int(a[1]==b[1]) if available else None
        if key=="verifier":
            result["identical_views"]=sum(l==r for l,r in zip(a[2],b[2])) if available else None
    return result


def paired_inputs(rows,roots,tests,pairs):
    observations={}
    for r in rows:
        base=roots[r["period"]]/r["folder"]
        attempt,=base.glob("CabinLake/*/*/*/mission/*/attempt-*")
        observations[r["job_id"]]=request_summary(attempt/"step-000")
    for t in tests:
        subset=[r for r in pairs if r["base"]==t["base"] and r["arm"]==t["arm"]]
        require(len(subset)==len(TASKS),"missing first-input comparison")
        for r in subset:
            r.update(compare_inputs(*(observations["%s-%02d"%(r[arm],r["episode"])]
                                      for arm in ("base","arm"))))
        for name in ("proposal","verifier"):
            for suffix in ("available","identical_text","identical_input"):
                key=name+"_"+suffix
                t[key]=sum((r[key] or 0) for r in subset)
        t["all_views_identical"]=sum(r["identical_views"]==4 for r in subset)


def initial(step,targets):
    """Use physical acquisition point plus a relative horizontal displacement.

    Keep altitude fixed. This is not an evaluation of the feasibility, visibility
    or eventual success of a hypothetical path. Intermediate detours can help.
    """
    x,y,z=step["telemetry"]
    distance=lambda p:min(math.dist(p,q) for q in targets)
    original=distance((x,y,z))
    choices=[]
    valid=bool(step["issued"]) and step["source"] in ("direct","score","geometry") and step["action"]=="visit"
    for opt in step["options"]:
        rel=(opt["x"]-step["x"],opt["y"]-step["y"])
        choices.append(dict(site=opt["id"],dx=rel[0],dy=rel[1],gain=opt["gain"],path_m=opt["path_m"],
             delta_m=original-distance((x+rel[0],y+rel[1],z)),selected=valid and opt["id"]==step["site"],
             model=opt["id"]==step["model_site"],score=(step["scores"] or {}).get(opt["id"])))
    chosen=[r for r in choices if r["selected"]]
    require(len(chosen)<=1,"duplicate candidate")
    chosen=chosen[0] if chosen else None
    best=max((v["delta_m"] for v in choices),default=None)
    gain=max((v["gain"] for v in choices),default=None)
    return dict(job_id=step["job_id"],arm=step["arm"],episode=step["episode"],source=step["source"],
                step=step["step"],num=len(choices),action=("approach" if step["source"]=="approach"
                                                        else step["action"]),first_d_m=original,
                first_site=step.get("first_site"),model_site=step["model_site"],
                proposal_target=step.get("proposal_target"),verified=step.get("verified"),
                verified_view=step.get("view") if step.get("verified") else None,
                issued=step["issued"],compared=int(bool(chosen)),choice=chosen["site"] if chosen else None,
                highest_gain=int(bool(chosen) and chosen["gain"]==gain),assigned=bool(valid),
                best_m=best,chosen_m=chosen["delta_m"] if chosen else None,
                exists_closer=int(best is not None and best>=1.),
                chosen_closer=int(bool(chosen) and chosen["delta_m"]>=1.),
                chosen_farther=int(bool(chosen) and chosen["delta_m"]<=-1.),
                candidate_gap=int(bool(chosen) and best>=1. and chosen["delta_m"]<=-1.),
                actual_m=step["net_progress_m"],choices=choices)


def compare(a,b):
    left={x["site"]:x for x in a["choices"]}
    right={x["site"]:x for x in b["choices"]}
    if set(left)!=set(right) or not left or not (a["compared"] and b["compared"]):
        return None
    delta=max(math.hypot(left[k]["dx"]-right[k]["dx"],left[k]["dy"]-right[k]["dy"]) for k in left)
    return a["choice"]==b["choice"] if delta<=.75 else None


def first_observations(steps,subjects,rows=None):
    candidates=defaultdict(list)
    for step in steps:
        if step["arm"] in ARMS:
            candidates[step["job_id"]].append(step)
    records=[initial(min(v,key=lambda x:x["step"]),subjects[str(v[0]["episode"])]["target"])
             for _,v in sorted(candidates.items()) if v]
    store={(r["episode"],r["arm"]):r for r in records}
    require(len(records)==len(store) and all(r["step"]=="step-000" for r in records),"missing initial observation")
    totals={}
    for k in ARMS:
        group=[r for r in records if r["arm"]==k]
        totals[k]={"n":len(group),**{f:sum(r[f] for r in group)for f in (
                    "compared","highest_gain","exists_closer","chosen_closer","chosen_farther","candidate_gap")}}
    agreement=[]
    actions=[]
    outcomes={(v["episode"],v["arm"]):v["sr"] for v in (rows or [])}
    for a,b in [("F1","L1"),("F3","L3"),("F1","F3"),("L1","L3")]:
        vals={i:compare(store[i,a],store[i,b]) for i in TASKS if (i,a)in store and (i,b) in store}
        group=[]
        for i,equal_site in vals.items():
            x,y=store[i,a],store[i,b]
            emitted=bool(x["issued"] and y["issued"])
            if not emitted:
                relation="missing"
            elif x["action"]!=y["action"]:
                relation="different_action"
            elif x["action"]=="visit" and equal_site is not None:
                relation="same_site" if equal_site else "different_site"
            elif x["action"]=="visit":
                relation="layout_or_approach"
            else:
                relation="same_action_type"
            changed=relation in ("different_action","different_site")
            delta=outcomes[i,b]-outcomes[i,a] if (i,b)in outcomes and (i,a)in outcomes else None
            group.append(dict(base=a,arm=b,episode=i,action_a=x["action"],action_b=y["action"],
                              model_a=x["model_site"],model_b=y["model_site"],
                              verified_a=x["verified"],verified_b=y["verified"],
                              verified_changed=int(emitted and {x["verified"],y["verified"]}=={0,1}),
                              site_a=x["choice"],site_b=y["choice"],relation=relation,
                              different_initial=int(changed),success_delta=delta))
        actions.extend(group)
        agreement.append(dict(a=a,b=b,applicable=sum(x is not None for x in vals.values()),
                              same=sum(x is True for x in vals.values()),
                              different=[i for i,v in vals.items() if v is False],
                              action_changed=[r["episode"] for r in group if r["relation"]=="different_action"],
                              verification_changed=[r["episode"] for r in group if r["verified_changed"]],
                              flipped=[r["episode"] for r in group if r["success_delta"]],
                              flipped_and_changed=[r["episode"] for r in group if r["success_delta"]
                                                   and r["different_initial"]]))
    return dict(trials=records,totals=totals,paired=agreement,actions=actions)
