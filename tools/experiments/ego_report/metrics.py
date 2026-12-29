"""Decompose sensing, model selection, policy recovery, planning and stopping."""
import json
import math
from bisect import bisect_left
from statistics import mean

from navigation_core.perception import prompt_decision
from .audit import RADIUS, closest, enu, goals, read, require, session_start


def load(folder,filename,default=None):
    f=folder/filename
    return read(f) if f.is_file() else ({} if default is None else default)


def decoded(r):
    try:
        obj=json.loads(r.get("reply",""))
    except (ValueError,TypeError):
        return {}
    if isinstance(obj,list) and len(obj)==1:
        obj=obj[0]
    return obj if isinstance(obj,dict) else {}


def first(d,kind):
    return next((r for r in d if r["event"]==kind),{})


def rejected_fields(proposals,ids):
    """Diagnose a missing auxiliary array using an in-memory copy only.

    This checks the v3 response contract, not projection, identity, independent
    verification, planner feasibility or any hypothetical new trajectory.
    """
    out=[]
    for i,rec in enumerate(proposals,1):
        if rec.get("experiment") not in ("P1-v3","P3-v3") or not rec.get("invalid"):
            continue
        arm=rec["experiment"][:2]
        raw=prompt_decision.unpack(rec["reply"])
        fault=prompt_decision.validate(raw,ids,arm,require_landmarks=rec.get("require_landmarks",True))
        missing=sorted({"landmarks","site","reason","target"}-set(raw))
        optional=bool(fault=="schema" and missing==["landmarks"] and
                      prompt_decision.validate(dict(raw,landmarks=[]),ids,arm) is None)
        named=isinstance(raw.get("site"),str) and raw["site"] in ids
        out.append(dict(request=i,code=rec["invalid"],contract=fault,missing=missing,
                        empty_landmarks_passes=optional,named_candidate=named,
                        has_target=bool(raw.get("target") is not None)))
    return out


def failure(reason,sr,ev,over=False):
    if sr:
        return "success","stop"
    if reason=="stop":
        return ("limit","over_budget_stop") if over else ("wrong_stop","outside_20m")
    if reason=="collision":
        return "collision",reason
    if reason in ("planner_exhausted","unsettled"):
        detail=[r.get("detail",r.get("reason")) for r in ev if r["event"]=="rejected" or
                (r["event"]=="replan" and "consecutive" in r)]
        return "planner",detail[-1] if detail else reason
    if reason=="no_site":
        return "no_site",reason
    if reason=="schema_failure":
        return "invalid_reply",reason
    if reason in ("call_limit","observation_limit","distance_limit","wall_limit","step_limit",
                  "survey_limit","decision_timeout","time_limit"):
        return "limit",reason
    if reason=="repeat_limit":
        return "repeat",reason
    return "other",reason


def recovery(arm,kind,reason,policy):
    """Count each issued intervention once, even when recovery and egress overlap."""
    flags=policy.get("events",[])
    repair=kind=="visit" and "repaired" in flags
    escape=kind=="visit" and "local_escape" in flags
    extra=kind=="look" and reason=="terminal_recovery"
    alternative=(arm=="B9" and kind=="visit" and reason not in ("original","approach")
                 and not repair and not escape)
    intervention=repair or escape or extra or alternative
    examined=bool(arm in ("B1","B9") and (intervention or "model_abstention" in flags or
                   (arm=="B9" and kind=="halt" and reason=="no_site") or
                   (policy.get("candidates") and not policy.get("preferred"))))
    return examined,intervention,repair,escape,extra,alternative


def boundaries(a,events,indices,trace):
    """Only for retrospective measurement. Align the first image with simulator telemetry."""
    stamps=[r["sim_ns"] for r in trace]
    times=[r["s"] for r in trace]
    start=session_start(events,trace)
    result=[]
    for i in indices:
        frames=load(a/events[i]["folder"],"views.json").get("frames",[])
        t=frames[0].get("stamp") if frames else None
        stream,needle=(stamps,t) if t is not None else (times,events[i]["s"]-start)
        j=bisect_left(stream,needle)
        j=min({max(0,j-1),min(j,len(trace)-1)},key=lambda k:(abs(stream[k]-needle),k))
        result.append((j,abs(stamps[j]-t)/1e9 if t is not None else None))
    result.append((len(trace)-1,None))
    return result


def decisions(row,task,a,events,trace,grids):
    indices=[i for i,r in enumerate(events) if r["event"]=="survey" and not r["folder"].endswith("-review")]
    targets=[enu(p) for p in goals(task)]
    start=session_start(events,trace)
    data=[]
    visited=[]
    cuts=boundaries(a,events,indices,trace)
    for k,i in enumerate(indices):
        begin=events[i]
        nxt=indices[k+1] if k+1<len(indices) else len(events)
        group=events[i:nxt]
        name=begin["folder"]
        folder=a/name
        origin=begin["origin"]
        j,skew=cuts[k]
        last=cuts[k+1][0]
        require(last>=j,row["job_id"]+" unordered frame clock")
        real=enu(trace[j]["ned"])
        end=enu(trace[last]["ned"])
        pos=origin[:3]
        revisit=any(math.dist(pos[:2],xy)<=2.5 for xy in visited)
        repeat=bool(visited) and math.dist(pos[:2],visited[-1])<=2.5
        cycle=revisit and any(math.dist(pos[:2],xy)>2.5 for xy in visited[-2:]) and any(
                math.dist(pos[:2],xy)<=2.5 for xy in visited[:-1])
        visited.append(pos[:2])
        opts=load(folder,"choices.json",[])
        valid={v["id"] for v in opts}
        prop=[read(p) for p in sorted(folder.glob("cloud-*.json"))]
        raws=[decoded(x) for x in prop]
        flags=[bool(r.get("http")==200 and "reply" in r and not r.get("invalid") and not r.get("error"))
               for r in prop]
        picks=[o.get("site") if ok and isinstance(o.get("site"),str) and o["site"] in valid else None
               for o,ok in zip(raws,flags)]
        first_valid=bool(picks and picks[0] is not None)
        nulls=[bool(valid and o.get("site",1) is None and o.get("target",1) is None) for o in raws]
        double=len(prop)==2 and all(x.get("http")==200 and x.get("invalid") and "reply" in x for x in prop)
        retry=len(prop)>1
        decision=load(folder,"decision.json").get("decision",{})
        policy=load(folder,"continuous.json")
        flags_policy=policy.get("events",[])
        selected=first(group,"decision")
        action=selected.get("action",{})
        kind=action.get("kind","none")
        reason=action.get("reason","")
        current=decision.get("backup",decision.get("proposal",{}))
        site=action.get("site")
        model_site=picks[-1] if picks else None
        accepted=first(group,"spline")
        target=first(group,"verified_target").get("prediction")
        extra=kind=="look"
        intervened,trigger,repair,escape,terminal_look,alternative=recovery(row["arm"],kind,reason,policy)
        screened=[dict(site=z["site"],dx=z["xy"][0]-pos[0],dy=z["xy"][1]-pos[1],
                      feasible=z["feasible"],reason=z["reason"],recovery=z["recovery"])
                  for z in policy.get("candidates",[])]
        if trigger and kind=="visit":
            require(any(c["site"]==site and c["feasible"] for c in screened),
                    row["job_id"]+" unverified fallback dispatch")
        require(not repair or double,row["job_id"]+" repair without two invalid proposals")
        direct=kind=="visit" and reason=="original"
        fallback=bool(direct and decision.get("site_fallback") and model_site!=site)
        rank=bool(direct and current.get("source")=="score_rank")
        model_direct=bool(direct and not rank and not fallback and model_site==site and site is not None)
        displacement=math.dist(real,end)
        credible_move=kind=="visit" and bool(accepted) and displacement>=.5
        d0=closest(real,targets)
        d1=closest(end,targets)
        candidate=next((x for x in opts if x["id"]==site),{})
        strategy="look" if extra else "policy" if trigger else "geometry" if fallback else \
                 "score" if rank else "direct" if model_direct else "approach" if reason=="approach" else kind
        sensed=load(folder,"decision.json").get("target") or {}
        step=dict(job_id=row["job_id"],episode=row["episode"],arm=row["arm"],step=name,
                  t=max(0.,begin["s"]-start),capture_s=trace[j]["s"],sync_s=skew,
                  telemetry=real,estimate_error_m=math.dist(pos,real),
                  x=pos[0],y=pos[1],z=pos[2],yaw=origin[3],
                  action=kind,reason=reason,source=strategy,issued=int(bool(selected)),site=site,
                  n_choices=len(opts),proposal_calls=len(prop),model_site=model_site,first_site=picks[0] if picks else None,
                  opportunity=int(bool(valid and prop)),first_valid=int(first_valid),
                  first_null=int(bool(nulls and nulls[0])),all_null=int(len(nulls)>1 and all(nulls)),
                  model_pick=int(model_site is not None),retry=int(retry),
                  retry_valid=int(retry and flags[-1]),retry_pick=int(retry and model_site is not None),
                  reject=int(double),invalid_first=prop[0].get("invalid","") if prop else "",
                  invalid_fields=rejected_fields(prop,valid),
                  invalid_last=prop[-1].get("invalid","") if prop else "",
                  first_raw=str(raws[0].get("site")) if raws else "",intent=current.get("intent"),
                  policy_source=current.get("source"),events=flags_policy,
                  scores=decision.get("scores"),options=[dict(id=c["id"],x=c["x"],y=c["y"],
                      gain=c.get("gain"),path_m=c.get("path_m")) for c in opts],
                  model_move=int(model_direct),score_move=int(rank),geometric_move=int(fallback),
                  score_changed=int(rank and site!=model_site),look=int(extra),check=int(kind=="check"),
                  stop=int(kind=="stop"),approach=int(reason=="approach"),policy_checked=int(intervened),
                  screened=screened,calls_left=policy.get("calls_left"),decision_index=policy.get("index"),
                  triggered=int(trigger),repair=int(repair),escape=int(escape),terminal_look=int(terminal_look),
                  terminal_alternative=int(alternative),
                  policy_move=int(credible_move and trigger),repair_move=int(repair and credible_move),
                  moved=int(credible_move),step_distance_m=displacement,
                  xy_revisit=int(revisit),consecutive_repeat=int(repeat),cycle=int(cycle),
                  proposal_target=int(bool(raws and raws[-1].get("target") is not None)),
                  verified=int(target is not None),prediction_error_m=closest(target,targets) if target else None,
                  predicted=target,box=sensed.get("box"),view=sensed.get("view"),
                  d0_m=d0,d1_m=d1,net_progress_m=d0-d1,
                  selected_path_m=candidate.get("path_m"),expected_gain=candidate.get("gain"),
                  plans=sum(r["event"]=="plan" for r in group),
                  splines=sum(r["event"]=="spline" for r in group),
                  latency_s=selected.get("latency_s"),**grids.get(name,{}))
        data.append(step)
    return data


def decorate(row,task,a,events,trace,grids,prior):
    data=decisions(row,task,a,events,trace,grids)
    keys=("opportunity","first_valid","first_null","all_null","model_pick","retry","retry_valid",
          "retry_pick","reject","model_move","score_move","geometric_move","score_changed","look",
          "check","stop","approach","policy_checked","triggered","repair","escape","terminal_look","terminal_alternative",
          "repair_move","policy_move","moved","xy_revisit","consecutive_repeat","cycle","proposal_target",
          "verified","issued")
    counts={k:sum(s[k] for s in data) for k in keys}
    # Preserve the separate evidence audit field.
    counts["target_reports"]=counts.pop("verified")
    errors=[s["prediction_error_m"] for s in data if s["verified"]]
    z=[r["total_m2"] for r in grids.values()]
    category,detail=failure(row["reason"],row["sr"],events,row["over"])
    stops=[s for s in data if s["stop"]]
    checked={s["step"] for s in data}
    require(set(grids)<=checked,row["job_id"]+" unexpected grid label")
    stream=first(events,"stream_summary")
    depth=first(events,"depth_summary")
    row.update(counts)
    row.update(name=task["true_name"],size=prior["size"],split=prior["split"],
               failure=category,detail=detail,stopped_outside=int(bool(stops) and row["dts"]>RADIUS),
               missed=int(row["osr"] and not row["sr"]),scans=len(data),
               no_options=sum(s["n_choices"]==0 and s["proposal_calls"]>0 for s in data),
               eligible_rejection=int(counts["reject"]>0),hit_policy=int(counts["triggered"]>0),
               has_report=int(bool(errors)),far_reports=sum(v>RADIUS for v in errors),
               mean_error_m=mean(errors) if errors else None,first_error_m=errors[0] if errors else None,
               first_cover_m2=z[0] if z else None,coverage_m2=z[-1] if z else None,
               added_m2=z[-1]-z[0] if z else None,net_progress_m=row["start_m"]-row["dts"],
               positive_progress_m=max(0.,row["start_m"]-row["closest_m"]),
               map_resets=sum(r["event"]=="map_reset" for r in events),
               unknown_plans=sum(r["event"]=="plan" and r.get("reason")=="unknown_trajectory" for r in events),
               unknown_recovered=sum(r["event"]=="replan" and r.get("action")=="observe_new_bearings"
                   and next((y.get("ok",False) for y in events[i+1:] if y["event"]=="plan"),False)
                   for i,r in enumerate(events)),
               max_control_gap_s=stream["max_gap_s"],depth_frames=depth["accepted"],dropped=depth["rejected"],
               bsplines=sum(r["event"]=="spline" for r in events))
    return data
