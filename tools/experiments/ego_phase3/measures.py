"""Paired effects for a selected failure cohort. All differences are treatment minus reference."""
from collections import Counter
from bisect import bisect_left
import math
from statistics import mean, median

from tools.experiments.ego_report.audit import enu, session_start, require
from tools.experiments.ego_report.stats import aggregate, bootstrap, paired, rate
from .cohort import TASKS

DESIGNS=(("lidar","F1","L1"),("lidar","F3","L3"),
         ("prompts","F1","F3"),("prompts","L1","L3"),
         ("history","P1","F1"),("history","P3","F3"),
         ("combined","P1","L1"),("combined","P3","L3"))
ORDER=("P1","F1","L1","P3","F3","L3")
HEADS=("F1","L1","F3","L3")
EXTRA=("unknown_plans","planner_end","timeout_end","unknown_end","limit_end","tracking_end",
       "tracking_faults","unknown_first","unknown_retry_pass","timeouts","outside_limits",
       "rtf","rms_xy_m","accepted","positive_progress_m","rejected_plans","area_gain","cycle",
       "end_error_m","estimated_final_gap_m","missed","stopped_outside","surveys","ms_per_plan")


def motion_diagnostics(row,events,trace):
    """Distinguish the first rejection, its same-leg retry and the terminal cause."""
    key=row["job_id"]
    t0=session_start(events,trace)
    times=[x["s"] for x in trace]
    plans=[]
    seq=0
    retry=False
    first=True
    acted=Counter()
    counters=Counter()
    landmark=None
    for e in events:
        typ=e["event"]
        if typ=="tracking":
            seq+=1
            retry=False
            first=True
            landmark=e.get("target")
        if typ=="replan" and e.get("action")=="observe_new_bearings":
            counters["unknown_observe"]+=1
            retry=True
        if typ in ("rejected","decision") or (typ=="replan" and "consecutive" in e):
            retry=False
            if typ!="decision":
                acted[e.get("detail",e.get("reason","other"))]+=1
        if typ!="plan":
            continue
        reason=e.get("reason","")
        if first and reason=="unknown_trajectory" and not e["ok"]:
            counters["unknown_first"]+=1
        if retry:
            counters["unknown_retry_pass" if e["ok"] else "unknown_retry_fail"]+=1
        t=max(0.,e["s"]-t0)
        i=min(bisect_left(times,t),len(times)-1)
        if i and abs(times[i-1]-t)<abs(times[i]-t):
            i-=1
        plans.append(dict(job_id=key,arm=row["arm"],episode=row["episode"],leg=seq,
                          goal=e["goal"],time_s=t,ok=int(e["ok"]),ms=e["ms"],
                          sample_t=times[i],observer_enu=enu(trace[i]["ned"]),
                          reason=reason,after_observation=int(retry),first_request=int(first),
                          request_m=e.get("request_m"),brake_m=e.get("brake_m"),waypoint=landmark))
        first=retry=False
    failed=Counter(p["reason"] for p in plans if not p["ok"])
    require(len(plans)==row["plans"] and sum(x["ok"] for x in plans)==row["accepted"] and
            failed["unknown_trajectory"]==row["unknown_plans"],key+" plan counts")
    elapsed=trace[-1]["s"]-trace[0]["s"]
    simulated=(trace[-1]["sim_ns"]-trace[0]["sim_ns"])/1e9
    planner=row["failure"]=="planner"
    end=row["detail"] if planner else ""
    row.update(planner_end=int(planner),timeout_end=int(end=="planner_timeout"),
               unknown_end=int(end=="unknown_trajectory"),limit_end=int(end=="spline_outside_limits"),
               tracking_end=int(end=="tracking_divergence"),tracking_faults=acted["tracking_divergence"],
               timeouts=failed["planner_timeout"],outside_limits=failed["spline_outside_limits"],
               occupied=failed["occupied_trajectory"]+failed["invalid_or_occupied_goal"],
               unknown_first=counters["unknown_first"],unknown_observe=counters["unknown_observe"],
               unknown_retry_pass=counters["unknown_retry_pass"],unknown_retry_fail=counters["unknown_retry_fail"],
               any_unknown=int(bool(failed["unknown_trajectory"])),rejected_plans=sum(failed.values()),
               solver_failures=dict(failed),movement_faults=dict(acted),attempted_legs=seq,
               ms_per_plan=mean(p["ms"] for p in plans) if plans else None,
               simulated_s=simulated,rtf=rate(simulated,elapsed),area_gain=row.get("added_m2"),
               drop_surveys=sum(x["event"]=="discard" for x in events))
    return plans


def entry_review(row,steps):
    """Disjoint retrospective description, using actual actions for the stop gate.

    Range at camera capture is approximate. The flight controller checks distance
    again at decision time, so we never infer whether a stop should have fired.
    """
    ordered=sorted(steps,key=lambda x:x["step"])
    previous=None
    inside=[]
    for s in ordered:
        s["previous_target_shift_m"]=None
        if s["verified"] and s["issued"]:
            if previous is not None and int(s["step"].split("-")[-1])==int(previous["step"].split("-")[-1])+1:
                s["previous_target_shift_m"]=math.dist(s["predicted"],previous["predicted"])
            previous=s
        else:
            previous=None
        if s["issued"] and s["d0_m"]<=20:
            inside.append(s)
    confirmed=[x for x in inside if x["verified"]]
    near=[s for s in confirmed if s["check"] or s["stop"]]
    paired=[s for s in confirmed if s["approach"] and s["previous_target_shift_m"] is not None
            and s["previous_target_shift_m"]<=3.25]
    if row["sr"]:
        stage="success"
    elif not row["osr"]:
        stage="outside"
    elif any(x["stop"] for x in ordered):
        stage="stop_issued"
    elif not inside:
        stage="no_decision"
    elif not confirmed:
        stage="no_confirmation"
    elif not near:
        require(all(s["approach"] for s in confirmed),"unexpected verification branch")
        stage="approach_only"
    else:
        stage="recheck"
    row.update(entry_stage=stage,decisions_inside=len(inside),confirmed_inside=len(confirmed),
               close_checks_inside=len(near),stable_approaches_inside=len(paired),
               min_predicted_range_inside_m=min((x["predicted_range_m"] for x in confirmed),default=None))


def summarize(rows):
    out=aggregate(rows)
    if not rows:
        return out
    out.update(proposal_calls_total=sum(r["proposal_calls"] for r in rows),
               verifier_calls_total=sum(r["verifier_calls"] for r in rows))
    require(out["proposal_calls_total"]+out["verifier_calls_total"]==out["calls_total"],
            "proposal and verification call totals disagree")
    for k in ("planner_end","unknown_end","timeout_end","limit_end","tracking_end","timeouts","tracking_faults",
              "unknown_first","unknown_observe","unknown_retry_pass","unknown_retry_fail","outside_limits",
              "occupied","any_unknown","rejected_plans","attempted_legs","skipped","short_plans","follow_ends",
              "settled_wide","published","fused","points_fused","fusion_maps","gap_disagreement","missed",
              "stopped_outside","drop_surveys","rejected_limits","start_inside"):
        if all(k in r for r in rows):
            out[k]=sum(r[k] for r in rows)
    for k in ("rtf","rms_xy_m","end_error_m","estimated_final_gap_m","max_error_m","max_settled_gap_m",
              "ms_per_plan","total_s","three_share","simulated_s"):
        v=[r[k] for r in rows if r.get(k) is not None]
        if v:
            out[k]=mean(v)
            out[k+"_median"]=median(v)
            out[k+"_min"]=min(v)
            out[k+"_max"]=max(v)
    out.update(unknown_rate=rate(out["unknown_plans_total"],out["plans_total"]),
               unknown_first_rate=rate(out["unknown_first"],out["attempted_legs"]),
               observation_pass=rate(out["unknown_retry_pass"],out["unknown_observe"]),
               planner_termination=rate(out["planner_end"],out["n"]),
               fused_share=rate(out.get("fused",0),out.get("published",0)),
               unmatched=out.get("published",0)-out.get("fused",0),
               failures=dict(Counter(r["detail"] for r in rows if r["failure"]=="planner")),
               categories=dict(Counter(r["failure"] for r in rows)),
               ids=sorted(r["episode"] for r in rows if r["sr"]),
               hit_ids=sorted(r["episode"] for r in rows if r["collision"]))
    if all("entry_stage" in r for r in rows):
        failures=Counter(r["entry_stage"] for r in rows if r["missed"])
        stages=("no_decision","no_confirmation","approach_only","recheck","stop_issued")
        require(sum(failures[k] for k in stages)==out["missed"],"unexplained entry")
        out.update({"miss_"+k:failures[k] for k in stages})
        out["miss_stable_approach"]=sum(bool(r["missed"] and r["stable_approaches_inside"]) for r in rows)
    return out


def format_review(steps):
    """Describe the existing V3 field diagnosis. Never rewrite a proposal."""
    bad=[v for s in steps for v in s["invalid_fields"]]
    optional=[v for v in bad if v["empty_landmarks_passes"]]
    return dict(invalid_replies=len(bad),invalid_with_candidate=sum(v["named_candidate"] for v in bad),
                only_landmarks=len(optional),only_landmarks_with_target=sum(v["has_target"] for v in optional),
                double_missing_landmarks=sum(bool(s["reject"] and len(s["invalid_fields"])==2 and
                    all(v["empty_landmarks_passes"] for v in s["invalid_fields"])) for s in steps))


def reliability(rows,faults):
    """One row per scored job; retain multiple failed starts as compute overhead."""
    attempts=Counter(x["id"] for x in faults)
    require(len({r["job_id"] for r in rows})==len(rows) and
            set(attempts).issubset({r["job_id"] for r in rows}) and
            all(attempts[r["job_id"]]+1==r["attempt"] for r in rows),"unmatched unscored attempt")
    span=sum(r["total_s"] for r in rows)
    return dict(unscored=len(faults),unscored_after_start=sum(bool(x["scoring"]) for x in faults),
                unscored_seconds=sum(x["elapsed"] for x in faults),
                unscored_vk=sum(x["category"]=="vulkan_device_lost" for x in faults),
                restarted_tasks=len(attempts),
                wins_after_restart=sum(r["sr"] for r in rows if r["job_id"] in attempts),
                three_slot_fraction=rate(sum(r["total_s"]*r["three_share"] for r in rows),span))


def correct(tests):
    """Two pre-declared Holm families. Historical contrasts stay descriptive."""
    for name in ("lidar","prompts"):
        q=sorted((r for r in tests if r["phase"]==name),key=lambda r:r["p_exact"])
        require(len(q)==2 and all(r["n"]==15 for r in q),"only complete paired families")
        bound=0.
        for j,r in enumerate(q):
            bound=max(bound,min(1.,r["p_exact"]*(len(q)-j)))
            r["p_holm"]=bound


def contrasts(rows):
    table={(r["arm"],r["episode"]):r for r in rows}
    require(len(table)==len(rows)==90 and set(table)=={(k,i)for k in ORDER for i in TASKS},
            "need all four groups and both earlier arms, no duplicates")
    tests,all_pairs=[],[]
    for family,ref,treatment in DESIGNS:
        outcome,pairs=paired(rows,ref,treatment,family)
        if family in ("history","combined"):
            del outcome["p_exact"]
        for pair in pairs:
            i=pair["episode"]
            a=table[ref,i]
            b=table[treatment,i]
            for k in EXTRA:
                if a.get(k) is not None and b.get(k) is not None:
                    pair[k]=b[k]-a[k]
            pair.update(reference_cause=a["detail"],treatment_cause=b["detail"],
                        reference_failure=a["failure"],treatment_failure=b["failure"],
                        reference_unknown=a["unknown_plans"],treatment_unknown=b["unknown_plans"])
        for k in EXTRA:
            values=[r[k] for r in pairs if k in r]
            if values:
                outcome["delta_"+k]=mean(values)
                if k in ("unknown_plans","planner_end","unknown_end","rms_xy_m","rtf"):
                    outcome[k+"_ci"]=bootstrap(values)
        for k in ("planner_end","collision","unknown_end","osr","timeout_end"):
            outcome[k+"_more"]=[r["episode"] for r in pairs if r[k]>0]
            outcome[k+"_fewer"]=[r["episode"] for r in pairs if r[k]<0]
        outcome.update(prevented_end_to_success=[r["episode"] for r in pairs if r["planner_end"]<0 and
                                                r["arm_success"]],
                       prevented_end_to_non_success=[r["episode"] for r in pairs if r["planner_end"]<0 and
                                                     not r["arm_success"]])
        tests.append(outcome)
        all_pairs.extend(pairs)
    correct(tests)
    return tests,all_pairs


def factorial(rows):
    """Average within each task first, so two prompts are never 30 independent tasks."""
    table={(r["arm"],r["episode"]):r for r in rows}
    terms={"lidar":{"L1":.5,"L3":.5,"F1":-.5,"F3":-.5},
           "P3_minus_P1":{"F3":.5,"L3":.5,"F1":-.5,"L1":-.5},
           "difference_of_differences":{"L3":1,"F3":-1,"L1":-1,"F1":1}}
    results=[]
    for key,weights in terms.items():
        for m in ("sr","osr","collision","spl","planner_end","unknown_end","unknown_plans","timeouts",
                  "path_m","wall_s","cost_cny","rtf","rms_xy_m"):
            if any(table[arm,i].get(m) is None for arm in weights for i in TASKS):
                continue
            effects=[sum(table[arm,i][m]*w for arm,w in weights.items()) for i in TASKS]
            result=dict(term=key,metric=m,tasks=len(effects),delta=mean(effects),ci=bootstrap(effects),
                        positive=sum(v>0 for v in effects),negative=sum(v<0 for v in effects),
                        ties=sum(v==0 for v in effects),
                        leave_one_out=[mean(effects[:i]+effects[i+1:]) for i in range(len(effects))])
            results.append(result)
    return results
