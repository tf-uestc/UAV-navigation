"""Predefined explanatory summaries. The frozen winner is never chosen here."""
from collections import Counter,defaultdict
from math import dist
from statistics import mean,median
from .stats import rate
from .audit import require,write_csv
from .evidence import atomic
from .aggregate import slim

LIVE=("A4","P1","P3","B1","B9")
ORDER=("A4-fixed",)+LIVE
FAIL=dict(success="成功",planner="局部规划中止",wrong_stop="范围外停止",collision="碰撞",limit="触及预算",
          invalid_reply="回复校验失败",no_site="无可用航点",repeat="重复访问上限",other="其他")
NAMES={"A4-fixed":"历史离散 A4","A4":"原始提示","P1":"提示和纠错","P3":"独立评分和补看",
       "B1":"拒选回退","B9":"终止前接管"}
CAUSES={"unknown_trajectory":"样条穿过未知区","invalid_or_occupied_goal":"终点无效或被占用",
        "planner_timeout":"等待规划超时","spline_outside_limits":"样条超限","unstable_hold":"悬停不稳",
        "stale_map_or_session":"地图或规划会话已失效","occupied_trajectory":"样条穿过占用区",
        "tracking_timeout":"跟踪超时","expired_or_retired_spline":"过期或已撤回的样条",
        "unknown_goal":"目标点未知","unknown_start":"起点未知","spline_expired":"样条过期",
        "outside_20m":"距目标超过 20 米","distance_limit":"到达里程上限","wall_limit":"用时达到上限",
        "observation_limit":"观测次数上限","call_limit":"调用次数上限","step_limit":"动作次数上限",
        "planner_exhausted":"连续局部规划失败","no_progress":"未向航点取得进展","no_site":"无可用航点",
        "collision":"碰撞","schema_failure":"返回内容未通过校验","stop":"主动停止",
        "repeat_limit":"重复访问上限","decision_timeout":"决策超时","hold_drift":"等待时漂移"}
SOURCES=dict(direct="模型选点",score="分数排序",geometry="几何回退",policy="策略接管",
             approach="接近识别目标",look="补看",check="复核",stop="主动停止",halt="结束搜索",
             none="未发出动作",visit="其他移动")


def val(rows,key,func=median):
    values=[r[key] for r in rows if r.get(key) is not None]
    return func(values) if values else None


def sorted_counts(values):
    return dict(sorted(Counter(v for v in values if v).items(),key=lambda kv:(-kv[1],kv[0])))


def prior_actions(base,arm):
    """Compare observable action sequences, without assuming identical scenes.

    Compare by main survey order, not flight time. A site label is local to its
    image, so also record the actual separation at the intervention exposure.
    Do not classify success here. Never feed these distances back into a trial.
    """
    fields=("issued","action","reason","site","n_choices")
    cut=next((j for j,r in enumerate(arm) if r["triggered"]),None)
    horizon=min(len(base),len(arm))
    diff=next((j for j in range(horizon) if any(base[j][f]!=arm[j][f] for f in fields)),None)
    if diff is None and len(base)!=len(arm):
        diff=horizon
    out=dict(first_divergent_index=diff,equal_sequence=int(diff is None),
             prior_actions="unexposed",baseline_at_trigger=None,position_gap_at_trigger_m=None,
             before_trigger=cut)
    if cut is not None:
        if cut>=len(base):
            out["prior_actions"]="base_shorter"
        else:
            out["position_gap_at_trigger_m"]=dist(base[cut]["telemetry"],arm[cut]["telemetry"])
            out["baseline_at_trigger"]=base[cut]["source"]
            out["prior_actions"]=("first" if cut==0 else
                                  "diverged" if diff is not None and diff<cut else "matched")
    return out


def summarize(data,directory=None):
    totals=data["totals"]
    rows=data["rows"]
    live=[r for r in rows if r["arm"] in LIVE]
    by={(r["arm"],r["episode"]):r for r in rows}
    winner=data.get("winner")
    steps=data["steps"]
    steps_by_job=defaultdict(list)
    for st in steps:
        steps_by_job[st["job_id"]].append(st)
    if winner and data["audit"]["complete_matrix"]:
        require(len(live)==255 and len(by)==306,"paired coverage")
        for k,s in data["freeze"]["scores"].items():
            t=totals[k]
            require(t["success"]==s["success"] and t["collisions"]==s["collisions"] and
                    t["calls_total"]==s["calls"] and abs(t["cost_total"]-s["cost_cny"])<1e-6
                    and abs(t["spl"]-s["spl"])<1e-6,"independent score validation")
    arms={}
    reasons=[]
    fields=[]
    contracts=[]
    categories=[]
    recovery=[]
    conditions=[]
    for k in ORDER:
        group=[r for r in rows if r["arm"]==k]
        if not group:
            continue
        missed=[r for r in group if r["osr"] and not r["sr"]]
        outside=[r for r in group if not r["start_inside"]]
        purpose=[r for r in group if not r["sr"]]
        arms[k]=info=dict(fail=sorted_counts(x["failure"] for x in purpose),
                     detail=sorted_counts(x["detail"] for x in purpose),
                     missed_reason=sorted_counts(x["failure"] for x in missed),
                     outside_n=len(outside),outside_sr=sum(x["sr"] for x in outside),
                     ended_inside=sum(x["dts"]<=20 for x in purpose),
                     start_inside=len(group)-len(outside))
        if k=="A4-fixed":
            continue
        st=[s for r in group for s in steps_by_job[r["job_id"]]]
        obs=[x for x in st if x["verified"]]
        checks=[x for x in st if x["proposal_target"]]
        info.update(sources=sorted_counts(x["source"] for x in st),
                    first_invalid=sorted_counts(x["invalid_first"] for x in st),
                    executed=sum(x["issued"] for x in st),
                    success_trigger=sum(x["sr"] and x["hit_policy"] for x in group),
                    has_box=sum(r["has_report"] for r in group),
                    proposal_verified=sum(x["verified"] for x in checks),
                    verify_independent=len(obs)-sum(x["verified"] for x in checks),
                    prediction_m=val(obs,"prediction_error_m"),
                    offset_only_m=val(obs,"offset_only_error_m"),
                    report_within=sum(x["prediction_error_m"]<=20 for x in obs),
                    close_unsuccessful=sum(x["osr"] and not x["sr"] and x["has_report"] for x in group),
                    no_report=sum(x["osr"] and not x["sr"] and not x["has_report"] for x in group),
                    give_up_after_reject=sum(x["eligible_rejection"] and not x["sr"] for x in group),
                    near_in_motion=sum(x["osr"] and not x["start_inside"] for x in group),
                    hit_and_stop=sum(x["sr"] for x in group if x["hit_policy"]),
                    looks_to_reobserve=sum(s["look"] and i+1<len(steps_by_job[x["job_id"]])
                                 for x in group for i,s in enumerate(steps_by_job[x["job_id"]])),
                    budget_outcomes=sum(x["over"] and x["raw_sr"] for x in group))
        for why,n in info["first_invalid"].items():
            reasons.append(dict(arm=k,reason=why,n=n))
        if k!="A4":
            group_fields=[dict(arm=k,job_id=s["job_id"],step=s["step"],both_invalid=s["reject"],
                          intervention=s["triggered"],**reason) for s in st for reason in s["invalid_fields"]]
            fields.extend(group_fields)
            repairable=[q for q in group_fields if q["empty_landmarks_passes"]]
            contracts.append(dict(arm=k,n=len(group_fields),only_landmarks=len(repairable),
                       named=sum(x["named_candidate"] for x in repairable),
                       target=sum(x["has_target"] for x in repairable),
                       double=sum(s["reject"] and len(s["invalid_fields"])==2 and
                         all(q["empty_landmarks_passes"] for q in s["invalid_fields"]) for s in st)))
        for source in sorted(info["sources"]):
            batch=[s for s in st if s["source"]==source]
            flying=[s for s in batch if s["moved"]]
            categories.append(dict(arm=k,source=source,n=len(batch),proven_motion=len(flying),
              steps_closer=sum(s["net_progress_m"]>0 for s in flying),
              mean_progress_m=val(flying,"net_progress_m",mean),mean_displacement_m=val(flying,"step_distance_m",mean),
              offered_path_m=val(batch,"selected_path_m",mean),offered_gain=val(batch,"expected_gain",mean)))
        for size in sorted({x["n_choices"] for x in st}):
            a=[x for x in st if x["n_choices"]==size and x["proposal_calls"]]
            if not a:
                continue
            conditions.append(dict(arm=k,candidates=size,n=len(a),picked=sum(x["first_valid"] for x in a),
                      retried=sum(x["retry"] for x in a),invalid=sum(x["reject"] for x in a),
                      nulls=sum(x["first_null"] for x in a),intervened=sum(x["triggered"] for x in a)))
        if k in ("B1","B9") and winner:
            for x in group:
                b=by[winner,x["episode"]]
                events=[s for s in steps_by_job[x["job_id"]] if s["triggered"]]
                recovery.append(dict(job_id=x["job_id"],episode=x["episode"],arm=k,base=winner,
                    base_sr=b["sr"],sr=x["sr"],delta=x["sr"]-b["sr"],delta_path_m=x["path_m"]-b["path_m"],
                    delta_calls=x["vlm_calls"]-b["vlm_calls"],trigger=x["hit_policy"],
                    triggers=x["triggered"],first=events[0]["step"] if events else None,
                    first_reason=events[0]["reason"] if events else None,
                    double_reject=x["reject"],repair=x["repair"],local_escape=x["escape"],
                    extra_look=x["terminal_look"],valid_move=x["policy_move"],stop_reason=x["reason"],
                    **prior_actions(steps_by_job[b["job_id"]],steps_by_job[x["job_id"]])))
            for status,name in ((1,"active"),(0,"inactive")):
                bucket=[r for r in recovery if r["arm"]==k and r["trigger"]==status]
                info[name]=dict(n=len(bucket),gained=[r["episode"] for r in bucket if r["delta"]==1],
                     prior=dict(Counter(r["prior_actions"] for r in bucket)),
                     sequence_diff=sum(1-r["equal_sequence"] for r in bucket),
                     gap_m=val(bucket,"position_gap_at_trigger_m"),
                     lost=[r["episode"] for r in bucket if r["delta"]==-1],wins=sum(r["sr"] for r in bucket),
                     path=val(bucket,"delta_path_m",mean),calls=val(bucket,"delta_calls",mean))
    fit=[x for x in live if x["fit_ok"]]
    obs=[s for s in steps if s["verified"]]
    alignment=dict(reg=val(fit,"registration_deg"),n=len(fit),angle=val(fit,"fit_rotation_deg"),
         base_error=val(fit,"rms_xy_m"),relative_error=val(fit,"raw_delta_rms_xy_m"),fit_error=val(fit,"fit_rms_xy_m"),
         scale=val(fit,"fit_scale"),scale_delta=val(fit,"fit_residual_deg"),max_error=val(live,"max_error_m",max),
         median_error=val(live,"end_error_m"),switches=sum(r["gap_disagreement"] for r in live),
         mark_original=val(obs,"prediction_error_m"),mark_after=val(obs,"offset_only_error_m"),
         stamp_max=val(live,"sync_max_s",max))
    counts=sorted_counts(x["failure"] for x in live if not x["sr"])
    plan_counts=sorted_counts(x["detail"] for x in live if x["failure"]=="planner")
    stats=dict(arms=arms,alignment=alignment,causes=counts,planner=plan_counts,sources=categories,contracts=contracts,
        failures=sum(counts.values()),unique=len({x["name"] for x in rows}),all_n=len(live),
        over=sum(x["over"] for x in live),sampled=sum(x["samples"] for x in live),
        retried=sum(x["retry"] for x in live),rejected=sum(x["reject"] for x in live),
        successful_stops=sum(x["sr"] for x in live),calls=sum(x["vlm_calls"] for x in live),
        with_spline=sum(bool(x["bsplines"]) for x in live),monitored=sum(x["plans"] for x in live),
        operational=sum(x["accepted"] for x in live),
        max_gap=val(live,"max_control_gap_s",max),steps=len(steps),observations=len(obs))
    if directory is not None:
        write_csv(directory/"action_sources.csv",categories)
        write_csv(directory/"validation_errors.csv",reasons)
        write_csv(directory/"response_fields.csv",fields)
        write_csv(directory/"candidate_counts.csv",conditions)
        write_csv(directory/"interventions.csv",recovery)
        atomic(directory/"insights.json",slim(stats))
    return stats
