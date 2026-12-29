"""Read recorded fallback checks. Never generate new candidates or re-run a policy."""
from collections import Counter
import math

from navigation_core.continuous import MOTION
from .audit import require, write_csv

REASONS={"obstacle":"路径有障碍","inflation":"进入膨胀区","unobserved":"观测不足","visited":"近期访问过",
         "outside":"超出地图","corner":"转角受阻","no_translation":"没有位移","non_egress":"未脱离受限区",
         "known":"通过","outward":"通过"}


def center_gate(s):
    """Inspect the archived high-level 2-D mask before the extra sensor mask.

    select_sites uses a threshold of 7 cells under the benchmark fence. The
    supported grid can only remove cells from 'known'. Continuous recovery
    checks every sampled cell including the origin, with departing=False.
    """
    g=s.get("grid_center")
    if not g:
        return {}
    require(g["res_m"]==.5 and math.dist([g["x"],g["y"]],[s["x"],s["y"]])<1.e-3,
            "survey and grid origins disagree")
    distance=g["clear_m"]
    limit=7*g["res_m"]
    if distance is not None and abs(distance-limit)>1.e-5:
        require(g["known"]==(g["seen"] and distance>=limit),"origin threshold mismatch")
    blocked=not g["known"]
    require(not blocked or not any(c["feasible"] for c in s["screened"]),
            "approved path from excluded origin")
    return dict(center_blocked=blocked,center_clear_m=distance,center_wall=g["wall"],
                center_seen=g["seen"],clearance_limit_m=limit)


def checks(steps):
    """Count evaluations, dispatches and movement separately per observation."""
    rows=[]
    looks=Counter()
    last={}
    for s in steps:
        k=s["arm"]
        if k not in ("B1","B9"):
            continue
        job=s["job_id"]
        index=s["decision_index"]
        if s["policy_checked"]:
            choices=s["screened"]
            extra=[x for x in choices if x["recovery"]]
            failed=Counter(x["reason"] for x in choices if not x["feasible"])
            valid=sum(bool(x["feasible"]) for x in choices)
            require(valid+sum(failed.values())==len(choices),"inconsistent screening")
            if extra:
                require(k=="B9" and all(any(abs(math.hypot(x["dx"],x["dy"])-r)<.001
                        for r in (2.4,4.8)) for x in extra),"unexpected local escape offset")
            constraints=[]
            if k=="B9" and s["action"]=="halt" and s["reason"]=="no_site":
                if looks[job]>=MOTION["look_limit"]:
                    constraints.append("limit")
                if job in last and last[job]+1>=index:
                    constraints.append("consecutive")
                if s["calls_left"]<2:
                    constraints.append("calls")
                require(bool(constraints),"terminal look eligibility does not match recorded decision")
            rows.append(dict(arm=k,episode=s["episode"],job_id=job,step=s["step"],
                before_look_count=looks[job],look_constraint=constraints,
                calls_left=s["calls_left"],rejected_twice=s["reject"],issued=s["issued"],
                candidates=len(choices),passed=valid,extra=len(extra),
                extra_passed=sum(bool(x["feasible"]) for x in extra),blocked=dict(sorted(failed.items())),
                intervention=s["triggered"],move=s["policy_move"],action=s["action"],
                reason=s["reason"],chosen=s["site"],offsets=extra,**center_gate(s)))
        if s["look"] and s["issued"]:
            looks[job]+=1
            last[job]=index
    return rows


def summarize(steps,folder=None):
    rows=checks(steps)
    if folder is not None:
        write_csv(folder/"screening.csv",rows)
    result=[]
    for arm in ("B1","B9"):
        if not any(s["arm"]==arm for s in steps):
            continue
        batch=[r for r in rows if r["arm"]==arm]
        failures=Counter()
        for r in batch:
            failures.update(r["blocked"])
        counts={f:sum(r[f] for r in batch)
                for f in ("candidates","passed","extra","extra_passed","intervention","move")}
        result.append(dict(arm=arm,n=len(batch),jobs=len({r["job_id"] for r in batch}),
            blocked=dict(failures.most_common()),constraints=dict(Counter(
                f for r in batch for f in r["look_constraint"])),**counts))
    # Two fixed scored observations showing the geometry of a rejected escape.
    # Include a dispatch too if one was observed later in the queue.
    demos=[]
    for ep in (11,26,None):
        q=next((r for r in rows if r["extra"] and
                ((r["episode"]==ep) if ep is not None else r["intervention"])
                and r["episode"] not in {d["episode"] for d in demos}),None)
        if q:
            demos.append(q)
    origin=[{k:v for k,v in r.items() if k in ("job_id","episode","arm","step","passed","candidates",
           "extra","extra_passed","center_blocked","center_clear_m","center_wall","clearance_limit_m")}
           for r in rows if r["candidates"] and "center_blocked" in r]
    local=[q for q in origin if q["extra"]]
    blocked=[q for q in local if q["center_blocked"]]
    notes=[]
    if local:
        notes.append(f"B9 额外搜索脱困方向的 {len(local)} 次观测里，{len(blocked)} 次在规划路线起始格就不满足二维通行条件。"
                     f"这些观测覆盖 {sum(q['extra'] for q in blocked)} 条脱困路线。"
                     "终点方向不同，起始格却相同。即使再增加方向数，也无法解决该格的限制。")
        notes.append("原候选生成器把二维距离门槛设在 7 个网格，每格 0.5 米，即 3.5 米。连续版回退逐格检查整段，包括起始格。"
                     "路线日志优先报告障碍或观测不足，因此并非每次都显示膨胀区拒绝。这里检查的是上层候选地图，"
                     "与 EGO 三维局部地图的 0.35 米障碍膨胀相互独立。两个数不能直接互换。")
    return dict(screening=result,screening_examples=demos,screening_names=REASONS,
                origin_checks=origin,origin_notes=notes)
