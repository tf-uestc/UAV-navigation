"""Read recorded fallback checks. Never generate new candidates or re-run a policy."""
from collections import Counter
import math

from navigation_core.continuous import MOTION
from .audit import require, write_csv

REASONS={"obstacle":"路径有障碍","inflation":"进入膨胀区","unobserved":"观测不足","visited":"近期访问过",
         "outside":"超出地图","corner":"转角受阻","no_translation":"没有位移","non_egress":"未脱离受限区",
         "known":"通过","outward":"通过"}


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
                reason=s["reason"],chosen=s["site"],offsets=extra))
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
    return dict(screening=result,screening_examples=demos,screening_names=REASONS)
