"""Task-paired comparisons. Missing pairs remain missing; no failure imputation."""
from collections import defaultdict
from math import comb, sqrt
from statistics import mean, median

import numpy as np


def rate(a,b):
    return a/b if b else None


def wilson(k,n):
    if not n:
        return [None,None]
    z=1.959963984540054
    f=k/n
    center=(f+z*z/(2*n))/(1+z*z/n)
    e=z*sqrt(f*(1-f)/n+z*z/(4*n*n))/(1+z*z/n)
    return [max(0.,center-e),min(1.,center+e)]


def exact(wins,losses):
    """Two-sided exact conditional McNemar test for paired binary success."""
    n=wins+losses
    if not n:
        return 1.
    return min(1.,2*sum(comb(n,j) for j in range(min(wins,losses)+1))/2**n)


def bootstrap(values,labels=None,count=20000):
    """Paired percentile interval. Optionally resample all occurrences of a label together."""
    if len(values)<2:
        return [None,None]
    vals=np.asarray(values,dtype=float)
    rng=np.random.default_rng(42)
    if labels is None:
        labels=range(len(values))
    groups=defaultdict(list)
    for i,label in enumerate(labels):
        groups[label].append(i)
    if len(groups)<2:
        return [None,None]
    sums=np.asarray([vals[num].sum() for num in groups.values()])
    sizes=np.asarray([len(num) for num in groups.values()])
    draws=rng.integers(len(groups),size=(count,len(groups)))
    results=sums[draws].sum(axis=1)/sizes[draws].sum(axis=1)
    return np.percentile(results,[2.5,97.5]).tolist()


def aggregate(rows):
    if not rows:
        return {"n":0}
    n=len(rows)
    total=lambda k: sum(r[k] for r in rows)
    out=dict(arm=rows[0]["arm"],n=n,success=total("sr"),entered=total("osr"),
             missed=total("osr")-total("sr"),collisions=total("collision"),
             stopped=sum(r["reason"]=="stop" for r in rows),sr_ci=wilson(total("sr"),n),
             cost_total=round(total("cost_cny"),7),calls_total=total("vlm_calls"),
             minutes=total("wall_s")/60.,median_wall_s=median(r["wall_s"] for r in rows),
             median_path_m=median(r["path_m"] for r in rows),
             path_success_m=rate(sum(r["path_m"] for r in rows if r["sr"]),total("sr")),
             stop_precision=rate(total("sr"),sum(r["reason"]=="stop" for r in rows)),
             stop_given_enter=rate(total("sr"),total("osr")))
    for k in ("sr","spl","osr","collision","dts","path_m","wall_s","surveys","vlm_calls","cost_cny",
              "closest_m","coverage_m2","revisits","start_m","model_seconds","first_detection_s","first_entry_s",
              "xy_revisit","cycle","added_m2","stopped_outside","target_reports","plans","replans",
              "accepted","bsplines","unknown_plans","verified_calls","raw_sr","net_progress_m",
              "positive_progress_m","proposal_calls","verifier_calls","mean_error_m"):
        v=[r[k] for r in rows if r.get(k) is not None]
        if v:
            out[k]=mean(v)
    if rows[0]["arm"]=="A4-fixed":
        return out
    for k in ("scans","opportunity","first_valid","first_null","all_null","model_pick","retry","retry_valid",
              "retry_pick","reject","model_move","score_move","geometric_move","score_changed","look","check",
              "stop","approach","policy_checked","triggered","repair","escape","terminal_look","terminal_alternative","repair_move",
              "policy_move","moved","xy_revisit","consecutive_repeat","cycle","proposal_target","target_reports",
              "has_report","far_reports","issued","eligible_rejection","hit_policy","no_options","map_resets",
              "unknown_plans","unknown_recovered","depth_frames","dropped","over","input_tokens",
              "output_tokens","cache_tokens","tokens","bsplines","plans","accepted"):
        out[k+"_total"]=sum((x.get(k) or 0) for x in rows)
    out.update(first_pick_rate=rate(total("first_valid"),total("opportunity")),
               final_pick_rate=rate(total("model_pick"),total("opportunity")),
               retry_rate=rate(total("retry_valid"),total("retry")),
               reject_repair_rate=rate(total("repair"),total("reject")),
               reject_move_rate=rate(total("repair_move"),total("reject")),
               trigger_rate=rate(total("triggered"),total("scans")),trigger_episode_rate=rate(total("hit_policy"),n),
               repeat_rate=rate(total("xy_revisit"),sum(max(0,x["scans"]-1) for x in rows)),
               plan_rate=rate(total("accepted"),total("plans")),
               target_rate=rate(total("has_report"),n),
               far_report_rate=rate(total("far_reports"),total("target_reports")),
               progress_per_m=rate(total("positive_progress_m"),total("path_m")),
               area_per_m=rate(sum(r["added_m2"] for r in rows if r["added_m2"] is not None),
                               sum(r["path_m"] for r in rows if r["added_m2"] is not None)),
               cost_per_success=rate(total("cost_cny"),total("sr")),
               avg_model_s=rate(total("model_seconds"),total("vlm_calls")),
               max_gap_s=max(x["max_gap_s"] for x in rows))
    return out


def paired(rows,base,arm,phase,intervals=True):
    left={r["episode"]:r for r in rows if r["arm"]==base}
    right={r["episode"]:r for r in rows if r["arm"]==arm}
    common=sorted(set(left)&set(right))
    if not common:
        return {},[]
    per=[]
    cols=("sr","spl","osr","collision","dts","closest_m","wall_s","path_m","surveys","vlm_calls",
          "cost_cny","xy_revisit","cycle","coverage_m2","model_seconds","plans","net_progress_m")
    for i in common:
        b,a=left[i],right[i]
        delta={k:a[k]-b[k] for k in cols if a.get(k) is not None and b.get(k) is not None}
        per.append(dict(phase=phase,base=base,arm=arm,episode=i,name=a["name"],base_success=b["sr"],
                        arm_success=a["sr"],base_end=b["reason"],arm_end=a["reason"],
                        triggered=a.get("hit_policy"),**delta))
    winners=[r["episode"] for r in per if r["sr"]>0]
    losses=[r["episode"] for r in per if r["sr"]<0]
    both=[r for r in per if r["base_success"] and r["arm_success"]]
    n=len(per)
    res=dict(phase=phase,base=base,arm=arm,n=n,wins=len(winners),losses=len(losses),
             both_success=len(both),both_fail=n-len(winners)-len(losses)-len(both),
             gained=winners,lost=losses,p_exact=exact(len(winners),len(losses)),
             retention=rate(len(both),len(both)+len(losses)),
             both_path_m=mean(r["path_m"] for r in both) if both else None,
             both_wall_s=mean(r["wall_s"] for r in both) if both else None)
    for k in cols:
        vals=[x[k] for x in per if k in x]
        if vals:
            res["delta_"+k]=mean(vals)
            if intervals and k in ("sr","spl","collision","path_m","wall_s","cost_cny"):
                res[k+"_ci"]=bootstrap(vals)
    if intervals:
        res["cluster_sr_ci"]=bootstrap([r["sr"] for r in per],[r["name"] for r in per])
    return res,per


def holm(tests):
    for family in ("prompts","recovery"):
        group=sorted((x for x in tests if x["phase"]==family),key=lambda x:x["p_exact"])
        prior=0.
        for j,x in enumerate(group):
            prior=max(prior,min(1.,(len(group)-j)*x["p_exact"]))
            x["p_holm"]=prior


def compare(rows,winner,intervals=True):
    tests,details=[],[]
    designs=[("A4-fixed","A4","external"),("A4","P1","prompts"),("A4","P3","prompts"),
             ("P1","P3","prompts")]
    if winner:
        designs.extend([(winner,"B1","recovery"),(winner,"B9","recovery")])
    for b,a,f in designs:
        test,per=paired(rows,b,a,f,intervals=intervals)
        if test:
            tests.append(test)
            details.extend(per)
    holm(tests)
    return tests,details
