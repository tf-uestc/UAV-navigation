"""Fixed denominators, paired task-cluster intervals and error decomposition."""
import argparse
from collections import Counter, defaultdict
import itertools
from pathlib import Path

import numpy as np

from .common import ARMS, read, save, table
from .evaluate import evaluate

LABELS = ("A4", *ARMS)


def n(rows, name):
    return sum(int(r[name]) for r in rows if r[name] is not None)


def mean(values):
    x = [v for v in values if v is not None]
    return sum(x)/len(x) if x else None


def view(rows, split):
    if split == "paired":
        return [r for r in rows if r["group"] != "tune"]
    if split == "persistent":
        return [r for r in rows if r["stuck"]]
    return [r for r in rows if r["group"] == split]


def summary(rows):
    multi = [r for r in rows if r["nsites"] > 1]
    possible = [r for r in rows if r["nsites"]]
    box = [r for r in rows if r["check"]]
    selected = [r for r in rows if r["select"]]
    valid_sites = [r for r in rows if r["preserve_id"] is not None]
    base_accepted = [r for r in rows if r["keep_evidence"] is not None]
    feasible = [r for r in selected if r["achievable"]]
    no_support = [r for r in selected if not r["first_supported"]]
    out = dict(n=len(rows), episodes=len(set(r["episode"] for r in rows)), multi=len(multi),
               has_site=len(possible), single=len(possible)-len(multi), empty=len(rows)-len(possible),
               multi_first=n(multi, "first_id"), multi_last=n(multi,"final_id"),
               explicit_first=n(multi, "first_explicit"), multi_move=n(multi,"select"),
               first_with_sites=n(possible,"first_id"), last_with_sites=n(possible,"final_id"),
               halt=sum(r["intent"] == "HALT" for r in rows), auto=sum(r["intent"] == "AUTO" for r in rows),
               look_nonempty=n(possible,"look"), look_room=n(rows,"look_room"),
               old_id_n=len(valid_sites), old_select_n=sum(r["same_select"] is not None for r in rows),
               old_evidence_n=len(base_accepted), old_lost=len(base_accepted)-n(base_accepted,"keep_evidence"),
               other_n=len(rows)-len(base_accepted),
               feasible_selection_n=len(feasible), achievable_alternative=sum(r["achievable"] for r in no_support),
               all_blocked=sum(not r["achievable"] for r in no_support),
               projected_n=len([r for r in box if r["error_m"] is not None]),
               verified_n=n(rows,"old_verified"), checked_verified=n(box,"old_verified"),
               near_verified=sum(r["old_verified"] and r["near5"] for r in rows),
               checked_outside=sum(not r["old_verified"] for r in box),
               tight_n=sum(r["in_fov"] and r["check"] for r in rows),
               unverified_near=sum(not r["old_verified"] and r["near5"] for r in rows))
    for k in ("first_ok accepted first_null_pair fallback retried retry_ok select direct ranked overridden look check "
              "near3 near5 near10 center_in_box severe weak evidence3 evidence5 evidence10 nominal_evidence first_supported "
              "full_supported nominal nominal_full invalid_move revisit revisit_first preserve_id same_select "
              "keep_evidence keep_action new_evidence calls tokens old_in_range uncertain").split():
        out[k] = n(rows, k)
    for k in ("gain length efficiency first_gain relative_gain margin progress_m error_m turns moves seconds best_score gap").split():
        out["mean_"+k] = mean(r[k] for r in rows)
    out["seconds"] = sum(r["seconds"] for r in rows)
    out["p95_s"] = float(np.percentile([r["seconds"] for r in rows], 95))
    out["cost_cny"] = n(rows,"units")/1e7
    if out["check"]+out["select"]+out["look"]+out["halt"]+out["auto"] != len(rows):
        raise ValueError("intent accounting")
    if out["first_supported"]+out["near5"] != out["evidence5"]:
        raise ValueError("double counted evidence")
    return out


def arm_order(stats):
    return sorted(ARMS, key=lambda a: (-stats[a]["evidence5"], stats[a]["severe"], stats[a]["calls"], a))


def interval(rows, reps=10000):
    # Resample whole source episodes, keeping all arms and repeated observations together.
    arms = {a: {r["key"]:r for r in rows if r["arm"] == a} for a in LABELS}
    if any(set(arms[a]) != set(arms["A4"]) for a in ARMS):
        raise ValueError("unpaired sample")
    keys = sorted(arms["A4"])
    ids = sorted(set(k[:2] for k in keys))
    group = np.array([[int(k[:2] == e) for k in keys] for e in ids])
    rng = np.random.default_rng(122851)
    w = rng.multinomial(len(ids), np.ones(len(ids))/len(ids), size=reps)
    size = group.sum(axis=1)
    denom = w@size
    result = []
    for ref, arm in itertools.combinations(LABELS, 2):
        for field in ("evidence5", "evidence3", "evidence10", "first_ok", "supported_move", "near5",
                      "severe", "calls", "cost_cny", "seconds", "look", "nominal_evidence"):
            delta = np.array([arms[arm][k][field]-arms[ref][k][field] for k in keys], float)
            by_task = group@delta
            draws = (w@by_task)/denom
            lo, hi = np.percentile(draws, [2.5, 97.5])
            result.append(dict(reference=ref, arm=arm, metric=field, tasks=len(ids), pairs=len(keys),
                               more=int(sum(delta>0)), less=int(sum(delta<0)), tied=int(sum(delta==0)),
                               delta=float(delta.mean()), low=float(lo), high=float(hi),
                               task_mean_delta=float((by_task/size).mean()),
                               tasks_more=int(sum(by_task>0)), tasks_less=int(sum(by_task<0))))
    return result


def stratify(rows):
    filters = dict(
        historic_success=lambda r:r["hist_success"], historic_failure=lambda r:not r["hist_success"],
        historic_verified=lambda r:r["old_verified"], historic_unverified=lambda r:not r["old_verified"],
        legacy20=lambda r:r["old_source"]=="history20", later31=lambda r:r["old_source"]=="new31",
        in_range=lambda r:r["old_in_range"], outside=lambda r:not r["old_in_range"],
        no_site=lambda r:r["nsites"]==0, one=lambda r:r["nsites"]==1,
        two=lambda r:r["nsites"]==2, three=lambda r:r["nsites"]==3, four=lambda r:r["nsites"]==4,
        has_feasible=lambda r:r["achievable"], no_feasible=lambda r:not r["achievable"] and r["nsites"])
    return [dict(stratum=label, arm=arm, **summary(batch)) for label, fn in filters.items()
            for arm in LABELS for batch in [[r for r in rows if r["arm"]==arm and fn(r)]] if batch]


def ledger(root):
    overall = []
    receipts = []
    for phase in ("pilot", "tune", "refine", "test"):
        files = sorted((root/"receipts"/phase).glob("*/*/*.json"))
        if not files:
            continue
        for path in files:
            d = read(path)
            if d["status"] != "done":
                raise ValueError("unsettled request")
            u = d["usage"]
            receipts.append(dict(phase=phase, arm=d["arm"], state=d["state"], attempt=d["attempt"], utc=d["utc"],
                                 seconds=d["seconds"], http=d["http"], fault=d["fault"] or "", sent_bytes=d["sent_bytes"],
                                 input_tokens=u["prompt_tokens"], cached=(u.get("prompt_tokens_details") or {}).get("cached_tokens", 0),
                                 output_tokens=u["completion_tokens"], cost_units=d["charge"], signature=d["input_sha256"]))
        data = [r for r in receipts if r["phase"] == phase]
        overall.append(dict(phase=phase, n=len(data), errors=sum(bool(r["fault"]) for r in data),
                            seconds_total=sum(r["seconds"] for r in data), input=n(data,"input_tokens"),
                            cached=n(data,"cached"), output=n(data,"output_tokens"),
                            sent_mb=n(data,"sent_bytes")/1e6, cost_cny=n(data,"cost_units")/1e7))
    table(root/"tables/billing.csv", overall)
    table(root/"tables/requests.csv", receipts)
    return overall


def write(root, rows, dev=False):
    groups = {}
    for split in ("tune","persistent") if dev else ("tune","persistent","main","extra","paired"):
        selected = view(rows, split)
        arms = {a:summary([r for r in selected if r["arm"]==a]) for a in LABELS}
        groups[split] = arms
    output = [dict(split=s, arm=arm, **stats) for s, arms in groups.items() for arm, stats in arms.items()]
    if dev:
        table(root/"tables/dev-summary.csv", output)
        return
    table(root/"tables/summary.csv", output)
    holdout = view(rows, "main")
    pair = interval(holdout)
    table(root/"tables/intervals.csv", pair)
    table(root/"tables/strata.csv", [dict(split=s, **r) for s in ("main","paired")
                                    for r in stratify(view(rows, s))])
    table(root/"tables/by-task.csv", [dict(episode=e, arm=arm, **summary(
        [x for x in holdout if x["episode"]==e and x["arm"]==arm]))
        for e in sorted(set(r["episode"] for r in holdout)) for arm in LABELS])
    diagnoses = []
    for s in groups:
        counter = Counter((r["arm"], r["intent"], r["diagnosis"]) for r in view(rows, s))
        diagnoses += [dict(split=s, arm=a, intent=i, reason=d, count=n1)
                      for (a,i,d),n1 in sorted(counter.items())]
    table(root/"tables/failures.csv", diagnoses)
    order = arm_order(groups["main"])
    data = dict(groups=groups, order=order, paired=pair, billing=ledger(root))
    save(root/"audit/metrics.json", data)
    print("unseen task order", order)
    for a,s in groups["main"].items():
        print(a, {k:s[k] for k in "n multi multi_first accepted select check look first_supported near5 evidence5".split()})


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    for key in ("root","old","data"):
        p.add_argument(key, type=Path)
    p.add_argument("--dev", action="store_true")
    a = p.parse_args()
    write(a.root, evaluate(a.root, a.old, a.data, a.dev), a.dev)
