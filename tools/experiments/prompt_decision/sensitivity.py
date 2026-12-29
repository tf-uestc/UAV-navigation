"""Post-freeze sensitivity analyses. No API calls, online action or override of the sealed results."""
import argparse
from collections import Counter, defaultdict
from pathlib import Path

from benchmarks.uav_on.dataset import read_tasks
from navigation_core.perception.prompt_decision import resolve, unpack, validate
from .common import ARMS, read, table, paths, folder
from .freeze import target_error
from .metrics import LABELS, mean, n, view


def optional_landmarks(obj, ids, arm):
    """Only an absent optional list can be replaced. Never impute a site, box, score or state."""
    if "landmarks" in obj or validate(obj, ids, arm, require_landmarks=True) != "schema":
        return None
    patched = dict(obj, landmarks=[])
    if validate(patched, ids, arm) is not None:
        return None
    return patched


def format_audit(root, old, data, rows, choices):
    index = paths(old)
    tasks = {int(t["episode_id"]): t for t in read_tasks(data, "CabinLake")}
    changes = []
    for r in rows:
        if r["arm"] == "A4" or r["first_fault"] != "schema":
            continue
        key, arm = r["key"], r["arm"]
        phase = "refine" if r["group"] == "tune" else "test"
        base = root/"receipts"/phase/key/arm
        first, second = read(base/"1.json"), read(base/"2.json")
        ids = set(choices[key])
        obj = unpack(first["reply"])
        missing = "+".join(sorted({"site", "target", "reason", "landmarks"} - obj.keys()))
        patched = optional_landmarks(obj, ids, arm)
        rec = dict(group=r["group"], key=key, arm=arm, absent=missing, eligible=int(patched is not None),
                   original=r["intent"], raw_after_retry=r["last_site_raw"], original_supported=r["evidence5"],
                   illustrative_action=None, raw_on_first=r["first_site_raw"], illustrative_supported=None,
                   calls_avoidable=0, units_avoidable=0, seconds_avoidable=0., delta=0)
        if patched:
            decision = resolve(patched, ids, arm)
            act = decision["intent"]
            supported = 0
            if act == "CHECK":
                d = target_error(folder(index,key), tasks[r["episode"]], patched["target"])
                supported = int(d is not None and d <= 5)
            elif act == "SELECT":
                supported = choices[key][decision["site"]]["first_supported"]
            rec.update(illustrative_action=act, illustrative_supported=supported, calls_avoidable=1,
                       units_avoidable=second["charge"], seconds_avoidable=second["seconds"],
                       delta=supported-r["evidence5"])
        changes.append(rec)
    table(root/"tables/field-omissions.csv", changes)
    summary = []
    for split in ("main","paired","tune"):
        for arm in ARMS:
            batch = [x for x in view(rows,split) if x["arm"] == arm]
            entries = [x for x in view(changes,split) if x["arm"] == arm]
            eligible = n(entries,"eligible")
            summary.append(dict(
                split=split, arm=arm, n=len(batch), schema=len(entries), missing_only_landmarks=eligible,
                original_retries=n(batch,"retried"), remaining_retries=n(batch,"retried")-eligible,
                original_calls=n(batch,"calls"), illustrative_calls=n(batch,"calls")-eligible,
                original_accepted=n(batch,"accepted"),
                illustrative_accepted=n(batch,"accepted")+sum(r["eligible"] and r["original"] == "HALT" for r in entries),
                original_supported=n(batch,"evidence5"), illustrative_supported=n(batch,"evidence5")+n(entries,"delta"),
                more=sum(r["delta"]>0 for r in entries), less=sum(r["delta"]<0 for r in entries),
                avoidable_cny=n(entries,"units_avoidable")/1e7,
                avoidable_seconds=round(sum(r["seconds_avoidable"] for r in entries),4)))
    table(root/"tables/format-sensitivity.csv", summary)


def assess_shared(bykey, split):
    """Keep the intersection fixed when comparing route choices."""
    records = []
    for cohort, condition in (
        ("all_select",lambda b: all(x["select"] for x in b.values())),
        ("all_select_with_option", lambda b: b["A4"]["achievable"] and all(x["select"] for x in b.values())),
        ("all_with_option",lambda b: b["A4"]["achievable"])):
        for a in LABELS:
            batch = [b[a] for b in bykey.values() if condition(b)]
            if not batch:
                continue
            records.append(dict(split=split, cohort=cohort, arm=a, n=len(batch),
                                select=n(batch,"select"), first=n(batch,"first_supported"),
                                whole=n(batch,"full_supported"), near=n(batch,"near5"),
                                revisit=n(batch,"revisit_first"), length=mean(r["length"] for r in batch),
                                gain=mean(r["gain"] for r in batch), first_gain=mean(r["first_gain"] for r in batch),
                                efficiency=mean(r["efficiency"] for r in batch), progress=mean(r["progress_m"] for r in batch)))
    return records


def transitions(bykey, split):
    """Break changes down by the historical action. Outcome labels never enter the proposal."""
    counts = Counter()
    for b in bykey.values():
        a = b["A4"]
        for arm in ARMS:
            x = b[arm]
            counts[arm,a["intent"],x["intent"],a["evidence5"],x["evidence5"]] += 1
    return [dict(split=split,arm=arm,historical=old,proposed=new,historical_supported=h,
                 proposed_supported=p,n=num) for (arm,old,new,h,p),num in sorted(counts.items())]

def score_rank(choices, scores, supported_only):
    if set(choices) != set(scores):
        raise ValueError("unexpected score IDs")
    viable = [i for i in choices if not supported_only or choices[i]["first_supported"]]
    if not viable:
        return None
    return min(viable, key=lambda i:(-scores[i], i))


def ranking_check(bykey, choices, detail, split):
    # Diagnostics on sites already offered in the same states. No new reward for abstaining or rerouting.
    modes = defaultdict(list)
    for key,b in bykey.items():
        r = b["P3"]
        if not r["select"]:
            continue
        options, scores = choices[key], detail[key]["P3"]["scores"]
        for tag, values in (("semantic", scores),
                            ("gain_per_cost", {i:s["efficiency"] for i,s in options.items()}),
                            ("shortest", {i:-s["length"] for i,s in options.items()})):
            for guard in (False, True):
                index = score_rank(options, values, guard)
                if tag=="semantic" and not guard and index!=r["selected"]:
                    raise ValueError("score order changed")
                modes[tag,guard].append((r["selected"], index, options.get(index)))
    result = []
    for (tag,guard), items in modes.items():
        rows = [s for _,_,s in items if s is not None]
        result.append(dict(split=split, method=tag, restrict_to_supported=int(guard),
                           n=len(items), available=len(rows), no_option=len(items)-len(rows),
                           same_as_P3=sum(a==i for a,i,s in items), first=n(rows,"first_supported"),
                           whole=n(rows,"full_supported"), revisit=n(rows,"revisit_first"),
                           length=mean(s["length"] for s in rows), gain=mean(s["gain"] for s in rows),
                           first_gain=mean(s["first_gain"] for s in rows),
                           efficiency=mean(s["efficiency"] for s in rows)))
    return result


def analyze(root, old, data):
    rows = read(root/"audit/paired.json")
    detail = read(root/"audit/paired-detail.json")
    choices = defaultdict(dict)
    for r in read(root/"audit/routes.json"):
        choices[r["state"]][r["site"]] = r
    format_audit(root,old,data,rows,choices)
    shared, flow, ranks = [], [], []
    for split in ("main","paired","tune","persistent"):
        bykey = defaultdict(dict)
        for r in view(rows,split):
            bykey[r["key"]][r["arm"]] = r
        if any(set(b)!=set(LABELS) for b in bykey.values()):
            raise ValueError("unpaired")
        shared += assess_shared(bykey,split)
        flow += transitions(bykey,split)
        ranks += ranking_check(bykey,choices,detail,split)
    table(root/"tables/shared-sites.csv", shared)
    table(root/"tables/transitions.csv", flow)
    table(root/"tables/ranking-check.csv", ranks)
    print("post-hoc only",len(shared),len(flow),len(ranks))


if __name__ == "__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for key in ("root","old","data"):
        p.add_argument(key,type=Path)
    args=p.parse_args()
    analyze(args.root,args.old,args.data)
