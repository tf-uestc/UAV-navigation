"""Offline paired contrasts. The 15/36 split is fixed by experiment history."""
from collections import Counter
from statistics import mean

from tools.experiments.ego_phase3 import cohort as third
from tools.experiments.ego_phase3.measures import entry_review, summarize
from tools.experiments.ego_report.audit import require
from tools.experiments.ego_report.stats import paired, rate
from .cohort import TASKS
from .contracts import breakdown

ARMS = ("F3", "L1", "P3", "P1")
SPLITS = {"new36": TASKS, "old15": third.TASKS, "mixed51": tuple(range(51))}
CONTRASTS = (("F3", "L1"), ("P3", "F3"), ("P1", "L1"), ("P1", "F3"), ("P3", "L1"))
DETAILS = ("planner_end", "unknown_end", "timeout_end", "unknown_plans", "limit_end", "rejected_plans",
           "start_inside", "missed", "over", "proposal_calls", "verifier_calls", "retry", "model_move",
           "look", "approach", "added_m2", "score_move", "repair_move", "first_valid", "opportunity",
           "target_reports", "issued", "depth_frames", "ms_per_plan", "end_error_m")


def validate(rows, episodes):
    keys = {(r["episode"], r["arm"]) for r in rows}
    require(len(rows) == len(keys) and keys == {(i, arm) for i in episodes for arm in ARMS},
            "incomplete or duplicated comparison")
    for r in rows:
        i, a = r["episode"], r["arm"]
        period = (3 if i in third.TASKS else 4) if a in ("F3", "L1") else 1
        require(r["period"] == period and r["job_id"] == "%s-%02d" % (a, i)
                and r["prompt"] == ("P3" if a in ("P3", "F3") else "P1")
                and bool(r.get("lidar")) == (a == "L1") and r["sr"] <= r["osr"]
                and r["sr"] >= r["spl"] >= 0 and not (r["sr"] and r["collision"]),
                "misassigned episode, treatment or score")
    for i in episodes:
        require(len({(r["name"], r["task_m"]) for r in rows if r["episode"] == i}) == 1,
                "task annotation mismatch")


def tag(row, history, replies):
    entry_review(row, history)
    count = breakdown(replies)
    require(count["requests"] == row["proposal_calls"] and
            row["proposal_calls"] + row["verifier_calls"] == row["vlm_calls"], "receipt linkage")
    by_step = {x["step"]:x for x in sorted(replies,key=lambda q:q["request"])}
    for step in history:
        q = by_step.get(step["step"], {})
        step["uncertain"] = q.get("uncertain")
        step["max_score"] = q.get("max_score")
    # Model output, controller issue and measurable motion are separate events.
    row["direct_motion"] = sum(bool(s["model_move"] and s["moved"]) for s in history)
    row["rank_motion"] = sum(bool(s["score_move"] and s["moved"]) for s in history)
    row["geometry_motion"] = sum(bool(s["geometric_move"] and s["moved"]) for s in history)
    for kind in ("direct_motion","rank_motion","geometry_motion"):
        require(row[kind] <= row["moved"], "flight count outside motion events")
    last = next((s for s in reversed(sorted(history, key=lambda q:q["step"])) if s["proposal_calls"]), None)
    row["no_site_origin"] = None
    if row["reason"] == "no_site":
        if not last:
            why = "no_proposal"
        elif not last["n_choices"]:
            why = "empty_list"
        elif last.get("uncertain") is True:
            why = "uncertain"
        elif last.get("max_score") is not None and last["max_score"] < .4:
            why = "low_score"
        else:
            why = "other"
        row["no_site_origin"] = why
    row.update(relaxed=int(row["period"] == 4), missing_landmarks=count["missing"],
               changed_receipts=count["newly_valid"], changed_linked=count["linked"],
               changed_episode=int(bool(count["newly_valid"])), schema_end=int(row["detail"] == "schema_failure"),
               distance_end=int(row["detail"] == "distance_limit"))
    require(row["issued"] == sum(x["issued"] for x in history), "missing issued step")


def group(rows, replies, scope):
    data = summarize(rows)
    data.update(scope=scope, schema=breakdown(replies))
    for key in ("proposal_calls", "verifier_calls", "changed_episode", "changed_receipts",
                "schema_end", "distance_end", "changed_linked", "direct_motion", "rank_motion", "geometry_motion"):
        data[key+"_total"] = sum(x[key] for x in rows)
    data["no_site_origins"] = dict(Counter(r["no_site_origin"] for r in rows if r["no_site_origin"]))
    data["failure_details"] = dict(Counter(r["detail"] for r in rows if not r["sr"]))
    data["unreached"] = data["n"] - data["entered"]
    data["travel_per_observation_m"] = rate(sum(r["path_m"] for r in rows), data["scans_total"])
    data["coverage_per_m"] = rate(sum((r["added_m2"] or 0) for r in rows), sum(r["path_m"] for r in rows))
    data["outside_starts"] = sum(not x["start_inside"] for x in rows)
    data["outside_success"] = sum(x["sr"] for x in rows if not x["start_inside"])
    data["has_optional"] = sum(x["period"] == 4 for x in rows)
    require(data["schema"]["requests"] == data["proposal_calls_total"], "incomplete response summary")
    return data


def contrast(rows, ref, other, scope, intervals=True):
    stat, pairs = paired(rows, ref, other, scope, intervals)
    stat["primary"] = scope == "new36" and (ref, other) == ("F3", "L1")
    if not stat["primary"]:
        stat.pop("p_exact", None)
    table = {(x["arm"], x["episode"]): x for x in rows}
    for r in pairs:
        i = r["episode"]
        a, b = table[ref, i], table[other, i]
        r.update(base_detail=a["detail"], arm_detail=b["detail"],
                 base_period=a["period"], arm_period=b["period"],
                 base_inside=a["start_inside"], arm_inside=b["start_inside"])
        for k in DETAILS:
            if a.get(k) is not None and b.get(k) is not None:
                r[k] = b[k]-a[k]
    for k in DETAILS:
        values = [r[k] for r in pairs if k in r]
        if values:
            stat["delta_"+k] = mean(values)
    stat.update(different_start_gate=[r["episode"] for r in pairs if r["arm_inside"] != r["base_inside"]],
                avoided_planner_end=[r["episode"] for r in pairs if r["planner_end"] < 0],
                avoided_and_succeeded=[r["episode"] for r in pairs if r["planner_end"] < 0 and r["arm_success"]],
                one_or_both=stat["n"] - stat["both_fail"])
    return stat, pairs


def compare(rows, replies, intervals=True, splits=None):
    tables, results, records = {}, [], []
    for scope, episodes in (splits or SPLITS).items():
        current = [r for r in rows if r["episode"] in episodes]
        validate(current, episodes)
        tables[scope] = {}
        for arm in ARMS:
            selected = [x for x in current if x["arm"] == arm]
            props = [x for x in replies if x["episode"] in episodes and x["arm"] == arm]
            tables[scope][arm] = group(selected, props, scope)
        for base, arm in CONTRASTS:
            outcome, pairs = contrast(current, base, arm, scope, intervals)
            require(outcome["n"] == len(episodes) and outcome["wins"]-outcome["losses"] ==
                    tables[scope][arm]["success"]-tables[scope][base]["success"], "unpaired outcome")
            results.append(outcome)
            records.extend(pairs)
    return tables, results, records
