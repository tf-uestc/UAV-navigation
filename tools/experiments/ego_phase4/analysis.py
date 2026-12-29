"""Recompute CabinLake scores, trajectories, prompt contracts and paired tables offline."""
from collections import Counter, defaultdict
import argparse
import json
from pathlib import Path

from tools.experiments.ego_phase3.analysis import live_row
from tools.experiments.ego_phase3.first_view import compare_inputs, request_summary
from tools.experiments.ego_phase3.measures import motion_diagnostics
from tools.experiments.ego_phase3.verify import scene, trials, verify_batch
from tools.experiments.ego_report.aggregate import slim
from tools.experiments.ego_report.audit import close, lines, read, require, write_csv
from tools.experiments.ego_report.coverage import load as masks
from tools.experiments.ego_report.evidence import atomic, file_hash
from tools.experiments.ego_report.stats import aggregate
from . import cohort, contracts, heading, settle
from .compare import ARMS, SPLITS, compare, tag
from .frontiers import analyze as frontier_checks

TASK_HASH = "dca095559d78420e70a28b617d9010e627825d9ad5f791a94d455b4d2078007f"


def note(dest, data):
    dest.parent.mkdir(parents=True, exist_ok=True)
    dest.write_text(json.dumps(slim(data), ensure_ascii=False, separators=(",", ":"),
                               sort_keys=True, allow_nan=False), encoding="utf8")


def attempt(root, r):
    a, = (root/r["folder"]).glob("CabinLake/ego-px4_sitl/B0/*/mission/*/attempt-*")
    return a


def original_rows(first, prior, original, phase3):
    """Keep the 51 original P1 and P3 outcomes and 15 paired strict reruns unchanged."""
    rows, steps, tracks, inputs = [], [], {}, {}
    for data, root, arms, period in ((first, original/"raw", ("P1", "P3"), 1),
                                     (prior, phase3/"raw", ("F3", "L1"), 3)):
        for row in data["rows"]:
            if row["arm"] not in arms:
                continue
            key = row["job_id"]
            a = attempt(root, row)
            inputs[key] = request_summary(a/"step-000")
            if period == 1:
                tr = lines(a/"trajectory.jsonl")
                require(len(tr) == row["samples"], "parent sample count")
                motion_diagnostics(row, lines(a/"events.jsonl"), tr)
                row.update(period=1, profile="depth", prompt=row["arm"])
            steps.extend(s for s in data["steps"] if s["job_id"] == key)
            tracks[key] = data["tracks"][key]
            rows.append(row)
    require(len(rows) == len(tracks) == 132, "wrong reused episodes")
    return rows, steps, tracks, inputs


def operations(f, dest, annotations, prior):
    official, completed, attempts, ledger, ops = verify_batch(f, annotations, cohort, contracts.FLIGHT)
    history = lines(f/"events.jsonl")
    starts = [r for r in history if r["event"] == "start"]
    require(starts and all(e["adapter_sha256"] == contracts.ADAPTER and
                           e["dispatcher_sha256"] == contracts.SCHEDULER and
                           e["limit"] == 72 and e["revision"] == contracts.FLIGHT for e in starts),
            "different dispatcher, adapter or scope")
    coverage = masks(dest/"bundles/masks.xz")
    require(set(coverage) == set(official), "coverage mismatch")
    faults = read(dest/"audit/interruptions.json")
    other = [a for a in attempts if a["state"] != "COMPLETED"]
    require(len(faults) == len(other) and all(
        (x["id"], x["n"], x["slot"], x["elapsed"]) == (a["id"], a["n"], a["slot"], a["duration"])
        for x, a in zip(faults, other)), "different interrupted attempts")
    corrections = []
    for evt in (x for x in history if x["event"]=="heading_recovery"):
        job,n = evt["job"],evt["n"]
        failed, = [a for a in other if a["id"]==job and a["n"]==n]
        following, = [a for a in attempts if a["id"]==job and a["n"]==n+1]
        require(failed["reason"]==evt["prior"]==heading.REJECT and
                failed["ended"] <= evt["t"] <= following["began"] and
                evt["recovery_sha256"]==heading.SHA and
                not any(a["began"] < evt["t"] < a["ended"] for a in attempts) and
                not any(x["job"]==job and x["began"]<=evt["t"] for x in ledger),
                "invalid startup recovery")
        for x in (q for q in faults if q["id"]==job and q["n"]<=n):
            require(not any(x[k] for k in ("requests","finished","plans","scoring")),
                    "recorded activity before startup recovery")
        log, = (f/failed["folder"]).rglob("events.jsonl")
        gate, = [x for x in lines(log) if x["event"]=="heading_gate"]
        require(abs(gate["residual_deg"])>3 and close(gate["residual_deg"],evt["residual_deg"]),
                "different rejected registration")
        corrections.append(dict(job=job,n=n,residual_deg=gate["residual_deg"]))
    longer_waits = []
    for pos,evt in enumerate(history):
        if evt["event"]!="settling_choice":
            continue
        admitted = history[pos+1]
        k,n = evt["job"],evt["n"]
        attempt, = [a for a in attempts if a["id"]==k and a["n"]==n]
        prior_rejects = sum(x["id"]==k and x["n"]<n and x["reason"]==heading.REJECT for x in other)
        require(k=="F3-41" and evt["selector_sha256"]==settle.SHA and
                evt["dispatcher_sha256"]==contracts.SCHEDULER and evt["adapter_sha256"]==contracts.ADAPTER and
                admitted["event"]=="admission" and admitted["job"]==k and
                evt["delay_s"]==admitted["delay_s"]==36 and
                evt["prior_heading_rejections"]==prior_rejects>=2 and
                sum(x["ended"] < attempt["began"] for x in completed.values())==71 and
                attempt["began"]<=evt["t"]<=attempt["ended"], "unexpected preflight wait")
        if attempt["state"]=="COMPLETED":
            log, = (f/attempt["folder"]).rglob("events.jsonl")
            records = lines(log)
            events = [e["event"] for e in records]
            positions = [events.index(name) for name in
                         ("startup_extension","startup_ready","armed","heading_gate","registered","spawn_check")]
            require(positions==sorted(positions) and records[positions[0]]["seconds"]==36 and
                    abs(records[positions[3]]["residual_deg"])<=3, "wrong pre-scoring sequence")
        longer_waits.append(n)
    ops.update(preflight_interruptions=sum(not x["scoring"] for x in faults),
               heading_recoveries=corrections,settling_attempts=longer_waits,
               interruption_categories=dict(Counter("heading_gate" if a["reason"]==heading.REJECT
                                                    else x["category"] for x,a in zip(faults,other))),
               interrupted_s=sum(x["elapsed"] for x in faults),
               campaign_start=prior["ops"]["campaign_start"], previous_ended=prior["ops"]["ended"],
               hours=(ops["ended"]-ops["began"])/3600)
    require(ops["began"] >= ops["previous_ended"] and ops["ended"]-ops["campaign_start"] < 48*3600,
            "campaign timing")
    return official, completed, attempts, ledger, ops, coverage


def live(dest, previous, annotations, prior, partial):
    f = dest/"raw"
    official = ledger = coverage = None
    ops, attempts = {}, []
    if not partial:
        official, completed, attempts, ledger, ops, coverage = operations(f, dest, annotations, prior)
    rows, steps, plans, tracks, contacts, props, inputs = [], [], [], {}, [], [], {}
    for item in trials(f, annotations, official, ledger, design=cohort, flight=contracts.FLIGHT, strict=False):
        r, events, track, history, contact = live_row(item, coverage, previous)
        key, folder = r["job_id"], item[2]
        r["period"] = 4
        if not partial:
            a = completed[key]
            require((r["folder"], r["slot"], r["attempt"]) == (a["folder"], a["slot"], a["n"]),
                    "different attempt identity")
            r.update(total_s=a["duration"], three_share=a["three_share"])
        contracts_row = contracts.contracts(folder, r, history)
        props.extend(contracts_row)
        inputs[key] = request_summary(folder/"step-000")
        if r["collision"]:
            contacts.append(dict(job_id=key, **contact))
        rows.append(r)
        steps.extend(history)
        tracks[key] = track
        plans.extend(events)
    stats = dict(verified=len(rows), samples=sum(r["samples"] for r in rows),
                 calls=sum(x["verified_calls"] for x in rows), finished_cny=round(sum(x["cost_cny"] for x in rows), 7),
                 collisions=sum(x["collision"] for x in rows), lidar_runs=sum(x["lidar"] for x in rows),
                 fused=sum(x["fused"] for x in rows), points=sum(x["points_fused"] for x in rows),
                 scores={k: [sum(r["sr"] for r in rows if r["arm"] == k),
                             sum(r["arm"] == k for r in rows)] for k in cohort.ARMS},
                 faults=dict(Counter(x["detail"] for x in rows if not x["sr"])),
                 accepted_by_change=sum(q["changed"] for q in props))
    print(json.dumps(stats), flush=True)
    if partial:
        note(dest/"status/interim.json", dict(sanity=stats, rows=rows, replies=props, tracks=tracks))
        return
    require(len(rows) == 72 and stats["lidar_runs"] == 36 and
            stats["calls"] + ops["extra_calls"] == ops["requests"], "missing jobs or calls")
    ops["extra_cny"] = round(ops["actual_cny"]-stats["finished_cny"], 7)
    require(ops["extra_cny"] >= 0 and (ops["extra_calls"] > 0) == (ops["extra_cny"] > 0), "interruption cost")
    stats.update(revision=contracts.FLIGHT, admission=contracts.ADAPTER, dispatcher=contracts.SCHEDULER,
                 source_first=contracts.HISTORY["dataset.json"], source_third=contracts.PARENT,
                 annotations=TASK_HASH, rerun_ids=sorted(x["job_id"] for x in rows),
                 proposal_texts=sum(r["rebuilt_prompts"] for r in rows),
                 corrective_texts=sum(r["rebuilt_repairs"] for r in rows),
                 verification_calls=sum(r["verifier_calls"] for r in rows),
                 grid_count=sum(len(v) for v in coverage.values()), bsplines=sum(x["bsplines"] for x in rows),
                 depth_frames=sum(x["depth_frames"] for x in rows), max_gap_s=max(x["max_gap_s"] for x in rows),
                 max_initial_m=max(x["start_error_m"] for x in rows),
                 max_initial_deg=max(x["yaw_error_deg"] for x in rows), beyond_limit=sum(x["over"] for x in rows),
                 setup_checked=sum(x["setup_checked"] for x in rows),
                 evidence=[dict(file=p.name, sha256=file_hash(p), bytes=p.stat().st_size)
                           for p in sorted((dest/"bundles").glob("*")) if p.is_file()])
    require(stats["proposal_texts"] + stats["verification_calls"] == stats["calls"], "role counts")
    return rows, steps, tracks, props, inputs, stats, plans, contacts, attempts, ops


def first_decision(s):
    """Only issued actions count. Local candidate letters cannot be matched across runs."""
    if not s["issued"]:
        return "not_issued"
    return "approach" if s["approach"] else s["action"]


def input_summary(tests, pairs, inputs, steps):
    first = {}
    for s in steps:
        if s["step"] == "step-000":
            require(s["job_id"] not in first, "duplicate first observation")
            first[s["job_id"]] = s
    for p in pairs:
        i = p["episode"]
        keys = ["%s-%02d" % (p[side], i) for side in ("base","arm")]
        p.update(compare_inputs(*(inputs[k] for k in keys)))
        p["both_initial"] = int(all(k in first for k in keys))
        for k, side in zip(keys,("base","arm")):
            s = first.get(k)
            p[side+"_first_verified"] = int(s["verified"]) if s else None
            p[side+"_first_action"] = first_decision(s) if s else None
            p[side+"_first_choices"] = s["n_choices"] if s else None
    for t in tests:
        rows = [q for q in pairs if (q["phase"], q["base"], q["arm"]) == (t["phase"], t["base"], t["arm"])]
        require(len(rows) == t["n"], "input pairs")
        for key in ("proposal_available", "proposal_identical_text", "proposal_identical_input",
                    "verifier_available", "verifier_identical_input"):
            t[key] = sum((r[key] or 0) for r in rows)
        t["identical_views"] = sum(r["identical_views"] == 4 for r in rows)
        cohort_rows = [x for x in rows if x["both_initial"]]
        t["initial_n"] = len(cohort_rows)
        for side in ("base","arm"):
            t[side+"_first_verified"] = sum(x[side+"_first_verified"] for x in cohort_rows)
        t["first_action_diff"] = sum(x["base_first_action"]!=x["arm_first_action"] for x in cohort_rows)
        t["lost_first_verification"] = [x["episode"] for x in cohort_rows
                                        if x["base_first_verified"] and not x["arm_first_verified"]]
        t["lost_both_verification_and_success"] = [i for i in t["lost_first_verification"] if i in t["lost"]]


def references(first, prior):
    history = prior["history"]
    require(len(history) == 6, "historical arms")
    for g in history:
        rows = [x for x in first["rows"] if x["arm"] == g["arm"]]
        require(len(rows) == 51 and {r["episode"] for r in rows} == set(range(51))
                and g["success"] == sum(r["sr"] for r in rows)
                and g["collisions"] == sum(r["collision"] for r in rows)
                and all(abs(g[m]-sum(r[m] for r in rows)/51) < 1e-6 for m in ("sr", "spl", "osr")),
                "inconsistent earlier totals")
    return history


def build(dest, original, phase3, dataset, partial=False, parents_only=False):
    require(file_hash(dataset/"valset/CabinLake.json") == TASK_HASH, "wrong task set")
    annotations = scene(dataset)
    first, prior = contracts.parents(original, phase3, dest/"protocol")
    original_p1 = {r["episode"]: r for r in first["rows"] if r["arm"] == "P1"}
    if not parents_only:
        batch = live(dest, original_p1, annotations, prior, partial)
        if partial:
            return
        fresh, history, new_tracks, replies, payloads, check, plans, contacts, attempts, ops = batch
    rows, steps, tracks, inputs = original_rows(first, prior, original, phase3)
    old = contracts.history(first, prior, original, phase3, annotations)
    prior_table = references(first, prior)
    if parents_only:
        fresh, history, new_tracks, replies, payloads = [], [], {}, [], {}
    rows.extend(fresh)
    steps.extend(history)
    tracks.update(new_tracks)
    inputs.update(payloads)
    replies.extend(q for q in old if q["arm"] in ARMS)
    lookup, response = defaultdict(list), defaultdict(list)
    for s in steps:
        lookup[s["job_id"]].append(s)
    for q in replies:
        response[q["job_id"]].append(q)
    rows.sort(key=lambda r: (r["episode"], ARMS.index(r["arm"])))
    for r in rows:
        tag(r, lookup[r["job_id"]], response[r["job_id"]])
    groups, tests, pairs = compare(rows, replies, splits={"old15": SPLITS["old15"]} if parents_only else None)
    input_summary(tests, pairs, inputs, steps)
    if parents_only:
        known = {k: aggregate([x for x in rows if x["arm"] == k and x["episode"] in cohort.TASKS])
                 for k in ("P1", "P3")}
        note(dest/"status/parents.json", dict(old15=groups["old15"], original36=known,
                                             tests=tests, pairs=pairs, replies=contracts.table(old),
                                             history=prior_table))
        print({k: [r["success"], r["n"], round(r["spl"], 4)] for k, r in known.items()})
        return
    require(len(rows) == len(tracks) == 204 and len(tests) == 15 and len(pairs) == 510, "pair counts")
    grids = frontier_checks(dest/"bundles/masks.xz", history, groups["new36"])
    notes = []
    for arm in cohort.ARMS:
        cases = [r for r in fresh if r["arm"] == arm]
        grp = groups["new36"][arm]
        require(grp.get("empty_lists", 0) == sum(r["no_options"] for r in cases), "empty grids")
        notes.extend(dict(arm=arm, category=a, detail=b, n=n) for (a, b), n in
                     Counter((r["failure"], r["detail"]) for r in cases if not r["sr"]).most_common())
    d = dest/"summary"
    d.mkdir(parents=True, exist_ok=True)
    sensors = [{k: r.get(k) for k in ("job_id", "arm", "episode", "heading_residual_deg", "depth_frames",
                "published", "fused", "points_fused", "fusion_maps", "scan_rejects", "dropped", "map_resets",
                "plans", "accepted", "rejected_plans", "unknown_plans", "unknown_observe", "unknown_retry_pass",
                "settled_wide", "end_error_m", "rms_xy_m", "rtf", "max_gap_s", "tracking_faults")} for r in fresh]
    for name, values in (("trials", rows), ("groups", [v for g in groups.values() for v in g.values()]),
                         ("sensors", sensors), ("plans", plans), ("observations", steps), ("failures", notes),
                         ("attempts", attempts), ("pairs", pairs), ("contrasts", tests), ("responses", replies),
                         ("contract_totals", contracts.table(replies)), ("collisions", contacts),
                         ("history", prior_table), ("parent_contract_totals", contracts.table(old))):
        if values:
            write_csv(d/(name+".csv"), values)
    data = dict(rows=rows, steps=steps, tracks=tracks, subjects=first["subjects"], groups=groups, tests=tests,
                rejected=[x for x in plans if not x["ok"]], ops=ops, verification=check, failures=notes,
                history=prior_table, contacts=contacts, grids=grids, parent_rules=contracts.table(old),
                changes=[r for r in replies if r["changed"] or r["error_changed"]])
    note(d/"dataset.json", data)
    atomic(dest/"audit/verification.json", slim(dict(check, ops=ops, dataset=file_hash(d/"dataset.json"))))
    print("Verified 72 new, 30 strict and 102 historical rows.", file_hash(d/"dataset.json"))


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    for name in ("dest", "original", "phase3"):
        p.add_argument(name, type=Path)
    p.add_argument("--dataset", type=Path, default=Path("outside/UAV-ON-data"))
    group = p.add_mutually_exclusive_group()
    group.add_argument("--partial", action="store_true")
    group.add_argument("--parents-only", action="store_true")
    build(**vars(p.parse_args()))
