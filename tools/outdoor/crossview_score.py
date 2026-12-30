"""Development evaluator only. Open references *after* external replay sealing."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path

from navigation_core.storage import write_json
from . import f6_score as files, f8_score as score, judge, range_analysis as tables
from .tile_detect import global_box


def _check(ok):
    if not ok:
        raise ValueError("changed Q11 development evidence")


def validate(branch, source, primary):
    root = source["first"]
    base = root["f4"]
    outcome = branch["final"]
    active, switch = branch["requested"], branch["used"]
    _check(type(active) is bool and type(switch) is bool and (not switch or active))
    _check(active == bool(branch["eligibility"] and source["ask"]["trigger"]))
    other = source["second"] if active else None
    costs = score._account([root, other] if active else [root])
    _check(costs == branch["cost"] and costs["seconds"] == outcome["model_s"] and
           costs["units"]/1.e7 == outcome["model_cny"])
    _check(outcome["second_look"] == active and outcome["use_second"] == switch and
           outcome["mode"] == "Q11" and outcome["base"] == "F4")
    ref = other["f4"] if switch else base
    for k in ("stamp_ns", "eye", "camera", "side_inputs", "ledger_id", "digest", "age_ms", "nscans"):
        _check(outcome[k] == ref[k])
    if branch["decision"] == "paired_original_vote":
        p = branch["proof"]
        _check(not switch and active and len(p["links"]) == 1 and outcome["box"] != base["box"])
        a = p["first"][p["links"][0]["a"]]
        _check(a["proposal"]["box"] == outcome["box"] and
               a["proposal"]["slot"] in branch["selected_slots"] and not a["proposal"]["central"])
        slot = a["proposal"]["slot"]
        bill = root["bills"][slot]
        path = primary/bill["window"]
        raw = judge.read(path)
        mapped = raw["box"] if slot < 2 else list(global_box(raw["box"], slot-2))
        _check(mapped == outcome["box"] and raw["digest"] == bill["digest"] and
               raw["ledger_id"] == bill["key"] and files._sha(path) == bill["receipt_sha"])
        _check(outcome["proposal_binding"] == dict(parent_q2=base["digest"], slot=slot, window=bill["window"],
               raw_digest=raw["digest"], ledger_id=raw["ledger_id"], receipt_sha=bill["receipt_sha"],
               mapped_box=mapped))
        _check(all(outcome[k] == v for k, v in a["value"].items()))
        _check(outcome["surface_enu"] is not None and
               abs(math.dist(outcome["surface_enu"], base["eye"])-outcome["range_m"]) < 1.e-7)
    else:
        _check(switch == (branch["decision"] == "control_recovered"))
        _check(all(outcome[k] == ref[k] for k in ("box", "surface_enu", "range_m", "reason", "source")))


def evaluate(first, second, side, side2, source, work, out, *, source_sha, manifest_sha, stream_sha):
    _check(files._sha(first/"plan.json") == judge.FROZEN["D"] and files._sha(source) == source_sha)
    _check(files._sha(work/"manifest.json") == manifest_sha)
    _check(judge.read(work/"manifest.json")["source_sha"] == source_sha)
    original = judge.read(first/"plan.json")
    frozen = {r["id"]: r for r in judge.read(source)["rows"]}
    keys = sorted(r["id"] for r in original)
    _check(len(keys) == 228 and sorted(frozen) == keys)
    _check(sorted(p.stem for p in (work/"decisions").glob("*.json")) == keys)
    records = [judge.read(work/"decisions"/(key+".json")) for key in keys]
    _check(files._digest(records) == stream_sha == judge.read(work/"summary.json")["stream_sha"])
    _check(all(entry["id"] == k and entry["manifest_sha"] == manifest_sha
               for entry, k in zip(records, keys)))
    selected = {v["id"]: v["branch"] for v in records}
    for k, branch in selected.items():
        validate(branch, frozen[k], first/"sensor"/k)
    legs = judge.read(second/"plan.json")
    itinerary = {i["id"]: i for i in legs}
    taken = {k for k in keys if frozen[k]["ask"]["trigger"]}
    _check(len(legs) == len(taken) == 197 and set(itinerary) == taken)
    primary, t0 = files._captures(first, set(keys))
    other, t1 = files._captures(second, taken)
    _check(set(primary) == set(keys) and set(other) == taken)
    u0, u1 = score._side_log(side, keys), score._side_log(side2, taken)
    rows, controls = [], []
    for item in original:
        k = item["id"]
        r = frozen[k]
        _check(item["channel"] == r["first"]["channel"])
        before = score._observed(first, side, k, r["first"], primary, item["query"])
        after = None
        if k in taken:
            leg = itinerary[k]
            _check(all(item[t] == leg[t] for t in ("actor", "anchor", "object", "query", "condition", "group")))
            _check(leg["channel"] == r["second"]["channel"])
            e, n, z = r["pose"]["body_enu"]
            yaw = math.remainder(math.pi/2-r["pose"]["yaw_enu"], 2*math.pi)
            _check(math.dist(leg["ned"], [n, e, -z]) < 1.e-7 and
                   abs(math.remainder(leg["yaw"]-yaw, 2*math.pi)) < 1.e-7)
            after = score._observed(second, side2, k, r["second"], other, item["query"])
        base = judge.score(item, *before, r["first"]["f4"])
        controls.append(base)
        row, _ = score._score(item, r, selected[k], base, before, after, (t0[k], u0[k], t1[k], u1[k]))
        new = selected[k]["decision"] == "paired_original_vote"
        row.update(replaced_box=new, displaced_initial_match=bool(new and base["matched"] and not row["matched"]))
        if new:
            row["proposal_binding"] = selected[k]["final"]["proposal_binding"]
        rows.append(row)
    _, members = tables.cohort(first)
    for records, mode in ((controls, "F4"), (rows, "Q11")):
        tables.check_rows(records, members, mode)
    changes = [r for r in rows if r["replaced_box"]]
    indicators = Counter((r["class"], r["matched"], r["valid"], r["initial_valid"]) for r in changes)
    result = dict(source_sha=source_sha, manifest_sha=manifest_sha, stream_sha=stream_sha,
                  candidate_change_counts=[list(k)+[v] for k, v in sorted(indicators.items())],
                  base=tables.describe(controls), current=tables.describe(rows),
                  raw_replacements=len(changes), lost_associations=sum(r["displaced_initial_match"] for r in rows),
                  gained=sum(r["hit05"] and not r["initial_hit05"] for r in rows if r["class"] == "observable"),
                  lost=sum(r["initial_hit05"] and not r["hit05"] for r in rows if r["class"] == "observable"),
                  calls=sum(len(d["cost"]["ledger"]) for d in selected.values()))
    out.mkdir(exist_ok=False, parents=True)
    write_json(out/"rows.json", rows)
    write_json(out/"summary.json", result)
    print(json.dumps({k:result[k] for k in ("raw_replacements","lost_associations","gained","lost","calls")}))
    print(files._sha(out/"rows.json"), files._sha(out/"summary.json"))


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    for name in ("first", "second", "side", "side2", "source", "work", "out"):
        cli.add_argument(name, type=Path)
    for arg in ("source-sha", "manifest-sha", "stream-sha"):
        cli.add_argument("--"+arg, required=True)
    evaluate(**vars(cli.parse_args()))
