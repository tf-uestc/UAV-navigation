"""Compare response contracts on immutable proposals. Never replay a flight from replies."""
from collections import Counter
from pathlib import Path
import argparse
import csv
import json

from navigation_core.perception import prompt_decision as decision
from tools.experiments.ego_phase3 import cohort as third
from tools.experiments.ego_phase3.verify import HISTORY, replay_prompts, scene
from tools.experiments.ego_report.audit import close, read, require, sources, write_csv
from tools.experiments.ego_report.evidence import atomic, file_hash
from . import cohort

PARENT = "b5a052c7cf723625554e5b40f2059ee8d7467eee9668405d89204dfc6acafcaf"
FLIGHT = "74d3b1161daaacd3cb23f6f2e2c34d08c6e1b2ec20037d9d48db4b0ad87c8cf4"
SCHEDULER = "2a6793601922c74e2708b125021259ed84e9a7450cc8fb0b11c2185278108b09"
ADAPTER = "9d080b0cfd2927292665d06f914c4008a837e5c610620febc0939f2bc70d011c"


def parents(original, phase3, protocol):
    cohort.check_scores(phase3/"raw/scores.json")
    cohort.check_carry(phase3/"raw/wallet.db")
    for path, digest in ((original, HISTORY["dataset.json"]), (phase3, PARENT)):
        require(file_hash(path/"summary/dataset.json") == digest, "prior dataset changed")
    with (protocol/"queue.csv").open(encoding="utf-8-sig", newline="") as f:
        require(list(csv.DictReader(f)) == [{k: str(v) for k, v in row.items()}
                                            for row in cohort.jobs()], "queue changed")
    first, prior = (read(p/"summary/dataset.json") for p in (original, phase3))
    require(len(first["rows"]) == 306 and len(prior["rows"]) == 90 and
            all(prior["subjects"][str(i)] == first["subjects"][str(i)] for i in third.TASKS),
            "different tasks in original cohorts")
    require(prior["ops"]["total_calls"] == cohort.PRIOR["calls"] and
            close(prior["ops"]["total_cny"], cohort.PRIOR["units"]/1e7), "parent charges")
    return first, prior


def comparison(rec, ids, style, strict):
    """Isolate the precise rule change and distinguish acceptance from movement."""
    require(rec.get("require_landmarks", True) is strict and
            rec["experiment"] == style+"-v3", "contract version or strategy mismatch")
    raw = decision.unpack(rec["reply"])
    old, new = [decision.validate(raw, ids, style, require_landmarks=s) for s in (True, False)]
    require(rec.get("invalid") == (old if strict else new), "unexpected response label")
    missing = bool(raw and "landmarks" not in raw)
    if old != new:
        require(old == "schema" and missing, "contract change outside missing landmarks")
    admitted = old == "schema" and new is None
    if admitted:
        require(decision.validate(dict(raw, landmarks=[]), ids, style,
                                  require_landmarks=True) is None, "other field changed")
    resolved = decision.resolve(raw, ids, style, require_landmarks=False) if new is None else {}
    return dict(missing=int(missing), strict_error=old, relaxed_error=new,
                malformed=int("landmarks" in raw and not isinstance(raw["landmarks"], list)),
                changed=int(admitted), error_changed=int(old != new and new is not None),
                valid_named=int(isinstance(raw.get("site"), str) and raw["site"] in ids),
                has_target=int(raw.get("target") is not None), intent_if_relaxed=resolved.get("intent"),
                source_if_relaxed=resolved.get("source"), uncertain=raw.get("uncertain") if
                style=="P3" and new is None else None, max_score=max(raw.get("scores",{}).values(),
                default=None) if style=="P3" and new is None else None)


def contracts(attempt, row, steps):
    lookup = {s["step"]: s for s in steps}
    period = row["period"]
    style = row["prompt"]
    result = []
    for f in sorted(attempt.glob("step-*/cloud-*.json")):
        rec = read(f)
        step = f.parent.name
        choices = read(f.with_name("choices.json"))
        ids = {r["id"] for r in choices}
        fields = comparison(rec, ids, style, period < 4)
        action = lookup.get(step, {})
        num = int(f.stem.split("-")[-1])
        # On earlier strict failures any recorded action belongs to the ACTUAL retry.
        linked = bool(period == 4 and fields["changed"] and action.get("issued"))
        record = dict(job_id=row["job_id"], episode=row["episode"], arm=row["arm"],
                      period=period, step=step, request=num, n_choices=len(ids),
                      terminal=row["detail"], success=row["sr"], **fields)
        record.update(linked=int(linked), action=action.get("action") if linked else None,
                      source=action.get("source") if linked else None,
                      model_move=int(linked and bool(action.get("model_move")) and bool(action.get("moved"))),
                      score_move=int(linked and bool(action.get("score_move")) and bool(action.get("moved"))))
        result.append(record)
    require(len(result) == row["proposal_calls"], "proposal count")
    return result


def breakdown(records):
    affected = [x for x in records if x["changed"]]
    return dict(requests=len(records), json_errors=sum(x["strict_error"] == "json" for x in records),
                missing=sum(x["missing"] for x in records), malformed=sum(x["malformed"] for x in records),
                old_valid=sum(x["strict_error"] is None for x in records),
                new_valid=sum(x["relaxed_error"] is None for x in records),
                reclassified=sum(x["error_changed"] for x in records),
                newly_valid=len(affected), first=sum(x["request"] == 1 for x in affected),
                second=sum(x["request"] == 2 for x in affected),
                still_invalid=sum(x["missing"] and x["relaxed_error"] is not None for x in records),
                episodes=sorted({x["episode"] for x in affected}),
                cases=len({x["job_id"] for x in affected}),
                historically_ended=sorted({x["episode"] for x in affected if x["period"] < 4
                                           and x["terminal"] == "schema_failure"}),
                linked=sum(x["linked"] for x in affected),
                model_move=sum(x["model_move"] for x in affected),
                score_move=sum(x["score_move"] for x in affected),
                actions=dict(Counter(x["action"] for x in affected if x["linked"])),
                successful_cases=len({x["job_id"] for x in affected if x["success"]}))


def history(first, prior, original, phase3, annotations):
    records = []
    for folder, period, data, arms in ((original, 1, first, ("P1", "P3")),
                                       (phase3, 3, prior, tuple(third.ARMS))):
        receipts = {x["id"]: x for x in read(folder/"raw/scores.json")}
        for r in (x for x in data["rows"] if x["arm"] in arms):
            key = r["job_id"]
            row = dict(r, period=period, prompt=r.get("prompt", r["arm"]))
            for _ in sources(folder/"raw", (key, row["folder"], receipts[key])):
                pass
            a, = (folder/"raw"/row["folder"]).glob("CabinLake/ego-px4_sitl/B0/*/mission/*/attempt-*")
            task = annotations[str(row["episode"])]
            require(task["true_name"] == row["name"] and
                    close(task["info"]["geodesic_distance"], row["task_m"]), "different annotation")
            p = replay_prompts(a, task, row["prompt"])
            require(p["rebuilt_prompts"] == row["proposal_calls"], "missing old proposal")
            records.extend(contracts(a, row, []))
    return records


def table(records):
    return [dict(period=p, arm=a, **breakdown([x for x in records if (x["period"], x["arm"]) == (p, a)]))
            for p, a in sorted({(x["period"], x["arm"]) for x in records})]


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    for name in ("dest", "original", "phase3", "dataset"):
        p.add_argument(name, type=Path)
    args = p.parse_args()
    data = parents(args.original, args.phase3, args.dest/"protocol")
    old = history(*data, args.original, args.phase3, scene(args.dataset))
    write_csv(args.dest/"audit/parent_contracts.csv", old)
    atomic(args.dest/"audit/parent_contracts.json", table(old))
    print(json.dumps([(x["arm"], x["requests"], x["newly_valid"], x["episodes"],
                       x["historically_ended"]) for x in table(old)]))
