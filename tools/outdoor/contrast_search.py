"""Paired CLAHE inference with the same exposure, prompt, model and billed ledger."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from hashlib import sha256
import json
import math
from pathlib import Path
import re
import time

import cv2
import numpy as np

from navigation_core.outdoor import contrast, relook
from . import consensus, f6, grounding, relook as ops


def _inputs(folder, wallet):
    row, q2, receipts, votes, bgr = ops._input(folder, wallet)
    del row["search"], row["trigger"]
    row["requests"] = [
        dict(window=w.describe(), digest=ops._request(w.pixels(bgr), q2["query"]))
        for w in contrast.PAIR]
    return row, q2, receipts, votes, bgr


def prepare(root, consensus_sha, wallet):
    if root.name != "sensor":
        raise ValueError("sensor input only")
    stream, rows = sha256(), []
    for path in sorted(root.glob("*/sensor.json")):
        if not re.fullmatch("[0-9a-f]{16}", path.parent.name):
            raise ValueError("sensor key")
        row = _inputs(path.parent, wallet)[0]
        stream.update((row["q2_sha"]+"  sensor/"+row["id"]+"/consensus.json\n").encode())
        rows.append(row)
    if not rows or stream.hexdigest() != consensus_sha:
        raise ValueError("changed Q2 stream")
    sources = [f6._hash(Path(f)) for f in (__file__, contrast.__file__, relook.__file__,
               consensus.__file__, ops.__file__, f6.__file__, grounding.__file__)]
    forecast = dict(count=len(rows), requests=len(rows)*2,
                    nominal_units=sum(2*ops._forecast(r, 1024) for r in rows),
                    full_completion_units=sum(2*ops._forecast(r, 1024, 180) for r in rows))
    return dict(version=contrast.VERSION, sources=sources, rows=rows, report=forecast, pilot=8,
                opencv=cv2.__version__, numpy=np.__version__, cap=f6.CAP,
                global_cap=grounding.OUTDOOR_CAP, consensus_sha=consensus_sha)


def _single(key, q2, w, rec, pin, outcome):
    box = w.project(rec["box"])[0] if rec else None
    output = dict(kind=contrast.VERSION+"-"+w.name, id=key, query=q2["query"], model=q2["model"],
                  prompt_sha256=q2["prompt_sha256"], manifest_sha=pin, outcome=outcome, box=box,
                  ledger_id=[rec["ledger_id"]] if rec else [], status=rec["status"] if rec else "no_reply",
                  cost_cny=rec["cost_cny"] if rec else 0., elapsed_s=rec["elapsed_s"] if rec else 0.,
                  receipt_sha=ops._digest(rec) if rec else None)
    output["digest"] = ops._digest(output)
    return output


def station(root, work, frozen, pin, budget, verify):
    folder = root/frozen["id"]
    start = time.perf_counter()
    row, q2, receipts, votes, bgr = _inputs(folder, budget.wallet)
    if row != frozen:
        raise ValueError("station changed")
    elapsed = time.perf_counter()-start
    key = row["id"]
    pair, attempts, paid, held = [], [], {}, {}
    records = {r["ledger_id"]:r for r in receipts}
    for w, plan in zip(contrast.PAIR, row["requests"]):
        result = f6._attempt(work, row, w, bgr, q2["query"], budget, verify)
        rec, bill, outcome = None, None, "group_limit"
        if result is not None:
            rec, bill, outcome = result["receipt"], result["bill"], result["outcome"]
            actual = result["inputs"]
            if plan != dict(window=actual["window"], digest=actual["digest"]):
                raise ValueError("unfrozen request")
            if bill and bill["job"] == actual["job"]:
                ledger = paid if bill["status"] == "billed" else held
                ledger[bill["ledger_id"]] = bill["units"]
            if rec and records.setdefault(rec["ledger_id"],rec) != rec:
                raise ValueError("receipt collision")
        item = _single(key, q2, w, rec, pin, outcome)
        ops._put(folder/("q10-"+w.name+".json"), item, verify)
        attempts.append(dict(name=w.name, digest=plan["digest"], outcome=outcome, bill=bill,
                             observation_sha=item["digest"]))
        pair.append(relook.observe(w,rec) if rec else None)
    start = time.perf_counter()
    choice = contrast.decide(q2, votes, pair)
    elapsed += time.perf_counter()-start
    clock = work/key/"processing.json"
    if verify or clock.exists():
        timing = json.loads(clock.read_bytes())
        elapsed = timing["processing_s"]
    if not (math.isfinite(elapsed) and 0 <= elapsed < 3600):
        raise ValueError("invalid processing time")
    ops._put(clock, dict(id=key, manifest_sha=pin, processing_s=elapsed), verify)
    units = {i:grounding.amount(r["usage"]) for i,r in records.items()}
    units.update(paid)
    out = dict(choice, kind=contrast.VERSION, id=key, query=q2["query"], model=q2["model"],
               prompt_sha256=q2["prompt_sha256"], manifest_sha=pin, original_sha=row["q2_sha"],
               trigger=True, attempts=attempts, calls=len(units), ledger_id=list(units),
               new_units=sum(paid.values()), pending_units=sum(held.values()),
               cost_cny=sum(units.values())/1e7, elapsed_s=sum(r["elapsed_s"] for r in records.values()),
               processing_s=elapsed)
    out["digest"] = ops._digest(out)
    ops._put(folder/"q10.json", out, verify)
    return out


def run(root, work, *, consensus_sha, manifest_sha=None, execute=False, verify=False,
        pilot=False, workers=1):
    if (not grounding.LOG.is_file() or workers not in (1,2) or execute and verify or
            bool(manifest_sha) != bool(execute or verify)):
        raise ValueError("missing original wallet or incorrect execution options")
    cv2.setNumThreads(1)
    wallet = grounding.StudyWallet(grounding.LOG)
    plan = prepare(root, consensus_sha, wallet)
    path = work/"manifest.json"
    ops._put(path, plan, verify=execute or verify)
    pin = f6._hash(path)
    rows = plan["rows"][:8] if pilot else plan["rows"]
    print(json.dumps(dict(plan["report"], manifest_sha=pin, selected=len(rows))),flush=True)
    if not (execute or verify):
        return pin
    if manifest_sha != pin:
        raise ValueError("changed contrast plan")
    budget = f6.Budget(wallet, consensus_sha)
    budget.prefix = "Q10-"+consensus_sha+"-"
    with ops._exclusive(grounding.LOG.parent/(budget.prefix+"writer.lock")):
        def process(row):
            return station(root, work, row, pin, budget, verify)

        results = []
        with ThreadPoolExecutor(max_workers=workers) as pool:
            for result in pool.map(process, rows):
                results.append(result)
                if len(results)%10 == 0:
                    print("processed", len(results), budget.total(), flush=True)
        summary = ops._report(results, budget, not pilot)
        summary.update(group_cap=f6.CAP, manifest_sha=pin,
                       processing_s=sum(o["processing_s"] for o in results))
        if pilot:
            summary.pop("pilot_and_full_wallet_units")
        ops._put(work/("pilot.json" if pilot else "summary.json"), summary, verify)
        print(json.dumps(summary, sort_keys=True), flush=True)
        return summary


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("work", type=Path)
    parser.add_argument("--consensus-sha", required=True)
    parser.add_argument("--manifest-sha")
    parser.add_argument("--workers", type=int, choices=(1,2), default=1)
    parser.add_argument("--pilot", action="store_true")
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--prepare", action="store_true")
    mode.add_argument("--execute", action="store_true")
    mode.add_argument("--verify", action="store_true")
    args = vars(parser.parse_args())
    args.pop("prepare")
    run(**args)
