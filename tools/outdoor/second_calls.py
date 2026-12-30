"""Uniform six-view detection on acquired R3 revisits. No evaluation or navigation inputs."""
import argparse
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import json

import cv2

from . import consensus, f6, grounding, relook as ops

VERSION = "second-calls-1"


def site(data, key, wallet):
    folder = data.first/key
    meta, camera, scans, first = f6._observation(folder)
    prediction, stamp = f6._prediction(data.r3, folder, camera, "detector.json", "R3")
    action, ask = f6._ask(data, key, meta, camera, scans, prediction, stamp)
    if not action["review"]:
        raise ValueError("unrequested revisit")
    prior, _, _, _, _ = ops._input(folder, wallet)
    second = f6._later(data.second/key, meta, first, action, wallet, True)
    return dict(id=key, first=first, first_q2=prior["q2_sha"], ask=ask, second=second,
                prompt_tokens={"1024": prior["prompt_tokens"]["1024"]})


def freeze(data, count, q2_sha, wallet):
    keys = f6._keys(data.first)
    if (not keys or f6._keys(data.asks, "*.json") != keys
            or f6._keys(data.r3, "*.json") != keys):
        raise ValueError("incomplete first roster")
    q2 = "".join(f6._hash(data.first/k/"consensus.json")+"  sensor/"+k+"/consensus.json\n"
                 for k in keys)
    if ops._sha(q2.encode()) != q2_sha:
        raise ValueError("different first Q2")
    recomputed = []
    for key in keys:
        # Bind *all* scheduled visits, including denied cases and failed captures.
        meta, cam, scans, _ = f6._observation(data.first/key)
        value, sha = f6._prediction(data.r3, data.first/key, cam, "detector.json", "R3")
        _, ask = f6._ask(data, key, meta, cam, scans, value, sha)
        recomputed.append(dict(id=key, **ask))
    schedule = {a["id"] for a in recomputed if a["trigger"]}
    selected = f6._keys(data.second)
    if count < 1 or len(selected) != count or not set(selected) <= schedule:
        raise ValueError("unexpected number or identity of second exposures")
    rows = [site(data, k, wallet) for k in selected]
    report = dict(opportunities=len(keys), scheduled=len(schedule), stored=len(rows),
                  missing=sorted(schedule-set(selected)), requests=5*len(rows),
                  distinct=len({h for r in rows for h in r["second"]["search"]}),
                  gross_units=sum(5*ops._forecast(r, 1024) for r in rows),
                  local_limit=f6.CAP, global_limit=grounding.OUTDOOR_CAP)
    return dict(version=VERSION, q2_sha=q2_sha, asks_sha=ops._digest(recomputed),
                code=dict(f6.CODE, second_calls=f6._hash(Path(__file__)),
                          transform=ops.TRANSFORM_SHA, consensus=f6._hash(Path(consensus.__file__)),
                          grounding=f6._hash(Path(grounding.__file__))),
                model=grounding.MODEL, prompt_sha=ops._sha(grounding.PROMPT.encode()),
                windows=[w.describe() for w in f6.WINDOWS], opencv=cv2.__version__,
                report=report, rows=rows)


def station(data, row, work, budget, verify):
    key = row["id"]
    if row != site(data, key, budget.wallet):
        raise ValueError("registered exposure changed")
    packet = f6._purchase(data, row, work, budget, verify)
    folder = data.second/key
    origin = work/"receipts"/key
    names = (*consensus.ORDER[1:], "consensus.json")
    if packet["receipt"] is not None:
        if f6._load(origin/"detector.json") != f6._load(folder/"detector.json"):
            raise ValueError("base detection changed")
        for name in consensus.ORDER[1:]:
            ops._put(folder/name, f6._load(origin/name), verify)
        # The original JPEG receipt is never rewritten. Rebuild using its actual bytes.
        record = consensus.aggregate(folder)
        if record != packet["receipt"]:
            raise ValueError("second packet does not match the six originals")
        ops._put(folder/"consensus.json", record, verify)
        ops._input(folder, budget.wallet)
    elif any((folder/name).exists() for name in names):
        raise ValueError("unverified partial receipt")
    ops._put(work/"purchases"/(key+".json"), packet, verify)
    return packet


def run(data, work, count, q2_sha, *, manifest_sha=None, execute=False, verify=False,
        pilot=False, workers=1):
    if (not grounding.LOG.is_file() or workers not in (1, 2) or (execute and verify)
            or bool(manifest_sha) != bool(execute or verify)):
        raise ValueError("original wallet, fixed workers and pinned mode required")
    cv2.setNumThreads(1)
    wallet = grounding.StudyWallet(grounding.LOG)
    plan = freeze(data, count, q2_sha, wallet)
    path = work/"manifest.json"
    ops._put(path, plan, verify=execute or verify)
    pin = f6._hash(path)
    print(json.dumps(dict(plan["report"], manifest_sha=pin)), flush=True)
    if not (execute or verify):
        return pin
    if pin != manifest_sha:
        raise ValueError("unrecognized second pass")
    budget = f6.Budget(wallet, pin)
    budget.prefix = "F8-"+pin+"-"
    rows = plan["rows"][:8] if pilot else plan["rows"]
    with ops._exclusive(grounding.LOG.parent/(budget.prefix+"writer.lock")):
        def process(row):
            return station(data, row, work, budget, verify)

        with ThreadPoolExecutor(max_workers=workers) as pool:
            results = []
            for result in pool.map(process, rows):
                results.append(result)
                if len(results) % 10 == 0:
                    print("processed", len(results), budget.total(), flush=True)
        new = sum(p["new_units"]+p["pending_units"] for p in results)
        if not pilot and new != budget.total():
            raise ValueError("unaccounted group expense")
        exposed = [(r["id"], f6._hash(data.second/r["id"]/"consensus.json"))
                   for r, p in zip(rows, results) if p["receipt"]]
        stream = "".join(h+"  sensor/"+key+"/consensus.json\n" for key, h in exposed)
        gross = {}
        for row, packet in zip(rows, results):
            gross[row["second"]["original_ledger_id"]] = packet["original_q0_units"]
            for t in packet["attempts"]:
                bill = t.get("bill")
                if bill and bill["status"] == "billed":
                    gross[bill["ledger_id"]] = bill["units"]
            if (not set(packet["ledger"]) <= gross.keys() or
                    sum(gross[i] for i in packet["ledger"]) != packet["independent_units"]):
                raise ValueError("purchase gross amount mismatch")
        summary = dict(manifest_sha=pin, count=len(results), complete=len(exposed),
                       missing=[r["id"] for r, p in zip(rows, results) if not p["receipt"]],
                       stream_sha=ops._sha(stream.encode()), unique_bills=len(gross),
                       gross_units=sum(gross.values()), new_or_held_units=new,
                       pending_units=sum(p["pending_units"] for p in results),
                       attempts=dict(Counter(t["state"] for p in results for t in p["attempts"])))
        ops._put(work/("pilot.json" if pilot else "summary.json"), summary, verify)
        print(json.dumps(summary), flush=True)
        return summary


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    for name in ("first", "second", "r3", "asks", "work"):
        p.add_argument(name, type=Path)
    p.add_argument("--q2-sha", required=True)
    p.add_argument("--count", type=int, required=True)
    p.add_argument("--manifest-sha")
    p.add_argument("--workers", type=int, choices=(1, 2), default=1)
    p.add_argument("--pilot", action="store_true")
    flags = p.add_mutually_exclusive_group(required=True)
    for choice in ("prepare", "execute", "verify"):
        flags.add_argument("--"+choice, action="store_true")
    a = p.parse_args()
    run(f6.Inputs(a.first, a.second, a.r3, a.asks, None, None), a.work, a.count, a.q2_sha,
        manifest_sha=a.manifest_sha, workers=a.workers, pilot=a.pilot,
        execute=a.execute, verify=a.verify)
