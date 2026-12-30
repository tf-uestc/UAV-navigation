"""D-only Q12/Q13 shared operator. No access to evaluation products.

The first Q12 study remains bound to 046349e. Its original checksums
are not valid for new requests or replays with this operator.
"""
import argparse
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from hashlib import sha256
import json
import math
from pathlib import Path
import re
import time

import cv2
import numpy as np

from navigation_core.outdoor import focus, paired_blur, relook
from . import consensus, f6, grounding, relook as ops, tile_detect


Q2 = "14ad7835053d0c93c6aab091f7f0d82eb9d49837f3f0209875871cbbd935859a"
PILOT = 8
COUNT = 228
POLICIES = {"Q12": focus, "Q13": paired_blur}


def evidence(folder, wallet, policy):
    row, q2, originals, votes, image = ops._input(folder, wallet)
    row.pop("search")
    start = time.perf_counter()
    design, windows = policy.plan(q2, votes, image)
    duration = time.perf_counter()-start
    row.update(design=design, trigger=bool(windows), requests=[
        dict(window=w.describe(), digest=ops._request(w.pixels(image), q2["query"])) for w in windows])
    return row, windows, q2, originals, votes, image, duration


def prepare(root, wallet, method):
    policy = POLICIES[method]
    paths = sorted(root.glob("*/sensor.json"))
    if root.name != "sensor" or len(paths) != COUNT or any(
            not re.fullmatch("[0-9a-f]{16}", p.parent.name) for p in paths):
        raise ValueError("expected the complete D sensor directory")
    stream, rows, known = sha256(), [], set()
    for p in paths:
        row, _, _, receipts, *_ = evidence(p.parent, wallet, policy)
        stream.update((row["q2_sha"]+"  sensor/"+row["id"]+"/consensus.json\n").encode())
        known.update(b["digest"] for b in receipts)
        rows.append(row)
    if stream.hexdigest() != Q2 or len(known) != COUNT*len(relook.ORIGINAL):
        raise ValueError("unregistered D receipts")
    extra, cost, upper = 0, 0, 0
    for row in rows:
        for p in row["requests"]:
            if p["digest"] in known:
                continue
            known.add(p["digest"])
            extra += 1
            cost += ops._forecast(row, p["window"]["size"])
            upper += ops._forecast(row, p["window"]["size"], 180)
    report = dict(count=len(rows), windows=sum(len(r["requests"]) for r in rows),
                  sites=sum(r["trigger"] for r in rows), new_at_most=extra,
                  nominal_units=cost, full_completion_units=upper,
                  reasons=dict(Counter(r["design"]["reason"] for r in rows)))
    modules = (focus, relook, ops, f6, grounding, consensus, tile_detect)
    if method == "Q13":
        modules += (paired_blur,)
    return dict(method=method, version=policy.VERSION, count=len(rows), consensus_sha=Q2, rows=rows,
                sources=[f6._hash(Path(f)) for f in [__file__]+[m.__file__ for m in modules]],
                opencv=cv2.__version__, numpy=np.__version__, report=report,
                pilot=PILOT, group_cap=f6.CAP, global_cap=grounding.OUTDOOR_CAP)


def station(root, work, frozen, pin, budget, verify, method):
    policy = POLICIES[method]
    folder = root/frozen["id"]
    row, windows, q2, originals, votes, image, duration = evidence(folder, budget.wallet, policy)
    if row != frozen:
        raise ValueError("changed D observation or viewport")
    probes, attempts = [], []
    raw = {r["ledger_id"]:r for r in originals}
    paid, held = {}, {}
    for window, planned in zip(windows,row["requests"]):
        if planned["digest"] != ops._request(window.pixels(image),q2["query"]):
            raise ValueError("viewport changed before billing")
        result = f6._attempt(work,row,window,image,q2["query"],budget,verify)
        if result is None:
            attempts.append(dict(name=window.name, digest=planned["digest"], outcome="group_limit"))
            break
        rec, inputs, bill = result["receipt"], result["inputs"], result["bill"]
        if planned != dict(window=inputs["window"],digest=inputs["digest"]):
            raise ValueError("wrong viewport")
        attempts.append(dict(name=window.name, outcome=result["outcome"], digest=inputs["digest"],
                             bill=bill, receipt_sha=ops._digest(rec) if rec else None))
        if bill and bill["job"] == inputs["job"]:
            book = paid if bill["status"] == "billed" else held
            book[bill["ledger_id"]] = bill["units"]
        if not rec:
            break
        if raw.setdefault(rec["ledger_id"],rec) != rec:
            raise ValueError("conflicting receipt")
        probes.append(relook.observe(window,rec))
    start = time.perf_counter()
    if len(probes) == len(windows):
        choice = policy.decide(q2, votes, probes, row["design"])
    else:
        choice = dict(box=q2["box"], selected=q2["selected"], status=q2["status"],
                      support=[], change="incomplete")
    duration += time.perf_counter()-start
    clock = work/row["id"]/"processing.json"
    if verify or clock.exists():
        duration = json.loads(clock.read_bytes())["processing_s"]
    if type(duration) not in (int,float) or not math.isfinite(duration) or not 0 <= duration < 3600:
        raise ValueError("invalid time")
    ops._put(clock, dict(id=row["id"],manifest_sha=pin,processing_s=duration),verify)
    units = {idx:grounding.amount(r["usage"]) for idx,r in raw.items()}
    units.update(paid)
    out = dict(choice, id=row["id"], kind=policy.VERSION, query=q2["query"], model=q2["model"],
               prompt_sha256=q2["prompt_sha256"], original_sha=row["q2_sha"], manifest_sha=pin,
               attempts=attempts, trigger=row["trigger"], calls=len(units), ledger_id=list(units),
               new_units=sum(paid.values()), pending_units=sum(held.values()), cost_cny=sum(units.values())/1e7,
               elapsed_s=sum(x["elapsed_s"] for x in raw.values()), processing_s=duration)
    out["digest"] = ops._digest(out)
    ops._put(folder/(method.lower()+".json"),out,verify)
    return out


def run(root, work, *, action, pin=None, pilot=False, workers=1, method="Q12"):
    if (action not in ("prepare","execute","verify") or bool(pin) != (action!="prepare")
            or workers not in (1,2) or not grounding.LOG.is_file() or method not in POLICIES):
        raise ValueError("an existing ledger, explicit action and frozen plan are required")
    cv2.setNumThreads(1)
    wallet = grounding.StudyWallet(grounding.LOG)
    plan = prepare(root, wallet, method)
    path = work/"manifest.json"
    ops._put(path, plan, action != "prepare")
    checksum = f6._hash(path)
    if action == "prepare":
        print(json.dumps(dict(plan["report"], manifest_sha=checksum),sort_keys=True),flush=True)
        return checksum
    if pin != checksum:
        raise ValueError("manifest changed")
    budget = f6.Budget(wallet, Q2)
    budget.prefix = method+"-"+Q2+"-"
    rows = plan["rows"][:PILOT] if pilot else plan["rows"]
    verify = action == "verify"
    with ops._exclusive(grounding.LOG.parent/(budget.prefix+"writer.lock")):
        def process(row):
            return station(root,work,row,pin,budget,verify,method)

        outputs = []
        with ThreadPoolExecutor(max_workers=workers) as pool:
            for output in pool.map(process, rows):
                outputs.append(output)
                if len(outputs)%10 == 0:
                    print(len(outputs),len(rows),budget.total(),flush=True)
        result = ops._report(outputs,budget,not pilot)
        result.update(group_cap=f6.CAP, manifest_sha=pin,
                      processing_s=sum(r["processing_s"] for r in outputs))
        if pilot:
            result.pop("pilot_and_full_wallet_units")
        ops._put(work/("pilot.json" if pilot else "summary.json"),result,verify)
        print(result["processed"], result["stream_sha"], result["additional_billed_units"],
              result["additional_pending_units"],flush=True)
        return result


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("root", type=Path)
    cli.add_argument("work", type=Path)
    cli.add_argument("action", choices=("prepare","execute","verify"))
    cli.add_argument("--pin")
    cli.add_argument("--method",choices=tuple(POLICIES),default="Q12")
    cli.add_argument("--workers", type=int, choices=(1,2), default=1)
    cli.add_argument("--pilot", action="store_true")
    run(**vars(cli.parse_args()))
