"""Frozen LiDAR region searches on the original RGB frame with the existing wallet.

Only sensor inputs are opened. Per-cohort budget is keyed to the Q2 stream,
not to an output path. Both the pilot and the complete run use one envelope.
"""
import argparse
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from hashlib import sha256
import json
from pathlib import Path
import re
import time

import cv2
import numpy as np

from navigation_core.outdoor import proposals, relook
from . import consensus, f6, grounding, relook as ops, sensors


def evidence(folder, wallet):
    row, q2, originals, votes, image = ops._input(folder, wallet)
    row.pop("trigger")
    row.pop("search")
    camera, scans = sensors.read_observation(folder)
    if proposals.protected(q2, votes):
        geometry = dict(version=proposals.VERSION, groups=[], reason="strong_q2")
    else:
        geometry = proposals.propose(camera, scans)
    windows = list(proposals.windows(geometry["groups"]))
    requests = [dict(window=w.describe(), digest=ops._request(w.pixels(image),q2["query"])) for w in windows]
    frozen = dict(row, laser_sha=f6._hash(folder/"lidar.npz"), geometry=geometry,
                  trigger=bool(windows), requests=requests)
    return frozen, windows, q2, originals, votes, image


def prepare(root, consensus_sha, wallet):
    if root.name != "sensor":
        raise ValueError("sensor inputs only")
    rows = []
    stream = sha256()
    bills = set()
    for path in sorted(root.glob("*/sensor.json")):
        if not re.fullmatch("[0-9a-f]{16}", path.parent.name):
            raise ValueError("invalid sensor key")
        row, _, _, originals, _, _ = evidence(path.parent,wallet)
        rows.append(row)
        bills.update(r["digest"] for r in originals)
        stream.update((row["q2_sha"]+"  sensor/"+row["id"]+"/consensus.json\n").encode())
    if not rows or stream.hexdigest() != consensus_sha:
        raise ValueError("wrong or incomplete original Q2")
    expected = upper = distinct = 0
    for row in rows:
        for call in row["requests"]:
            if call["digest"] not in bills:
                bills.add(call["digest"])
                expected += ops._forecast(row,call["window"]["size"])
                upper += ops._forecast(row,call["window"]["size"],180)
                distinct += 1
    report = dict(count=len(rows), reasons=dict(Counter(r["geometry"]["reason"] for r in rows)),
                  sites=sum(r["trigger"] for r in rows), windows=sum(len(r["requests"]) for r in rows),
                  beyond_q2=distinct, expected_units=expected, uncached_max_tokens_units=upper)
    sources = {Path(f).name+":"+str(i): f6._hash(Path(f)) for i,f in enumerate(
        (__file__,proposals.__file__,relook.__file__,ops.__file__,sensors.__file__,f6.__file__,
         grounding.__file__,consensus.__file__))}
    return dict(version=proposals.VERSION, sources=sources, report=report, rows=rows, cap=f6.CAP,
                wallet_cap=grounding.OUTDOOR_CAP, opencv=cv2.__version__, numpy=np.__version__,
                consensus_sha=consensus_sha, pilot=8)


def station(root, work, frozen, pin, budget, verify):
    start = time.monotonic()
    key = frozen["id"]
    folder = root/key
    row, windows, q2, originals, votes, image = evidence(folder,budget.wallet)
    if frozen != row:
        raise ValueError("changed sensor, geometry, request or original Q2")
    duration = time.monotonic()-start
    extra, attempts = [], []
    raw = {r["ledger_id"]:r for r in originals}
    paid, held = {}, {}
    complete = True
    for window, planned in zip(windows, row["requests"]):
        opt = f6._attempt(work, row, window, image, q2["query"], budget, verify)
        if opt is None:
            attempts.append(dict(name=window.name, outcome="group_limit", digest=planned["digest"]))
            complete = False
            break
        inputs, bill, rec = opt["inputs"], opt["bill"], opt["receipt"]
        if planned != dict(window=inputs["window"],digest=inputs["digest"]):
            raise ValueError("unexpected request")
        attempts.append(dict(name=window.name, outcome=opt["outcome"],digest=inputs["digest"],
                             bill=bill, receipt_sha=ops._digest(rec) if rec else None))
        if bill and bill["job"] == inputs["job"]:
            ledger = paid if bill["status"] == "billed" else held
            ledger[bill["ledger_id"]] = bill["units"]
        if rec is None:
            complete = False
            break
        if raw.setdefault(rec["ledger_id"],rec) != rec:
            raise ValueError("ambiguous receipt identity")
        extra.append(relook.observe(window,rec))
    t = time.monotonic()
    if complete:
        decision = proposals.decide(q2,votes,extra,row["geometry"]["groups"])
    else:
        decision = dict(box=q2["box"],selected=q2["selected"],support=[],
                        status=q2["status"],change="incomplete")
    duration += time.monotonic()-t
    timing = work/key/"geometry-time.json"
    if timing.is_file() or verify:
        clock = json.loads(timing.read_bytes())
        if (clock["manifest_sha"] != pin or clock["id"] != key or
                not 0 <= clock["evidence_and_selection_s"] < 3600):
            raise ValueError("timing mismatch")
    else:
        clock = dict(manifest_sha=pin, id=key, evidence_and_selection_s=duration)
        ops._put(timing,clock)
    units = {i:grounding.amount(r["usage"]) for i,r in raw.items()}
    units.update(paid)
    result = dict(decision, kind=proposals.VERSION, id=key, query=q2["query"], model=q2["model"],
                  prompt_sha256=q2["prompt_sha256"], manifest_sha=pin, original_sha=row["q2_sha"],
                  trigger=row["trigger"], geometry=row["geometry"]["reason"], attempts=attempts,
                  calls=len(units), ledger_id=list(units), new_units=sum(paid.values()),
                  pending_units=sum(held.values()), cost_cny=sum(units.values())/1e7,
                  elapsed_s=sum(r["elapsed_s"] for r in raw.values()),
                  evidence_and_selection_s=clock["evidence_and_selection_s"])
    result["digest"] = ops._digest(result)
    ops._put(folder/"q9.json",result,verify)
    return result


def run(root, work, *, consensus_sha, manifest_sha=None, execute=False, verify=False, pilot=False, workers=1):
    if (not grounding.LOG.is_file() or workers not in (1,2) or (execute and verify)
            or bool(manifest_sha) != bool(execute or verify)):
        raise ValueError("use the original study ledger and one pinned action")
    cv2.setNumThreads(1)
    wallet = grounding.StudyWallet(grounding.LOG)
    plan = prepare(root, consensus_sha, wallet)
    path = work/"manifest.json"
    ops._put(path, plan, verify=execute or verify)
    pin = f6._hash(path)
    rows = plan["rows"][:8] if pilot else plan["rows"]
    print(json.dumps(dict(plan["report"], manifest_sha=pin, selected=len(rows),
                          first_eight=[r["id"] for r in plan["rows"][:8]])), flush=True)
    if not (execute or verify):
        return pin
    if pin != manifest_sha:
        raise ValueError("different geometry or manifest")
    budget = f6.Budget(wallet, consensus_sha)
    budget.prefix = "Q9-"+consensus_sha+"-"
    with ops._exclusive(grounding.LOG.parent/(budget.prefix+"writer.lock")):
        def process(row):
            return station(root, work, row, pin, budget, verify)

        with ThreadPoolExecutor(max_workers=workers) as pool:
            results = []
            for item in pool.map(process,rows):
                results.append(item)
                if len(results)%10 == 0:
                    print("processed",len(results),budget.total(),flush=True)
        report = ops._report(results, budget, not pilot)
        report["group_cap"] = f6.CAP
        if pilot:
            report.pop("pilot_and_full_wallet_units")
        report["manifest_sha"] = pin
        report["evidence_and_selection_s"] = sum(x["evidence_and_selection_s"] for x in results)
        ops._put(work/("pilot.json" if pilot else "summary.json"),report,verify)
        print(json.dumps(report,sort_keys=True),flush=True)
        return report


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("root", type=Path)
    cli.add_argument("work", type=Path)
    cli.add_argument("--consensus-sha", required=True)
    cli.add_argument("--manifest-sha")
    cli.add_argument("--workers", type=int, choices=(1,2), default=1)
    cli.add_argument("--pilot", action="store_true")
    mode = cli.add_mutually_exclusive_group(required=True)
    mode.add_argument("--prepare", action="store_true")
    mode.add_argument("--execute", action="store_true")
    mode.add_argument("--verify", action="store_true")
    args = vars(cli.parse_args())
    args.pop("prepare")
    run(**args)
