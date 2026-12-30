"""Q11 replay. Every new box is a bound raw Q2 proposal, never a target annotation."""
import argparse
from collections import Counter
from dataclasses import asdict
import json
import math
from pathlib import Path
import time

import cv2

from navigation_core.outdoor import crossview
from . import f8, f6, grounding, relook as ops


def _clean(value):
    return json.loads(json.dumps(value, sort_keys=True, allow_nan=False))


def _source():
    return {Path(f).name: f6._hash(Path(f)) for f in (
        __file__, crossview.__file__, f8.__file__, f8.policy.__file__,
        f8.dense.__file__, f6.__file__, f8.consensus.__file__)}


def _evidence(inputs, wallet, row, verify):
    start, meta, first = f8._initial(inputs, row["id"], wallet, verify)
    f8._need(_clean(start) == {k: v for k, v in row.items() if k != "second"},
             "not original R3 or F4")
    reason = crossview.eligible(first)
    later = None
    if reason and start["ask"]["trigger"]:
        later, read = f8._later(inputs, start, meta, wallet, verify)
        f8._need(_clean(read) == row["second"], "different second packet")
    return first, later, reason


def _resolve(row, first, later, why, prior):
    before = time.perf_counter()
    f8._need(why == crossview.eligible(first), "selection depends on later view")
    used, box, estimate, result, detail = crossview.select(first, later)
    elapsed = (time.perf_counter()-before)*1.e3
    if prior is not None:
        elapsed = prior["selector_ms"]
    f8._need(type(elapsed) in (int, float) and 0 <= elapsed < math.inf, "selector timer")
    packet = row["second"] if later is not None else None
    original = row["first"]["f4"]
    other = packet["f4"] if packet else None
    cost = f8._costs([row["first"], packet] if packet else [row["first"]])
    trigger_ms = row["ask"]["ms"] + row["ask"]["r3_ms"] if why else 0.
    chosen, observer = (other, later) if used else (original, first)
    slots = [j for j, v in enumerate(observer.votes) if v.box == box and not v.cut] if box else []
    f8._need((not box and estimate.surface_enu is None) or slots, "not a measured proposal")
    final = dict(chosen)
    if result == "paired_original_vote":
        f8._need(not used and box != first.box and estimate.surface_enu is not None, "replacement lost")
        k = detail["first"][detail["links"][0]["a"]]["proposal"]["slot"]
        vote, bill = first.votes[k], row["first"]["bills"][k]
        f8._need(k in slots and vote.bill == bill["key"] and vote.digest == bill["digest"]
                 and not vote.cut and vote.box == box, "proposal receipt mismatch")
        final.update(asdict(estimate), box=list(box), range_m=estimate.range_m(first.camera),
                     detector="selected_raw_vote",
                     proposal_binding=dict(parent_q2=original["digest"], slot=k, window=bill["window"],
                                           raw_digest=vote.digest, ledger_id=vote.bill,
                                           receipt_sha=bill["receipt_sha"], mapped_box=list(vote.box)))
    else:
        f8._need(estimate == observer.value and box == observer.box, "unmeasured output")
    final.update(mode="Q11", base="F4", second_look=bool(packet), use_second=used, decision=result,
                 trigger=row["ask"]["why"], shift_m=packet["body_shift_m"] if packet else 0.,
                 initial_detector=original["detector"], initial_ledger_id=original["ledger_id"],
                 initial_digest=original["digest"], second_digest=other["digest"] if packet else None,
                 second_ledger_id=other["ledger_id"] if packet else None,
                 second_s=other["model_s"] if packet else None, decision_ms=trigger_ms+elapsed,
                 ms=original["ms"]+trigger_ms+elapsed+(other["ms"] if packet else 0.),
                 load_ms=original["load_ms"]+(other["load_ms"] if packet else 0.),
                 model_s=cost["seconds"], model_cny=cost["units"]/1.e7)
    return _clean(dict(requested=bool(packet), used=used, decision=result, final=final,
                       eligibility=why, selector_ms=elapsed, trigger_ms=trigger_ms,
                       proof=detail, selected_slots=slots, cost=cost))


def run(inputs, source, work, source_sha, *, verify=False, limit=None):
    cv2.setNumThreads(1)
    f8._need(f6._hash(source) == source_sha and limit in (None, 8), "frozen source required")
    prior = f6._load(source)
    records = prior["rows"]
    f8._need([r["id"] for r in records] == f6._keys(inputs.first) and
             [r["id"] for r in records if r["ask"]["trigger"]] == f6._keys(inputs.second),
             "unpaired station inventory")
    ledger = f8.Ledger(grounding.LOG, prior["purchase_sha"])
    spec = dict(source_sha=source_sha, code=_source(), opencv=cv2.__version__,
                size=len(records), second=prior["report"]["captured"], version="Q11.1")
    ops._put(work/"manifest.json", spec, verify)
    manifest_sha = f6._hash(work/"manifest.json")
    pilot = None
    keys = [r["id"] for r in records[:limit]]
    directory = work/"decisions"
    if not limit:
        pilot = f6._load(work/"pilot.json")
        f8._need(pilot["manifest_sha"] == manifest_sha and pilot["N"] == 8 and
                 ops._digest([f6._load(directory/(k+".json")) for k in keys[:8]]) == pilot["stream_sha"],
                 "first eight must be frozen before continuation")
    names = {k+".json" for k in keys}
    f8._need(all(p.name in names for p in directory.glob("*")), "foreign decision files")
    stream = []
    for r in records[:limit]:
        k = r["id"]
        dest = work/"decisions"/(k+".json")
        old = f6._load(dest) if dest.exists() or verify else None
        a, b, gate = _evidence(inputs, ledger, r, verify or bool(pilot and len(stream) < 8))
        branch = _resolve(r, a, b, gate, old["branch"] if old else None)
        item = dict(id=k, manifest_sha=manifest_sha, branch=branch)
        ops._put(dest, item, verify)
        stream.append(item)
        if pilot and len(stream) == 8:
            f8._need(ops._digest(stream) == pilot["stream_sha"], "pilot differs on replay")
    f8._need(sorted(p.name for p in directory.iterdir()) == [k+".json" for k in keys],
             "surplus or incomplete output")
    info = dict(manifest_sha=manifest_sha, stream_sha=ops._digest(stream), N=len(stream),
                extra_calls=0, requests=sum(v["branch"]["requested"] for v in stream),
                units=sum(v["branch"]["cost"]["units"] for v in stream),
                changes=dict(Counter(v["branch"]["decision"] for v in stream)))
    ops._put(work/("pilot.json" if limit else "summary.json"), info, verify)
    print(json.dumps({k:info[k] for k in ("manifest_sha","stream_sha","N","extra_calls","units")}))


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    for name in (*f8.Inputs.__annotations__, "source", "work"):
        cli.add_argument(name, type=Path)
    cli.add_argument("--source-sha", required=True)
    cli.add_argument("--limit", type=int, choices=[8])
    mode = cli.add_mutually_exclusive_group(required=True)
    mode.add_argument("--execute", action="store_true")
    mode.add_argument("--verify", action="store_true")
    kwargs = vars(cli.parse_args())
    kwargs.pop("execute")
    args = f8.Inputs(**{k: kwargs.pop(k) for k in f8.Inputs.__annotations__})
    run(args, **kwargs)
