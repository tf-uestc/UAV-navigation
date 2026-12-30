"""Freeze and replay Q6 on the original sensor tree. Only grounding.detect can request a model."""
import argparse
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from contextlib import closing, contextmanager
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import re
import threading
import time

import cv2
import numpy as np

from navigation_core.outdoor import relook as q6
from navigation_core.storage import write_json
from . import consensus, grounding
from .tile_detect import WINDOWS

GROUP_CAP = 20_000_000  # per-cohort incremental units, in 1e-7 CNY
BATCH = 8
TRANSFORM_SHA = sha256(Path(q6.__file__).read_bytes()).hexdigest()
OPERATOR_SHA = sha256(Path(__file__).read_bytes()).hexdigest()


def _sha(data):
    return sha256(data).hexdigest()


def _digest(doc):
    return _sha(json.dumps(doc, sort_keys=True, allow_nan=False, separators=(",", ":")).encode())


def _put(path, doc, verify=False):
    if path.exists() or verify:
        if json.loads(path.read_bytes()) != doc:
            raise ValueError("frozen record changed: "+path.name)
    else:
        path.parent.mkdir(parents=True, exist_ok=True)
        write_json(path, doc)


def _pixels(raw):
    image = cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_COLOR)
    if image is None or image.shape != (512, 512, 3):
        raise ValueError("invalid 512 exposure")
    return image


def _request(pixels, query):
    return grounding.envelope(grounding.API, grounding.payload_for(pixels, query))


def _validate(wallet, rec, digest, query):
    if (rec["query"] != query or type(rec["ledger_id"]) != int or rec["ledger_id"] < 1
            or not 0 <= rec["elapsed_s"] < math.inf or not 0 <= rec["cost_cny"] < math.inf):
        raise ValueError("unbound model receipt")
    wallet.verify(rec, digest)


def _input(folder, wallet):
    if (tuple(w.name for w in q6.ORIGINAL) != consensus.ORDER
            or tuple(w.rect for w in q6.ORIGINAL[2:]) != WINDOWS):
        raise ValueError("source viewport protocol changed")
    bgr, jpg, meta, receipt = [(folder/name).read_bytes() for name in
                              ("image.png", "rgb.jpg", "sensor.json", "consensus.json")]
    image = _pixels(bgr)
    q2 = json.loads(receipt)
    query = json.loads(meta)["query"]
    if q2 != consensus.aggregate(folder) or q2["query"] != query:
        raise ValueError("changed Q2")
    original, observations = [], []
    for index, window in enumerate(q6.ORIGINAL):
        rec = json.loads((folder/window.name).read_bytes())
        # Q0 used the recorded JPEG, Q1 and the four tiles used the lossless image.
        pixels = _pixels(jpg) if index == 0 else window.pixels(image)
        _validate(wallet, rec, _request(pixels, query), query)
        original.append(rec)
        observations.append(q6.observe(window, rec))
    reasons = q6.trigger(q2, observations)
    search = [_request(w.pixels(image), query) for w in q6.SEARCH] if reasons else []
    row = dict(id=folder.name, image_sha=_sha(bgr), jpg_sha=_sha(jpg), meta_sha=_sha(meta),
               q2_sha=_sha(receipt), query_sha=_sha(query.encode()), trigger=reasons, search=search,
               prompt_tokens={str(w.size): original[i]["usage"]["prompt_tokens"]
                              for i, w in enumerate(q6.ORIGINAL[:2])})
    return row, q2, original, observations, image


def _forecast(row, size, output_tokens=20):
    # The query and image token sizes match Q0 or Q1. This estimate does
    # not replace the much larger mandatory reservation at either cap.
    prompt = row["prompt_tokens"][str(size)]
    return 8*prompt+27*output_tokens


def prepare(root, consensus_sha, wallet):
    """Always verify and hash the full cohort, even for the first eight cases."""
    if root.name != "sensor":
        raise ValueError("an original sensor directory is required")
    rows, stream, prior = [], sha256(), set()
    for path in sorted(root.glob("*/sensor.json")):
        if not re.fullmatch(r"[0-9a-f]{16}", path.parent.name):
            raise ValueError("invalid packet key")
        row, _, raw, _, _ = _input(path.parent, wallet)
        stream.update((row["q2_sha"]+"  sensor/"+row["id"]+"/consensus.json\n").encode())
        rows.append(row)
        prior.update(rec["digest"] for rec in raw)
    if not rows or stream.hexdigest() != consensus_sha:
        raise ValueError("incomplete or different Q2 stream")
    triggers = [r for r in rows if r["trigger"]]
    seen = set(prior)
    estimate = upper = count = 0
    for row in triggers:
        for digest in row["search"]:
            if digest not in seen:
                seen.add(digest)
                count += 1
                estimate += _forecast(row, 512)
                upper += _forecast(row, 512, 180)
        for size in (512, 1024):
            estimate += 2*_forecast(row, size)
            upper += 2*_forecast(row, size, 180)
    report = dict(total=len(rows), triggered=len(triggers), search_slots=10*len(triggers),
                  distinct_search_beyond_q2=count, maximum_requests=14*len(triggers),
                  expected_units=estimate, uncached_180_token_units=upper,
                  group_cap=GROUP_CAP, shared_reservation_units=grounding.RESERVE,
                  shared_cap=grounding.OUTDOOR_CAP, shared_stop=grounding.STOP)
    return dict(version=q6.VERSION, model=grounding.MODEL, opencv=cv2.__version__,
                prompt_sha=_sha(grounding.PROMPT.encode()), consensus_sha=consensus_sha,
                transform_sha=TRANSFORM_SHA, operator_sha=OPERATOR_SHA,
                windows=[w.describe() for w in q6.SEARCH], report=report, rows=rows)


@contextmanager
def _exclusive(path):
    """One writer per cohort, with up to two workers in that process."""
    with path.open("a+b") as handle:
        if os.name == "nt":
            import msvcrt
            handle.seek(0)
            msvcrt.locking(handle.fileno(), msvcrt.LK_NBLCK, 1)
        else:
            import fcntl
            fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
        yield


class Budget:
    """Group holds plus the authoritative shared wallet. Never opens a second spend database."""

    def __init__(self, wallet, consensus_sha):
        self.wallet = wallet
        self.prefix = "Q6-"+consensus_sha+"-"
        self.condition = threading.Condition()
        self.active = set()

    def total(self):
        with closing(self.wallet.connect()) as db:
            value = db.execute("SELECT coalesce(sum(units),0) FROM spend WHERE job LIKE ?",
                               (self.prefix+"%",)).fetchone()[0]
        if not 0 <= value <= GROUP_CAP:
            raise ValueError("cohort budget exceeded")
        return value

    def lookup(self, digest):
        with closing(self.wallet.connect()) as db:
            rows = db.execute("SELECT id,job,status,units FROM spend WHERE digest=?", (digest,)).fetchall()
        if len(rows) > 1:
            raise ValueError("duplicate wallet rows")
        if rows:
            key, job, status, units = rows[0]
            return dict(ledger_id=key, job=job, status=status, units=units)
        return None

    def snapshot(self, when):
        """Reconstruct settled charges and conservatively held rows at a refusal."""
        with closing(self.wallet.connect()) as db:
            rows = db.execute("SELECT job,ended,units FROM spend WHERE began<=?", (when,)).fetchall()
        group = shared = 0
        for job, ended, units in rows:
            amount = units if ended is not None and ended <= when else grounding.RESERVE
            shared += amount
            if job.startswith(self.prefix):
                group += amount
        return dict(at=when, shared_units=shared, group_units=group)

    def acquire(self, digest):
        # Hold before calling the existing wallet. The group lock is never
        # held during detection, wallet settlement, or on a cache-file lock.
        with self.condition:
            while True:
                if digest in self.active:
                    self.condition.wait()
                    continue
                if self.lookup(digest) is not None:
                    return "reuse"
                # Active requests may already appear in spend. Counting both
                # is conservative. Wait for settlement before declining.
                if self.total() + (1+len(self.active))*grounding.RESERVE <= GROUP_CAP:
                    self.active.add(digest)
                    return "hold"
                if not self.active:
                    return "budget_incomplete"
                self.condition.wait()

    def release(self, digest):
        with self.condition:
            self.active.remove(digest)
            self.condition.notify_all()


def _load_cached(wallet, digest, query):
    path = grounding.CACHE/(digest+".json")
    if path.is_file():
        rec = json.loads(path.read_bytes())
        _validate(wallet, rec, digest, query)
        return rec
    return None


def _verify_interruption(budget, item):
    digest = item["inputs"]["digest"]
    state, bill, proof = item["outcome"], item["bill"], item["stopped"]
    if (proof is None or not 0 < proof["at"] <= time.time()
            or proof != budget.snapshot(proof["at"]) or bill != budget.lookup(digest)
            or (grounding.CACHE/(digest+".json")).exists()):
        raise ValueError("unverified interruption or available original receipt")
    if state == "budget_incomplete":
        valid = bill is None and proof["group_units"]+grounding.RESERVE > GROUP_CAP
    elif state == "wallet_stopped":
        valid = bill is None and (proof["shared_units"]+grounding.RESERVE > grounding.OUTDOOR_CAP
                                  or proof["at"]+100 >= grounding.STOP)
    elif state == "request_incomplete":
        valid = bill is not None and bill["status"] in ("reserved", "unknown", "billed")
    else:
        valid = False
    if not valid:
        raise ValueError("interruption not supported by authoritative wallet")


def _attempt(work, row, window, image, query, budget, verify):
    key = row["id"]
    folder = work/key
    result = folder/(window.name+".json")
    before = folder/(window.name+".start")
    stopped = folder/(window.name+".stop")
    pixels = window.pixels(image)
    digest = _request(pixels, query)
    job = budget.prefix+key+"-"+window.name
    inputs = dict(job=job, digest=digest, window=window.describe(),
                  estimate_units=_forecast(row, window.size), reservation_units=grounding.RESERVE)
    if result.exists() or stopped.exists() or verify:
        saved = result if result.exists() or verify else stopped
        stored = json.loads(saved.read_bytes())
        if stored["inputs"] != inputs:
            raise ValueError("changed search input")
        rec, state, bill = stored["receipt"], stored["outcome"], stored["bill"]
        if budget.lookup(digest) != bill:
            raise ValueError("recorded charge changed")
        if rec is not None:
            _validate(budget.wallet, rec, digest, query)
            if (bill is None or rec["ledger_id"] != bill["ledger_id"] or stored["stopped"] is not None or
                    state != ("billed" if bill["job"] == job else "reused")):
                raise ValueError("unbound search result")
        else:
            _verify_interruption(budget, stored)
            _put(stopped, stored, verify=True)
        if (bill and bill["job"] == job) or state == "wallet_stopped":
            _put(before, inputs, verify=True)
        if saved == stopped:
            _put(result, stored)
        return stored
    ticket = budget.acquire(digest)
    rec = None
    state = "request_incomplete"
    try:
        if ticket == "budget_incomplete":
            state = ticket
        elif ticket == "reuse":
            # Recovery after the shared charge, even if the station record was
            # interrupted. Missing bytes and pending bills never cause a retry.
            prior = budget.lookup(digest)
            if prior["status"] == "billed":
                rec = _load_cached(budget.wallet, digest, query)
        else:
            _put(before, inputs)
            try:
                rec, _ = grounding.detect(pixels, query, job)
            except grounding.NoFunds:
                state = "wallet_stopped"
            except RuntimeError:
                # An interrupted provider call has already been marked unknown
                # by grounding. Unexpected local faults must not become nulls.
                if not budget.lookup(digest):
                    raise
        bill = budget.lookup(digest)
        if rec is None and bill is not None and bill["status"] == "billed":
            rec = _load_cached(budget.wallet, digest, query)
        if rec is not None:
            _validate(budget.wallet, rec, digest, query)
            if bill is None or bill["ledger_id"] != rec["ledger_id"]:
                raise ValueError("unbilled request")
            state = "billed" if bill["job"] == job else "reused"
        if bill and bill["job"] == job:
            _put(before, inputs, verify=True)
        stored = dict(inputs=inputs, receipt=rec, outcome=state, bill=bill,
                      stopped=budget.snapshot(time.time()) if rec is None else None)
        if rec is None:
            _verify_interruption(budget, stored)
            _put(stopped, stored)
        _put(result, stored)
        return stored
    finally:
        if ticket == "hold":
            budget.release(digest)


def station(root, work, frozen, manifest_sha, budget, verify):
    folder = root/frozen["id"]
    row, q2, originals, observations, image = _input(folder, budget.wallet)
    if row != frozen:
        raise ValueError("station changed after planning")
    query = q2["query"]
    raw = {r["ledger_id"]: r for r in originals}
    attempts = []
    charges, pending = {}, {}
    keep = dict(box=q2["box"], selected=q2["selected"], evidence=[], change="not_triggered")
    decision = keep

    def acquire(window):
        attempt = _attempt(work, row, window, image, query, budget, verify)
        bill, rec = attempt["bill"], attempt["receipt"]
        if bill and bill["job"] == attempt["inputs"]["job"]:
            table = charges if bill["status"] == "billed" else pending
            table[bill["ledger_id"]] = bill["units"]
        detail = dict(name=window.name, outcome=attempt["outcome"], digest=attempt["inputs"]["digest"],
                      sha256=_sha((work/row["id"]/(window.name+".json")).read_bytes()),
                      ledger_id=bill["ledger_id"] if bill else None)
        attempts.append(detail)
        if rec is None:
            return None
        if raw.setdefault(rec["ledger_id"], rec) != rec:
            raise ValueError("conflicting cached receipt")
        point = q6.observe(window, rec)
        detail.update(projected=point["box"], cut=point["cut"], status=point["status"])
        return point

    if row["trigger"]:
        for window, digest in zip(q6.SEARCH, row["search"]):
            obs = acquire(window)
            if obs is None:
                break
            if obs["digest"] != digest:
                raise ValueError("changed search image")
            observations.append(obs)
        else:
            checks = []
            for index, nominee in enumerate(q6.nominate(q2, observations)):
                pair = []
                checks.append(pair)
                for window in q6.contexts(index, nominee):
                    item = acquire(window)
                    if item is None:
                        break
                    pair.append(item)
                if len(pair) != len(q6.contexts(index, nominee)):
                    break
            else:
                decision = q6.choose(q2, observations, checks)
        if decision is keep:
            decision = dict(keep, change=attempts[-1]["outcome"])
    # Independent method cost includes baseline and unique reused receipts.
    # Incremental charge counts only this group's new authoritative bills.
    units = {i: grounding.amount(d["usage"]) for i, d in raw.items()}
    units.update(charges)
    result = dict(decision, kind=q6.VERSION, id=row["id"], query=query,
                  model=q2["model"], prompt_sha256=q2["prompt_sha256"],
                  trigger=row["trigger"], manifest_sha=manifest_sha,
                  original_sha=row["q2_sha"], original_digest=q2["digest"],
                  status="ok" if decision["box"] else "no_consensus",
                  calls=len(units), ledger_id=list(units), attempts=attempts,
                  cost_cny=sum(units.values())/1e7, elapsed_s=sum(r["elapsed_s"] for r in raw.values()),
                  new_units=sum(charges.values()), pending_units=sum(pending.values()),
                  missing_receipts=[i for i in units if i not in raw])
    result["digest"] = _digest(result)
    _put(folder/"q6.json", result, verify)
    return result


def _report(outputs, budget, full):
    charged = sum(o["new_units"] for o in outputs)
    pending = sum(o["pending_units"] for o in outputs)
    total = budget.total()
    if full and charged+pending != total:
        raise ValueError("unattributed Q6 wallet entries")
    return dict(processed=len(outputs), full=full, triggered=sum(bool(o["trigger"]) for o in outputs),
                changes=dict(Counter(o["change"] for o in outputs)),
                requests=sum(len(o["attempts"]) for o in outputs),
                receipts=dict(Counter(a["outcome"] for o in outputs for a in o["attempts"])),
                stream_sha=_digest([o["digest"] for o in outputs]),
                independent_method_cny=sum(round(o["cost_cny"]*1e7) for o in outputs)/1e7,
                independent_model_s=sum(o["elapsed_s"] for o in outputs),
                additional_billed_units=charged, additional_pending_units=pending,
                pilot_and_full_wallet_units=total, group_cap=GROUP_CAP)


def run(root, work, *, consensus_sha, manifest_sha=None, execute=False, verify=False, limit=None, workers=1):
    if (workers not in (1, 2) or limit not in (None, BATCH) or (execute and verify)
            or (execute or verify) != bool(manifest_sha)):
        raise ValueError("choose a dry run or one pinned execution/replay")
    if not grounding.LOG.is_file():
        raise ValueError("original shared wallet is required")
    cv2.setNumThreads(1)
    wallet = grounding.StudyWallet(grounding.LOG)
    plan = prepare(root, consensus_sha, wallet)
    path = work/"manifest.json"
    _put(path, plan, verify=execute or verify)
    digest = _sha(path.read_bytes())
    cohort = plan["rows"]
    cases = cohort[:limit]
    preview = dict(plan["report"], manifest_sha=digest, first_eight=[r["id"] for r in cohort[:BATCH]],
                   selected=len(cases), selected_triggers=sum(bool(r["trigger"]) for r in cases))
    print(json.dumps(preview, sort_keys=True), flush=True)
    if not execute and not verify:
        return preview
    if digest != manifest_sha:
        raise ValueError("different trigger manifest")
    budget = Budget(wallet, consensus_sha)
    with _exclusive(grounding.LOG.parent/(budget.prefix+"writer.lock")):
        def process(row):
            return station(root, work, row, digest, budget, verify)

        with ThreadPoolExecutor(max_workers=workers) as pool:
            outputs = []
            for result in pool.map(process, cases):
                outputs.append(result)
                if len(outputs) % 5 == 0:
                    print(len(outputs), len(cases), "group_units", budget.total(), flush=True)
        report = _report(outputs, budget, len(cases) == len(cohort))
        name = "pilot.json" if limit else "summary.json"
        if limit:
            # The group balance may grow after the pilot. Retain only this
            # prefix's attributed units when replaying its historical record.
            report.pop("pilot_and_full_wallet_units")
        _put(work/name, report, verify)
        print(json.dumps(report, sort_keys=True), flush=True)
        return report


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("root", type=Path)
    cli.add_argument("work", type=Path)
    cli.add_argument("--consensus-sha", required=True)
    cli.add_argument("--manifest-sha")
    cli.add_argument("--workers", type=int, choices=(1, 2), default=1)
    cli.add_argument("--limit", type=int, choices=(BATCH,))
    action = cli.add_mutually_exclusive_group(required=True)
    action.add_argument("--prepare", action="store_true")
    action.add_argument("--execute", action="store_true")
    action.add_argument("--verify", action="store_true")
    args = vars(cli.parse_args())
    args.pop("prepare")
    run(**args)


if __name__ == "__main__":
    main()
