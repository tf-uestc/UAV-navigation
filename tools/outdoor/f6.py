"""F6 paired, retrospective recovery. Acquisition is limited to missing model receipts."""
import argparse
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
import time

import cv2
import numpy as np

from navigation_core.outdoor import recovery
from navigation_core.outdoor.reobserve import propose
from . import consensus, grounding, relook as ops
from .sensors import read_observation, view_for


VERSION = "f6-replay-1"
BRANCHES = ("Q2", "Q6")
CAP = 16_000_000
WINDOWS = tuple(ops.q6.Window(w.name[:-5], w.family, w.rect, w.size) for w in ops.q6.ORIGINAL[1:])
CODE = {Path(path).name: ops._sha(Path(path).read_bytes())
        for path in (__file__, recovery.__file__, ops.__file__)}


@dataclass(frozen=True)
class Inputs:
    first: Path
    second: Path
    r3: Path
    asks: Path
    q2: Path
    q6: Path


def _load(path):
    return json.loads(path.read_bytes())


def _hash(path):
    return ops._sha(path.read_bytes())


def _keys(path, pattern="*/sensor.json"):
    return sorted(p.parent.name if "/" in pattern else p.stem for p in path.glob(pattern)
                  if p.name != "settings.json")


def _observation(folder):
    meta = _load(folder/"sensor.json")
    cam, scans = read_observation(folder)
    payload = dict(meta_sha=_hash(folder/"sensor.json"), image_sha=_hash(folder/"image.png"),
                   jpg_sha=_hash(folder/"rgb.jpg"), lidar_sha=_hash(folder/"lidar.npz"),
                   stamp_ns=cam.stamp_ns, eye=cam.origin.tolist(), channel=meta["camera"],
                   latest_ns=scans[-1].stamp_ns if scans else None)
    return meta, cam, scans, payload


def _validate_value(value, cam):
    point, distance = value["surface_enu"], value["range_m"]
    if (point is None) != (distance is None):
        raise ValueError("incomplete baseline range")
    if point is not None and (not value["box"] or not math.isfinite(distance) or distance <= 0
                              or not math.isclose(math.dist(point, cam.origin), distance, abs_tol=1e-7)):
        raise ValueError("invalid baseline surface")


def _prediction(root, folder, cam, name, mode):
    path = root/(folder.name+".json")
    receipt = folder/name
    record = _load(receipt)
    packet = _load(path)
    if packet["identity"] != ops._sha((folder/"sensor.json").read_bytes()+receipt.read_bytes()):
        raise ValueError("prediction identity mismatch")
    matches = [r for r in packet["estimates"] if r["mode"] == mode]
    if len(matches) != 1:
        raise ValueError("missing or duplicate baseline")
    value = matches[0]
    meta = _load(folder/"sensor.json")
    if (value["id"] != folder.name or value["receipt"] != name or value["box"] != record["box"]
            or value["detector"] != record["status"] or value["digest"] != record["digest"]
            or value["ledger_id"] != record["ledger_id"] or value["model_s"] != record["elapsed_s"]
            or value["model_cny"] != record["cost_cny"] or meta["query"] != record["query"]
            or value["stamp_ns"] != cam.stamp_ns or value["camera"] != meta["camera"]
            or not math.dist(cam.origin, value["eye"]) <= 1.e-7 or not 0 <= value["ms"] < math.inf):
        raise ValueError("unpaired prediction")
    _validate_value(value, cam)
    if mode == "F4":
        sides = value["side_inputs"]
        if sides and (len(sides) != 2 or sorted(s["side"] for s in sides) != [-1, 1] or
                      min(s["stamp_ns"] for s in sides) <= cam.stamp_ns):
            raise ValueError("invalid original stereo timeline")
    return value, _hash(path)


def _ask(inputs, key, meta, cam, scans, r3, r3_sha):
    path = inputs.asks/(key+".json")
    packet = _load(path)
    action = propose(meta["first_body_enu"], np.asarray(meta["first_flu_to_enu"]), cam, scans, r3)
    if (packet["id"] != key or packet["base"] != "R3" or packet["input"] != r3_sha
            or packet["decision"] != action or not 0 <= packet["ms"] < math.inf):
        raise ValueError("different frozen R3 viewpoint decision")
    return action, dict(sha=_hash(path), input=r3_sha, trigger=action["review"], why=action["why"],
                        ms=packet["ms"], r3_ms=r3["ms"])


def _later(folder, meta, first, action, wallet, need_inputs):
    """Verify the pre-existing fixture and reuse its already billed 512 JPEG detection."""
    new, cam, _, proof = _observation(folder)
    delta = math.dist(meta["first_body_enu"], new["first_body_enu"])
    rotation = np.asarray(new["first_flu_to_enu"])
    yaw = math.atan2(rotation[1, 0], rotation[0, 0])
    if (not action["review"] or new["query"] != meta["query"] or new["camera"] != action["channel"]
            or not cam.stamp_ns > first["stamp_ns"] or proof["image_sha"] == first["image_sha"]
            or not math.dist(new["first_body_enu"], action["body_enu"]) <= .025
            or not abs(math.remainder(yaw-action["yaw_enu"], 2*math.pi)) <= .003
            or not abs(action["shift_m"]-delta) <= .025):
        raise ValueError("second exposure does not match frozen pose")
    raw = _load(folder/"detector.json")
    query = meta["query"]
    digest = ops._request(ops._pixels((folder/"rgb.jpg").read_bytes()), query)
    ops._validate(wallet, raw, digest, query)
    proof.update(body_shift_m=delta, eye_shift_m=math.dist(first["eye"], cam.origin),
                 q0_sha=_hash(folder/"detector.json"), original_ledger_id=raw["ledger_id"],
                 q0_digest=digest, requested_shift_m=action["shift_m"])
    if need_inputs:
        pixels = ops._pixels((folder/"image.png").read_bytes())
        proof["search"] = [ops._request(w.pixels(pixels), query) for w in WINDOWS]
    return proof


def _case(inputs, key, wallet):
    folder = inputs.first/key
    meta, cam, scans, first = _observation(folder)
    r3, r3_sha = _prediction(inputs.r3, folder, cam, "detector.json", "R3")
    action, ask = _ask(inputs, key, meta, cam, scans, r3, r3_sha)
    q2, q6 = _load(folder/"consensus.json"), _load(folder/"q6.json")
    if (q2 != consensus.aggregate(folder) or q6["original_sha"] != _hash(folder/"consensus.json")
            or q6["original_digest"] != q2["digest"] or q6["kind"] != ops.q6.VERSION
            or q6["id"] != key or q6["digest"] != ops._digest({k: v for k, v in q6.items() if k != "digest"})):
        raise ValueError("changed baseline receipts")
    routes, forecasts = {}, {}
    for tag, root, receipt in (("Q2", inputs.q2, "consensus.json"), ("Q6", inputs.q6, "q6.json")):
        f4, digest = _prediction(root, folder, cam, receipt, "F4")
        forecasts[tag] = f4
        routes[tag] = dict(f4_sha=digest, receipt_sha=_hash(folder/receipt),
                           trigger=bool(action["review"] and f4["surface_enu"] is None),
                           side_ns=[s["stamp_ns"] for s in f4["side_inputs"]])
    need = any(r["trigger"] for r in routes.values())
    second = None
    if (inputs.second/key).is_dir():
        second = _later(inputs.second/key, meta, first, action, wallet, need)
    row = dict(id=key, first=first, ask=ask, routes=routes, second=second,
               q6_digest=q6["digest"], prompt_tokens={"1024": _load(folder/"scale2.json")["usage"]["prompt_tokens"]})
    return row, forecasts, cam


def _enabled(row):
    return any(a["trigger"] for a in row["routes"].values())


def freeze(inputs, wallet, consensus_sha, q6_sha):
    keys = _keys(inputs.first)
    if (not keys or inputs.first.name != "sensor" or inputs.second.name != "sensor"
            or inputs.first.resolve() == inputs.second.resolve() or _keys(inputs.asks, "*.json") != keys):
        raise ValueError("invalid original or asks roster")
    settings = {}
    for pred, mode, receipt in ((inputs.r3, "R3", "detector.json"),
                                (inputs.q2, "F4", "consensus.json"), (inputs.q6, "F4", "q6.json")):
        config = _load(pred/"settings.json")
        if _keys(pred, "*.json") != keys or mode not in config["modes"] or config["receipt"] != receipt:
            raise ValueError("incomplete prediction roster")
        settings[receipt] = _hash(pred/"settings.json")
    rows = [_case(inputs, key, wallet)[0] for key in keys]
    q2_stream = "".join(r["routes"]["Q2"]["receipt_sha"]+"  sensor/"+r["id"]+"/consensus.json\n"
                        for r in rows)
    if (ops._sha(q2_stream.encode()) != consensus_sha
            or ops._digest([r["q6_digest"] for r in rows]) != q6_sha):
        raise ValueError("changed Q2 or Q6 stream")
    if set(_keys(inputs.second))-set(r["id"] for r in rows if r["ask"]["trigger"]):
        raise ValueError("unrequested reobservation")
    schedules = {tag: [r["id"] for r in rows if r["routes"][tag]["trigger"]] for tag in BRANCHES}
    schedules["union"] = [r["id"] for r in rows if _enabled(r)]
    active = [r for r in rows if _enabled(r) and r["second"]]
    report = dict(N=len(rows), acquired=sum(r["second"] is not None for r in rows),
                  asked=sum(r["ask"]["trigger"] for r in rows),
                  totals={k: len(ids) for k, ids in schedules.items()},
                  trigger_sha={k: ops._digest(ids) for k, ids in schedules.items()},
                  maximum_requests=5*len(active),
                  distinct_inputs=len({d for r in active for d in r["second"]["search"]}),
                  estimated_units=sum(5*ops._forecast(r, 1024) for r in active),
                  uncached_180_token_units=sum(5*ops._forecast(r, 1024, 180) for r in active))
    return dict(version=VERSION, code=CODE, schema=settings, model=grounding.MODEL,
                prompt_sha=ops._sha(grounding.PROMPT.encode()), opencv=cv2.__version__,
                consensus_sha=consensus_sha, q6_sha=q6_sha, cap=CAP, wallet_cap=grounding.OUTDOOR_CAP,
                reservation=grounding.RESERVE, stop=grounding.STOP, report=report, rows=rows)


class _IncrementLimit(Exception):
    pass


class Budget(ops.Budget):
    """Reuse Q6's receipt protocol, with a separate smaller accounting envelope."""

    def __init__(self, wallet, consensus_sha):
        super().__init__(wallet, consensus_sha)
        self.prefix = "F6-"+consensus_sha+"-"

    def total(self):
        value = super().total()
        if value > CAP:
            raise ValueError("F6 envelope exceeded")
        return value

    def acquire(self, digest):
        with self.condition:
            while True:
                if digest in self.active:
                    self.condition.wait()
                    continue
                if self.lookup(digest):
                    return "reuse"
                if self.total()+(1+len(self.active))*grounding.RESERVE <= CAP:
                    self.active.add(digest)
                    return "hold"
                if not self.active:
                    raise _IncrementLimit()
                self.condition.wait()


def _attempt(work, row, window, pixels, query, budget, verify):
    stop = work/row["id"]/(window.name+".limit")
    digest = ops._request(window.pixels(pixels), query)
    if stop.exists():
        saved = _load(stop)
        when = saved["at"]
        if (not 0 < when <= time.time() or budget.lookup(digest) or
                saved != dict(budget.snapshot(when), digest=digest, limit=CAP) or
                saved["group_units"]+grounding.RESERVE <= CAP):
            raise ValueError("invalid F6 budget stop")
        return None
    try:
        return ops._attempt(work, row, window, pixels, query, budget, verify)
    except _IncrementLimit:
        proof = dict(budget.snapshot(time.time()), digest=digest, limit=CAP)
        ops._put(stop, proof)
        return None


def _purchase(inputs, row, work, budget, verify):
    """Exactly one union purchase, never an additional camera or retargeted exposure."""
    folder = inputs.second/row["id"]
    query = _load(folder/"sensor.json")["query"]
    image = ops._pixels((folder/"image.png").read_bytes())
    raw = [_load(folder/"detector.json")]
    log, billed, held = [], 0, 0
    status, consensus_record = "ok", None
    for window, expected in zip(WINDOWS, row["second"]["search"]):
        item = _attempt(work/"requests", row, window, image, query, budget, verify)
        if item is None:
            status = "budget_incomplete"
            log.append(dict(name=window.name, state=status, digest=expected))
            break
        if item["inputs"]["digest"] != expected:
            raise ValueError("changed supplementary viewport")
        bill = item["bill"]
        if bill and bill["job"] == item["inputs"]["job"]:
            if bill["status"] == "billed":
                billed += bill["units"]
            else:
                held += bill["units"]
        log.append(dict(name=window.name, state=item["outcome"], digest=expected,
                        bill=bill, sha=_hash(work/"requests"/row["id"]/(window.name+".json"))))
        if not item["receipt"]:
            status = item["outcome"]
            break
        raw.append(item["receipt"])
    else:
        # Archive a separate six-receipt bundle. Never edit the original second exposure.
        staged = work/"receipts"/row["id"]
        ops._put(staged/"sensor.json", dict(query=query), verify)
        for name, value in zip(consensus.ORDER, raw):
            ops._put(staged/name, value, verify)
        consensus_record = consensus.aggregate(staged)
        ops._put(staged/"consensus.json", consensus_record, verify)
    unique = {rec["ledger_id"]: rec for rec in raw}
    costs = {i: grounding.amount(rec["usage"]) for i, rec in unique.items()}
    for step in log:
        bill = step.get("bill")
        if bill and bill["status"] == "billed":
            costs[bill["ledger_id"]] = bill["units"]
    support = [] if not consensus_record else sorted({rec["ledger_id"] for name, rec in zip(consensus.ORDER, raw)
                                                     if name in consensus_record["support"]})
    return dict(status=status, receipt=consensus_record, support=support, attempts=log,
                independent_units=sum(costs.values()), independent_s=sum(r["elapsed_s"] for r in unique.values()),
                ledger=list(costs), original_q0_units=grounding.amount(raw[0]["usage"]),
                original_q0_s=raw[0]["elapsed_s"], new_units=billed, pending_units=held)


def _recover(camera, original, second, current, support):
    """The input is a single branch's censored F4 output and the audited second Q2."""
    if original["surface_enu"] is not None or original["range_m"] is not None:
        raise ValueError("cannot refine a previously returned distance")
    meta, other, scans, _ = second
    evidence = {}
    start = time.perf_counter()
    value = recovery.recover(camera, original["box"], view_for(other, scans, current["box"]),
                             len(support), evidence=evidence)
    elapsed = (time.perf_counter()-start)*1000.
    if value.surface_enu is None:
        return None, dict(evidence, rejection=value.reason), elapsed
    index = evidence.get("selected_row")
    if (value.source != "lidar" or evidence.get("views") != len(set(support)) or not scans
            or not 0 <= other.stamp_ns-scans[-1].stamp_ns <= 200_000_000
            or evidence.get("scan_ns") != scans[-1].stamp_ns or type(index) is not int
            or not 0 <= index < len(scans[-1].points_enu)
            or tuple(scans[-1].points_enu[index]) != value.surface_enu):
        raise ValueError("returned surface not found in the latest physical scan")
    result = dict(asdict(value), eye=other.origin.tolist(), camera=meta["camera"], stamp_ns=other.stamp_ns,
                  nscans=len(scans), age_ms=(other.stamp_ns-scans[-1].stamp_ns)*1e-6,
                  box=current["box"], detector=current["status"], receipt="consensus.json",
                  digest=current["digest"], ledger_id=current["ledger_id"], range_m=value.range_m(other))
    result["surface_enu"] = list(value.surface_enu)
    _validate_value(result, other)
    return result, evidence, elapsed


def _branch(tag, row, original, camera, packet, second, saved_ms=None):
    route = row["routes"][tag]
    active = bool(original["surface_enu"] is None and row["ask"]["trigger"])
    if route["trigger"] != active:
        raise ValueError("branch trigger mismatch")
    # Enforce branch isolation, even if the other method bought a usable packet.
    proposal, proof, acquisition = None, {}, None
    ms = 0.
    reason = "baseline_available" if original["surface_enu"] is not None else "not_requested"
    if active:
        reason = "missing_second"
        if packet:
            acquisition = row["second"]
            receipt = packet["receipt"]
            reason = packet["status"]
            if receipt:
                reason = "no_second_box"
                if receipt["box"]:
                    proposal, proof, ms = _recover(camera, original, second, receipt, packet["support"])
                    reason = "recovered" if proposal else "rejected"
    else:
        packet = None
    if saved_ms is not None:
        if not 0 <= saved_ms < math.inf or (ms == 0. and saved_ms != 0.):
            raise ValueError("invalid archived runtime")
        ms = saved_ms
    decision = row["ask"]["ms"]+row["ask"]["r3_ms"] if original["surface_enu"] is None else 0.
    chosen = dict(original) if proposal is None else proposal
    chosen.update(id=row["id"], mode="F6"+tag, base="F4", second_look=active, use_second=proposal is not None,
                  trigger=row["ask"]["why"], decision=reason, decision_ms=decision+ms,
                  ms=original["ms"]+decision+ms, load_ms=original["load_ms"],
                  model_s=original["model_s"]+(packet["independent_s"] if packet else 0.),
                  model_cny=(round(original["model_cny"]*1e7)+(packet["independent_units"] if packet else 0))/1e7,
                  shift_m=acquisition["body_shift_m"] if acquisition else 0.)
    return dict(tag=tag, baseline=original, final=chosen, used=proposal is not None, requested=active,
                decision=reason, evidence=proof, recovery_ms=ms, trigger_ms=decision,
                packet_sha=ops._digest(packet) if packet else None)


def station(inputs, work, row, manifest_sha, budget, verify):
    check, baselines, cam = _case(inputs, row["id"], budget.wallet)
    if row != check:
        raise ValueError("different sensor or baseline after freeze")
    key = row["id"]
    path = work/"decisions"/(key+".json")
    previous = _load(path)["branches"] if path.exists() or verify else None
    packet = second = None
    if _enabled(row) and row["second"] is not None:
        packet = _purchase(inputs, row, work, budget, verify)
        second = _observation(inputs.second/key)
    branches = {}
    for tag in BRANCHES:
        branches[tag] = _branch(tag, row, baselines[tag], cam, packet, second,
                                previous[tag]["recovery_ms"] if previous else None)
    result = dict(id=key, manifest_sha=manifest_sha, packet=packet, branches=branches)
    ops._put(path, result, verify)
    return result


def run(inputs, work, *, consensus_sha, q6_sha, manifest_sha=None, execute=False, verify=False,
        limit=None, workers=1):
    if (workers not in (1, 2) or limit not in (None, 8) or (execute and verify)
            or bool(execute or verify) != bool(manifest_sha)):
        raise ValueError("choose a dry run or pinned execution/replay")
    if not grounding.LOG.is_file():
        raise ValueError("original shared wallet required")
    cv2.setNumThreads(1)
    wallet = grounding.StudyWallet(grounding.LOG)
    plan = freeze(inputs, wallet, consensus_sha, q6_sha)
    path = work/"manifest.json"
    ops._put(path, plan, verify=execute or verify)
    pin = _hash(path)
    rows = plan["rows"][:limit]
    preview = dict(plan["report"], manifest_sha=pin, selected=len(rows),
                   first_eight=[r["id"] for r in plan["rows"][:8]],
                   selected_union=sum(_enabled(r) for r in rows))
    print(json.dumps(preview, sort_keys=True), flush=True)
    if not execute and not verify:
        return preview
    if pin != manifest_sha:
        raise ValueError("different F6 trigger manifest")
    wallet_guard = Budget(wallet, consensus_sha)
    with ops._exclusive(grounding.LOG.parent/(wallet_guard.prefix+"writer.lock")):
        def process(row):
            return station(inputs, work, row, pin, wallet_guard, verify)

        with ThreadPoolExecutor(max_workers=workers) as pool:
            results = []
            for result in pool.map(process, rows):
                results.append(result)
                if len(results) % 10 == 0:
                    print(len(results), len(rows), "F6 units", wallet_guard.total(), flush=True)
        packets = [r["packet"] for r in results if r["packet"]]
        billed, held = (sum(p[field] for p in packets) for field in ("new_units", "pending_units"))
        if not limit and wallet_guard.total() != billed+held:
            raise ValueError("unattributed F6 wallet entries")
        summary = dict(N=len(results), manifest_sha=pin, stream_sha=ops._digest(results),
                       union_packets=len(packets), billed_units=billed, pending_units=held,
                       attempts=dict(Counter(s["state"] for p in packets for s in p["attempts"])),
                       outcomes={tag: dict(Counter(r["branches"][tag]["decision"] for r in results))
                                 for tag in BRANCHES})
        ops._put(work/("pilot.json" if limit else "summary.json"), summary, verify)
        print(json.dumps(summary, sort_keys=True), flush=True)
        return summary


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    for name in ("first", "second", "r3", "asks", "q2", "q6", "work"):
        cli.add_argument(name, type=Path)
    cli.add_argument("--consensus-sha", required=True)
    cli.add_argument("--q6-sha", required=True)
    cli.add_argument("--manifest-sha")
    cli.add_argument("--limit", type=int, choices=(8,))
    cli.add_argument("--workers", type=int, choices=(1, 2), default=1)
    act = cli.add_mutually_exclusive_group(required=True)
    for option in ("prepare", "execute", "verify"):
        act.add_argument("--"+option, action="store_true")
    args = vars(cli.parse_args())
    args.pop("prepare")
    inputs = Inputs(**{key: args.pop(key) for key in Inputs.__annotations__})
    run(inputs, **args)


if __name__ == "__main__":
    main()
