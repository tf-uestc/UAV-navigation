"""Sensor-only F8 replay. Reads existing paid receipts. Never issues a model request."""
import argparse
from collections import Counter
from contextlib import closing
from dataclasses import asdict, dataclass, replace
import json
import math
from pathlib import Path
import re
import sqlite3
import time
from zipfile import BadZipFile
import zlib

import cv2
import numpy as np

from navigation_core.outdoor import dense, near_backup, second as policy
from navigation_core.outdoor.contracts import Estimate
from navigation_core.outdoor.ranging import estimate as laser
from . import consensus, f6, grounding, relook as ops
from .sensors import native_depth, near_view, stereo_observations, view_for
from .tile_detect import WINDOWS, global_box


TAGS = ("F8", "F8V", "F8N", "F8VN")
VERSION = "two-station-1"
CAP = 16_000_000
CODE = {Path(p).name: ops._sha(Path(p).read_bytes()) for p in
        (__file__, policy.__file__, dense.__file__, near_backup.__file__, f6.__file__, consensus.__file__)}


@dataclass(frozen=True)
class Inputs:
    first: Path
    second: Path
    r3: Path
    asks: Path
    q2: Path
    later: Path
    stereo: Path
    stereo2: Path


def _need(ok, reason):
    if not ok:
        raise ValueError(reason)


class Ledger:
    """Snapshot only the shared spend table. No socket, environment secrets or writes."""

    def __init__(self, path, purchase_sha):
        _need(re.fullmatch("[0-9a-f]{64}", purchase_sha), "invalid F8 purchase digest")
        self.prefix = "F8-"+purchase_sha+"-"
        with closing(sqlite3.connect(path.resolve().as_uri()+"?mode=ro", uri=True)) as db:
            db.row_factory = sqlite3.Row
            raw = db.execute("SELECT id,job,n,digest,units,status,request_id,prompt,completion,cached,began,ended "
                             "FROM spend").fetchall()
        self.by_id = {r["id"]: dict(r) for r in raw}
        self.by_digest = Counter(r["digest"] for r in raw)
        self.charges = {r["id"]: r["units"] for r in raw if r["job"].startswith(self.prefix)}
        _need(sum(self.charges.values()) <= CAP and
              sum(r["units"] for r in raw) <= grounding.OUTDOOR_CAP, "budget exceeded")

    def verify(self, rec, digest):
        r = self.by_id.get(rec["ledger_id"])
        usage = rec["usage"]
        units = grounding.amount(usage)
        cached = (usage.get("prompt_tokens_details") or {}).get("cached_tokens", 0)
        _need(r and self.by_digest[digest] == 1 and r["digest"] == digest == rec["digest"]
              and r["status"] == "billed" and r["n"] == 1 and r["request_id"] == rec["request_id"]
              and 0 < units == r["units"] == round(rec["cost_cny"]*1e7)
              and (r["prompt"], r["completion"], r["cached"]) ==
                  (usage["prompt_tokens"], usage["completion_tokens"], cached)
              and r["ended"] is not None and 0 < r["began"] <= r["ended"] < math.inf
              and rec["model"] == grounding.MODEL and rec["prompt_sha256"] == ops._sha(grounding.PROMPT.encode())
              and (rec["box"], rec["status"]) == grounding.parse(rec["reply"]), "unverified ledger receipt")


def _votes(folder, query, wallet, later):
    q = f6._load(folder/"consensus.json")
    _need(q == consensus.aggregate(folder) and q["query"] == query, "changed Q2 vote")
    image = ops._pixels((folder/"image.png").read_bytes())
    votes, bills = [], []
    for j, w in enumerate(ops.q6.ORIGINAL):
        _need(w.name == consensus.ORDER[j], "unexpected Q2 layout")
        pixels = w.pixels(image) if j else ops._pixels((folder/"rgb.jpg").read_bytes())
        raw = f6._load(folder/w.name)
        digest = ops._request(pixels, query)
        ops._validate(wallet, raw, digest, query)
        box, cut = raw["box"], False
        if j >= 2 and box is not None:
            cut = any(abs(v-b) <= 12 and edge not in (0, 512)
                      for v, b, edge in zip(box, (0, 0, 1000, 1000), WINDOWS[j-2]))
            box = global_box(box, j-2)
        key = raw["ledger_id"]
        bill = wallet.by_id[key]
        owner = bill["job"]
        if owner.startswith("F8-"):
            _need(later and j > 0 and owner.startswith(wallet.prefix), "wrong F8 purchase group")
            kind = "new"
        elif owner.startswith("F6-"):
            _need(later and j > 0, "unexpected F6 charge")
            kind = "cached_f6"
        else:
            kind = "initial" if not later else "original_q0" if j == 0 else "cached_other"
        votes.append(policy.Vote(tuple(box) if box else None, digest, key, j < 2, cut))
        bills.append(dict(window=w.name, job=owner, key=key, kind=kind, units=bill["units"],
                          elapsed_s=raw["elapsed_s"], digest=digest, receipt_sha=f6._hash(folder/w.name)))
    return q, tuple(votes), bills, image


def _estimate(record):
    return Estimate(**{name: record[name] for name in Estimate.__annotations__})


def _check_real(record, cam, scans, sides):
    _need(record["side_inputs"] == sides and record["nscans"] == len(scans)
          and record["age_ms"] == ((cam.stamp_ns-scans[-1].stamp_ns)*1e-6 if scans else None)
          and 0 <= record["load_ms"] < math.inf, "prediction differs from raw sensors")
    value = _estimate(record)
    if record["box"] is None:
        _need(value == Estimate(None, None, "detector", 0., 0, record["detector"]),
              "changed missing-box prediction")
    if value.surface_enu is not None and value.source == "lidar":
        _need(scans and 0 <= cam.stamp_ns-scans[-1].stamp_ns <= 200_000_000
              and np.any(np.all(scans[-1].points_enu == np.asarray(value.surface_enu), axis=1)),
              "unmeasured laser point")


def _controls(baseline, view, saved):
    """Replay infer's five probes, including explicit None on a rejected baseline."""
    expected = {}
    for name, value in (("none", None), ("near_false", 1.4), ("far_false", 47.),
                        ("nan", np.nan), ("jitter", 1.4)):
        packet = None
        if value is not None:
            field = np.full((256, 256), value, np.float32)
            if name == "jitter":
                field += np.random.RandomState(0).normal(0., .00025, field.shape)
            packet = near_view(view.camera, view.box, field, view.camera.stamp_ns)
        check = near_backup.supplement(baseline, view, packet)
        changed = check != baseline
        valid = check.surface_enu is not None
        _need(not (changed if baseline.surface_enu is not None else valid), "F4N control altered a measurement")
        expected[name] = dict(changed_vs_base=changed, valid=valid, r=check.range_m(view.camera),
                              source=check.source, reason=check.reason)
    _need(ops._digest(saved) == ops._digest(expected), "F4N controls do not replay")


def _native(folder, meta, baseline, view):
    """Reproduce optional_depth's invalid clock and malformed packet handling."""
    if baseline.surface_enu is not None:
        return baseline, None
    try:
        stamp = meta["depth_ns"]
        if (type(stamp) is not int or not meta["first_ns"] <= stamp <= meta["last_ns"]
                or abs(view.camera.stamp_ns-stamp) > 20_000_000):
            raise ValueError("depth clock")
        depth = native_depth(folder)
    except (ValueError, OSError, KeyError, EOFError, TypeError, BadZipFile, zlib.error) as exc:
        return baseline, type(exc).__name__
    packet = near_view(view.camera, view.box, depth, stamp)
    return near_backup.supplement(baseline, view, packet), None


def _station(folder, pred, stereo, wallet, later, verify):
    meta, cam, scans, evidence = f6._observation(folder)
    q, votes, bills, image = _votes(folder, meta["query"], wallet, later)
    others, sides = stereo_observations(folder, cam, stereo)
    _need(len(sides) == 2 and len({s["stamp_ns"] for s in sides}) == 2, "incomplete side exposure pair")
    primary, identity = f6._prediction(pred, folder, cam, "consensus.json", "F4")
    _check_real(primary, cam, scans, sides)
    evidence.update(receipt_sha=f6._hash(folder/"consensus.json"), prediction_sha=identity, f4=primary, bills=bills)
    box = tuple(q["box"]) if q["box"] else None
    station = policy.Station(cam, scans, box, _estimate(primary), votes, image, tuple(others))
    view = view_for(cam, scans, box) if box else None
    if verify and box:
        check = dense.estimate(view, image, others)
        _need(ops._digest(asdict(check)) == ops._digest(asdict(station.value)), "F4 does not replay")
    if later:
        supplementary, _ = f6._prediction(pred, folder, cam, "consensus.json", "F4N")
        _check_real(supplementary, cam, scans, sides)
        evidence.update(f4n=supplementary, depth_sha=f6._hash(folder/"depth.npz"))
        if box:
            _need(supplementary["base"] == "F4"
                  and ops._digest(supplementary["base_estimate"]) == ops._digest(asdict(station.value)),
                  "F4N base is not its own F4")
            _controls(station.value, view, supplementary.get("controls"))
            actual, error = _native(folder, meta, station.value, view)
            _need(error == supplementary["depth_error"]
                  and ops._digest(asdict(actual)) == ops._digest(asdict(_estimate(supplementary))),
                  "F4N does not replay")
        else:
            _need("controls" not in supplementary and supplementary["depth_error"] is None,
                  "unexpected F4N evidence without a box")
    return meta, station, evidence


def _initial(inputs, key, wallet, verify):
    folder = inputs.first/key
    meta, station, original = _station(folder, inputs.q2, inputs.stereo, wallet, False, verify)
    cam, scans = station.camera, station.scans
    r3, r3_sha = f6._prediction(inputs.r3, folder, cam, "detector.json", "R3")
    if verify and r3["box"]:
        expected = laser(view_for(cam, scans, r3["box"]), "R3")
        _need(ops._digest(asdict(expected)) == ops._digest(asdict(_estimate(r3))), "R3 does not replay")
    action, ask = f6._ask(inputs, key, meta, cam, scans, r3, r3_sha)
    proof = policy.trigger(station)
    missing = station.value.surface_enu is None
    routes = {tag: bool(action["review"] and (proof["reasons"] if "V" in tag else missing))
              for tag in TAGS}
    return dict(id=key, first=original, ask=ask, pose=action, eligibility=proof, routes=routes), meta, station


def _later(inputs, frozen, meta, wallet, verify):
    folder = inputs.second/frozen["id"]
    binding = f6._later(folder, meta, frozen["first"], frozen["pose"], wallet, False)
    later, station, packet = _station(folder, inputs.later, inputs.stereo2, wallet, True, verify)
    yaw = frozen["pose"]["yaw_enu"]
    c, s = math.cos(yaw), math.sin(yaw)
    rotation = np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])
    _need(np.linalg.norm(later["first_flu_to_enu"]-rotation) <= .005, "unverified second attitude")
    return station, dict(packet, **binding)


def _files(root):
    return [key for key in f6._keys(root, "*.json") if key != "settings"]


def _settings(root, lateral, keys, modes, receipt):
    path = root/"settings.json"
    config = f6._load(path)
    _need(_files(root) == keys and config["receipt"] == receipt
          and set(modes).issubset(config["modes"]), "incomplete prediction settings")
    if lateral is not None:
        captures = sorted(lateral.glob("*/side.json"))
        _need(lateral.name == "sensor" and [p.parent.name for p in captures] ==
              sorted(k+s for k in keys for s in ("-l", "-r")) and config["secondary_count"] == len(captures)
              and config["secondary_sha"] == ops._sha(b"".join(p.read_bytes() for p in captures)),
              "changed stereo roster")
    return f6._hash(path)


def _list(rows, side):
    stream = "".join(r[side]["receipt_sha"]+"  sensor/"+r["id"]+"/consensus.json\n" for r in rows if r[side])
    return ops._sha(stream.encode())


def _costs(packets):
    unique = {}
    for p in packets:
        for bill in p["bills"]:
            previous = unique.setdefault(bill["key"], bill)
            _need(all(previous[k] == bill[k] for k in ("job", "units", "elapsed_s", "digest")),
                  "inconsistent cached bill")
    return dict(ledger=sorted(unique), units=sum(b["units"] for b in unique.values()),
                seconds=sum(b["elapsed_s"] for b in unique.values()),
                calls=dict(Counter(b["kind"] for b in unique.values())),
                new_units=sum(b["units"] for b in unique.values() if b["kind"] == "new"))


def freeze(inputs, wallet, consensus_sha, second_sha, purchase_sha, verify):
    keys = f6._keys(inputs.first)
    _need(keys and inputs.first.name == inputs.second.name == "sensor" and
          inputs.first.resolve() != inputs.second.resolve() and _files(inputs.asks) == keys
          and all(re.fullmatch("[0-9a-f]{16}", key) for key in keys), "invalid original roster")
    settings = dict(r3=_settings(inputs.r3, None, keys, ("R3",), "detector.json"),
                    first=_settings(inputs.q2, inputs.stereo, keys, ("F4",), "consensus.json"))
    # First-only pass. No secondary predictions or supplementary observations
    # are available to the eligibility function, even in a fully paid archive.
    initial = [_initial(inputs, key, wallet, verify)[:2] for key in keys]
    rows = [item[0] for item in initial]
    requested = [r["id"] for r in rows if r["ask"]["trigger"]]
    _need(f6._keys(inputs.second) == requested, "second station roster differs from asks06")
    settings["second"] = _settings(inputs.later, inputs.stereo2, requested, ("F4", "F4N"), "consensus.json")
    for record, meta in initial:
        record["second"] = _later(inputs, record, meta, wallet, verify)[1] if record["ask"]["trigger"] else None
    _need(_list(rows, "first") == consensus_sha and _list(rows, "second") == second_sha, "Q2 stream changed")
    later = [r["second"] for r in rows if r["second"]]
    paid = _costs(later)
    owners = {b["key"] for r in rows if r["second"] for b in r["second"]["bills"]
              if b["job"] == wallet.prefix+r["id"]+"-"+b["window"][:-5]}
    previous = {b["key"] for r in rows if r["second"] for b in r["second"]["bills"]
                if b["job"] == "F6-"+consensus_sha+"-"+r["id"]+"-"+b["window"][:-5]}
    _need(previous == {b["key"] for p in later for b in p["bills"] if b["kind"] == "cached_f6"},
          "unattributed F6 cache")
    _need(owners == set(wallet.charges) and paid["new_units"] == sum(wallet.charges.values()),
          "unattributed F8 purchase")
    triggers = {tag: [r["id"] for r in rows if r["routes"][tag]] for tag in TAGS}
    triggers["union"] = [r["id"] for r in rows if any(r["routes"].values())]
    report = dict(N=len(keys), captured=len(later), totals={k: len(v) for k, v in triggers.items()},
                  trigger_sha={k: ops._digest(v) for k, v in triggers.items()}, archive_cost=paid)
    return dict(version=VERSION, code=CODE, opencv=cv2.__version__, settings=settings, cap=CAP,
                consensus_sha=consensus_sha, second_sha=second_sha, purchase_sha=purchase_sha,
                report=report, rows=rows)


def _branch(tag, frozen, first, alternate, prior):
    active = frozen["routes"][tag]
    verification = "V" in tag
    trigger_test = bool(frozen["eligibility"]["reasons"]) if verification else first.value.surface_enu is None
    _need(active == (trigger_test and frozen["ask"]["trigger"]), "branch isolation failed")
    initial = frozen["first"]["f4"]
    now = time.perf_counter()
    if verification:
        _need(policy.trigger(first) == frozen["eligibility"], "changed primary eligibility")
    if active:
        # Even if another branch consumed the packet, only an eligible
        # branch is allowed to inspect the secondary prediction.
        packet = frozen["second"]
        prediction = packet["f4n" if tag.endswith("N") else "f4"]
        candidate = replace(alternate, value=_estimate(prediction))
        used, reason, evidence = policy.select(first, candidate, verify=verification)
    else:
        prediction = packet = None
        used, reason, evidence = False, "not_requested" if trigger_test else "protected_initial", {}
    selector_ms = (time.perf_counter()-now)*1.e3
    if prior is not None:
        selector_ms = prior["selector_ms"]
        _need(0. <= selector_ms < math.inf, "invalid selector runtime")
    cost = _costs([frozen["first"], packet] if active else [frozen["first"]])
    trigger_ms = frozen["ask"]["ms"]+frozen["ask"]["r3_ms"] if trigger_test else 0.
    final = dict(prediction if used else initial)
    final.update(mode=tag, base="F4", second_look=active, use_second=used, decision=reason,
                 trigger=frozen["ask"]["why"], shift_m=packet["body_shift_m"] if active else 0.,
                 initial_detector=initial["detector"], initial_ledger_id=initial["ledger_id"],
                 initial_digest=initial["digest"], second_digest=prediction["digest"] if active else None,
                 second_ledger_id=prediction["ledger_id"] if active else None,
                 second_s=prediction["model_s"] if active else None, decision_ms=trigger_ms+selector_ms,
                 ms=initial["ms"]+trigger_ms+selector_ms+(prediction["ms"] if active else 0.),
                 load_ms=initial["load_ms"]+(prediction["load_ms"] if active else 0.),
                 model_s=cost["seconds"], model_cny=cost["units"]/1e7)
    return dict(requested=active, used=used, decision=reason, proof=evidence, final=final,
                selector_ms=selector_ms, trigger_ms=trigger_ms, cost=cost)


def _decision(inputs, wallet, work, frozen, pin, verify):
    key = frozen["id"]
    path = work/"decisions"/(key+".json")
    check, meta, first = _initial(inputs, key, wallet, False)
    _need(check == {k: v for k, v in frozen.items() if k != "second"}, "primary changed after freeze")
    alternate = None
    if any(frozen["routes"].values()):
        alternate, evidence = _later(inputs, frozen, meta, wallet, False)
        _need(evidence == frozen["second"], "second packet changed after freeze")
    previous = f6._load(path)["branches"] if path.exists() or verify else {}
    branches = {tag: _branch(tag, frozen, first, alternate, previous.get(tag)) for tag in TAGS}
    item = dict(id=key, manifest_sha=pin, branches=branches)
    ops._put(path, item, verify)
    return item


def _summary(rows, records, pin):
    result = dict(manifest_sha=pin, stream_sha=ops._digest(records), N=len(records), branches={})
    for tag in TAGS+("union",):
        requested = [(any(r["routes"].values()) if tag == "union" else r["routes"][tag]) for r in rows]
        packets = [r["second"] for i, r in enumerate(rows) if requested[i]]
        info = dict(requested=sum(requested), second_cost=_costs(packets),
                    total_cost=_costs([r["first"] for r in rows]+packets))
        if tag != "union":
            detail = [record["branches"][tag] for record in records]
            info.update(outcomes=dict(Counter(d["decision"] for d in detail)), used=sum(d["used"] for d in detail))
        result["branches"][tag] = info
    return result


def run(inputs, work, *, consensus_sha, second_sha, purchase_sha, wallet=None, manifest_sha=None,
        limit=None, execute=False, verify=False):
    _need(limit in (None, 8) and not (execute and verify) and bool(execute or verify) == bool(manifest_sha),
          "select preparation or a pinned replay")
    path = work/"manifest.json"
    if execute or verify:
        _need(path.is_file() and f6._hash(path) == manifest_sha, "expected pinned F8 manifest")
    cv2.setNumThreads(1)
    ledger = Ledger(wallet or grounding.LOG, purchase_sha)
    plan = freeze(inputs, ledger, consensus_sha, second_sha, purchase_sha, verify)
    ops._put(path, plan, verify=execute or verify)
    pin = f6._hash(path)
    report = plan["report"]
    rows = plan["rows"][:limit]
    preview = dict(manifest_sha=pin, N=report["N"], captured=report["captured"], selected=len(rows),
                   totals=report["totals"], trigger_sha=report["trigger_sha"],
                   paid=report["archive_cost"]["calls"], new_units=report["archive_cost"]["new_units"])
    print(json.dumps(preview, sort_keys=True), flush=True)
    if not execute and not verify:
        return preview
    _need(manifest_sha == pin, "different frozen input")
    records = [_decision(inputs, ledger, work, row, pin, verify) for row in rows]
    result = _summary(rows, records, pin)
    ops._put(work/("pilot.json" if limit else "summary.json"), result, verify)
    print(json.dumps(dict(N=len(records), stream_sha=result["stream_sha"],
                          used={tag: result["branches"][tag]["used"] for tag in TAGS})), flush=True)
    return result


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    for name in (*Inputs.__annotations__, "work"):
        cli.add_argument(name, type=Path)
    for option in ("consensus-sha", "second-sha", "purchase-sha"):
        cli.add_argument("--"+option, required=True)
    cli.add_argument("--wallet", type=Path)
    cli.add_argument("--manifest-sha")
    cli.add_argument("--limit", type=int, choices=(8,))
    action = cli.add_mutually_exclusive_group(required=True)
    for name in ("prepare", "execute", "verify"):
        action.add_argument("--"+name, action="store_true")
    args = vars(cli.parse_args())
    args.pop("prepare")
    inputs = Inputs(**{key: args.pop(key) for key in Inputs.__annotations__})
    run(inputs, **args)


if __name__ == "__main__":
    main()
