"""F6 evaluation only. Score pinned completed decisions, never select a view or a box."""
import argparse
from collections import Counter
from hashlib import sha256
import json
import math
from pathlib import Path

import numpy as np

from navigation_core.storage import write_json
from . import judge
from .sensors import read_observation


TAGS = ("Q2", "Q6")


def _sha(path):
    return sha256(path.read_bytes()).hexdigest()


def _digest(data):
    return sha256(json.dumps(data, sort_keys=True, allow_nan=False, separators=(",", ":")).encode()).hexdigest()


def _captures(root, expected):
    entries, elapsed = {}, Counter()
    for line in (root/"capture.jsonl").read_bytes().splitlines():
        row = json.loads(line)
        key = row["id"]
        if key not in expected or key in entries or not 0 <= row["elapsed_s"] < math.inf:
            raise ValueError("invalid capture roster or timing")
        elapsed[key] += row["elapsed_s"]
        if not row["stored"]:
            continue
        for area, names in (("sensor", ("image.png", "rgb.jpg", "sensor.json", "lidar.npz")),
                            ("evaluation", ("reference.json", "mask.png"))):
            for name in names:
                relative = area+"/"+key+"/"+name
                if row["hashes"].get(relative) != _sha(root/relative):
                    raise ValueError("capture evidence changed")
        entries[key] = row["hashes"]
    return entries, elapsed


def _reference(root, key, packet, hashes):
    actual = hashes[key]
    for name, field in (("image.png", "image_sha"), ("rgb.jpg", "jpg_sha"),
                        ("sensor.json", "meta_sha"), ("lidar.npz", "lidar_sha")):
        if packet[field] != actual["sensor/"+key+"/"+name]:
            raise ValueError("decision refers to different measured exposure")
    truth, mask = judge.reference(root/"evaluation"/key)
    if (not truth or truth["frame_stamps"][0] != packet["stamp_ns"] or
            not math.dist(truth["camera_enu"], packet["eye"]) <= .01):
        raise ValueError("reference not co-located or simultaneous with its observation")
    return truth, mask


def _confirm(key, tag, decision, frozen, second):
    """Check branch isolation and the exact measured hit independently of the selector."""
    route = frozen["routes"][tag]
    entry = decision["branches"][tag]
    first, final = entry["baseline"], entry["final"]
    needed = first["surface_enu"] is None and frozen["ask"]["trigger"]
    packet = decision["packet"] if needed else None
    if (entry["requested"] != needed or route["trigger"] != needed or final["second_look"] != needed
            or entry["packet_sha"] != (_digest(packet) if packet else None)
            or entry["used"] != final["use_second"] or final["mode"] != "F6"+tag
            or first["mode"] != "F4" or first["id"] != key or final["id"] != key
            or first["stamp_ns"] != frozen["first"]["stamp_ns"]
            or first["eye"] != frozen["first"]["eye"]):
        raise ValueError("changed branch trigger or identity")
    if not entry["used"]:
        for field in ("surface_enu", "center_enu", "range_m", "box", "eye", "stamp_ns", "camera", "digest",
                      "detector", "ledger_id", "source", "reason", "confidence", "support"):
            if final[field] != first[field]:
                raise ValueError("baseline altered without a recovery")
        return
    if not needed or not packet or not packet["receipt"] or not frozen["second"]:
        raise ValueError("unauthorized reobservation")
    rec, evidence = packet["receipt"], entry["evidence"]
    cam, scans = read_observation(second/"sensor"/key)
    index = evidence["selected_row"]
    if (not scans or cam.stamp_ns != frozen["second"]["stamp_ns"] or final["stamp_ns"] != cam.stamp_ns
            or final["eye"] != cam.origin.tolist() or final["camera"] != frozen["second"]["channel"]
            or final["digest"] != rec["digest"] or final["box"] != rec["box"] or final["ledger_id"] != rec["ledger_id"]
            or evidence["views"] != len(set(packet["support"])) or not 1 <= evidence["views"] <= 6
            or evidence["scan_ns"] != scans[-1].stamp_ns or not 0 <= cam.stamp_ns-scans[-1].stamp_ns <= 200_000_000
            or type(index) is not int or not 0 <= index < len(scans[-1].points_enu)
            or scans[-1].points_enu[index].tolist() != final["surface_enu"]
            or not math.isclose(math.dist(cam.origin, final["surface_enu"]), final["range_m"], abs_tol=1e-7)):
        raise ValueError("unsubstantiated replacement")


def _score(item, tag, frozen, decision, primary, secondary, seconds):
    entry = decision["branches"][tag]
    first, chosen = entry["baseline"], entry["final"]
    initial = judge.score(item, *primary, dict(first, mode="F4"+tag))
    later = secondary if entry["used"] else primary
    observed = judge.score(item, *later, chosen, initial)
    old = primary[0]
    new = secondary[0] if entry["requested"] and secondary else None
    movement, delta, timeline = None, None, None
    if new:
        if old.get("actual_actor") is not None and new.get("actual_actor") is not None:
            movement = math.dist(old["actual_actor"], new["actual_actor"])
        if old.get("surface_m") is not None and new.get("surface_m") is not None:
            delta = new["surface_m"]-old["surface_m"]
        side_times = frozen["routes"][tag]["side_ns"]
        timeline = ("after_stereo" if side_times and frozen["second"]["stamp_ns"] > max(side_times)
                    else "before_or_during_stereo" if side_times else "no_side_packets")
    packet = decision["packet"] if entry["requested"] else None
    observed.update(initial_matched=initial["matched"], initial_valid=initial["valid"],
                    initial_hit05=initial["hit05"], decision=entry["decision"], decision_ms=chosen["decision_ms"],
                    used_second=entry["used"], requested_second=entry["requested"], trigger_ms=entry["trigger_ms"],
                    secondary_class=judge.classification(new) if new else None, timeline=timeline,
                    second_reference_m=new.get("surface_m") if new else None, reference_delta_m=delta,
                    actor_displacement_m=movement, acquisition_s=seconds if entry["requested"] else 0.,
                    second_independent_s=packet["independent_s"] if packet else 0.,
                    second_independent_cny=packet["independent_units"]/1e7 if packet else 0.,
                    second_q0_s=packet["original_q0_s"] if packet else 0.,
                    second_q0_cny=packet["original_q0_units"]/1e7 if packet else 0.,
                    second_ledger_id=packet["ledger"] if packet else [],
                    first_ns=frozen["first"]["stamp_ns"], side_ns=frozen["routes"][tag]["side_ns"],
                    second_ns=frozen["second"]["stamp_ns"] if new else None,
                    eye_shift_m=frozen["second"]["eye_shift_m"] if new else 0.)
    strict = dict(observed)
    if entry["used"]:
        why = None
        if judge.classification(new) != "observable":
            why = "second_not_observable"
        elif movement is None or not movement <= .05:
            why = "actor_unverified_or_moved"
        if why:
            strict.update(matched=False, valid=False, hit05=False, failure=why)
            for name in ("signed_m", "ae_m", "direction_deg", "visible_xyz_m",
                         "surface_to_anchor_m", "center_to_anchor_m"):
                strict.pop(name, None)
    return initial, strict, observed


def _paired(rows):
    pop = [r for r in rows if r["class"] == "observable"]
    absent = [r for r in rows if r["class"] == "absent"]
    stats = {}
    for field in ("matched", "valid", "hit05"):
        up = sum(r[field] and not r["initial_"+field] for r in pop)
        down = sum(r["initial_"+field] and not r[field] for r in pop)
        stats[field] = dict(gained=up, lost=down, net=up-down)
    deltas = [r["reference_delta_m"] for r in rows if r["reference_delta_m"] is not None]
    stats.update(requested=sum(r["requested_second"] for r in rows),
                 used=sum(r["used_second"] for r in rows),
                 original_absent_returns=sum(r["returned"] for r in absent),
                 absent_then_observable=sum(r["secondary_class"] == "observable" for r in absent),
                 absent_switched=sum(r["used_second"] for r in absent),
                 wrong_new_outputs=sum(r["used_second"] and not r["matched"] for r in pop),
                 reasons=Counter(r["decision"] for r in rows), timelines=Counter(r["timeline"] for r in rows if r["timeline"]),
                 pair_reference_n=len(deltas),
                 pair_reference_abs_m=float(np.mean(np.abs(deltas))) if deltas else None,
                 pair_reference_signed_m=float(np.mean(deltas)) if deltas else None)
    for name in ("acquisition_s", "shift_m", "eye_shift_m", "trigger_ms", "second_q0_s", "second_q0_cny",
                 "second_independent_s", "second_independent_cny", "model_s", "model_cny"):
        stats[name] = sum(r[name] or 0. for r in rows)
    return stats


def _check_summary(doc, decisions, summary, manifest_sha, stream_sha):
    """The production summary itself is outside the pinned decision stream."""
    packets, billed, held = [], 0, 0
    charged = set()
    for record in decisions:
        packet = record["packet"]
        if not packet:
            continue
        packets.append(packet)
        prefix = "F6-"+doc["consensus_sha"]+"-"+record["id"]+"-"
        paid, pending = 0, 0
        for step in packet["attempts"]:
            bill = step.get("bill")
            if not bill or bill["job"] != prefix+step["name"]:
                continue
            if bill["ledger_id"] in charged or bill["units"] <= 0:
                raise ValueError("duplicate or invalid supplementary charge")
            charged.add(bill["ledger_id"])
            if bill["status"] == "billed":
                paid += bill["units"]
            elif bill["status"] in ("reserved", "unknown") and bill["units"] == doc["reservation"]:
                pending += bill["units"]
            else:
                raise ValueError("invalid wallet status")
        if (paid, pending) != (packet["new_units"], packet["pending_units"]):
            raise ValueError("inconsistent per-station charge")
        billed += paid
        held += pending
    expected = dict(N=len(decisions), manifest_sha=manifest_sha, stream_sha=stream_sha,
                    union_packets=len(packets), billed_units=billed, pending_units=held,
                    attempts=dict(Counter(a["state"] for p in packets for a in p["attempts"])),
                    outcomes={tag: dict(Counter(r["branches"][tag]["decision"] for r in decisions))
                              for tag in TAGS})
    if billed+held > doc["cap"] or _digest(summary) != _digest(expected):
        raise ValueError("F6 cost or outcome summary differs from pinned evidence")


def evaluate(first, second, work, out, *, manifest_sha, stream_sha):
    doc = judge.read(work/"manifest.json")
    summary = judge.read(work/"summary.json")
    plan = judge.read(first/"plan.json")
    plan_sha = _sha(first/"plan.json")
    if (not plan or any(judge.FROZEN.get(r["group"]) != plan_sha for r in plan)
            or _sha(work/"manifest.json") != manifest_sha or summary["manifest_sha"] != manifest_sha
            or summary["stream_sha"] != stream_sha or len(plan) != summary["N"]):
        raise ValueError("expected a complete, frozen and independently replayed cohort")
    keys = sorted(r["id"] for r in plan)
    if len(set(keys)) != len(keys) or keys != [r["id"] for r in doc["rows"]]:
        raise ValueError("different initial denominator")
    frozen = {row["id"]: row for row in doc["rows"]}
    decisions = [judge.read(work/"decisions"/(key+".json")) for key in keys]
    if (_digest(decisions) != stream_sha or [r["id"] for r in decisions] != keys
            or any(r["manifest_sha"] != manifest_sha for r in decisions)):
        raise ValueError("changed production decision stream")
    _check_summary(doc, decisions, summary, manifest_sha, stream_sha)
    records = {r["id"]: r for r in decisions}
    later_plan = judge.read(second/"plan.json")
    lookup = {r["id"]: r for r in later_plan}
    if len(lookup) != len(later_plan) or set(lookup) != {k for k in keys if frozen[k]["ask"]["trigger"]}:
        raise ValueError("changed reobservation itinerary")
    primary, _ = _captures(first, set(keys))
    later, times = _captures(second, set(lookup))
    if set(primary) != set(keys) or set(later) != {k for k in keys if frozen[k]["second"]}:
        raise ValueError("captured exposure missing")
    strict, compatible, initial = [], [], []
    for item in plan:
        key = item["id"]
        source, record = frozen[key], records[key]
        if key in lookup and any(lookup[key][k] != item[k] for k in
                                 ("actor", "anchor", "object", "query", "condition", "group")):
            raise ValueError("different instance or query")
        if item["channel"] != source["first"]["channel"] or (key in later and
                lookup[key]["channel"] != source["second"]["channel"]):
            raise ValueError("mismatched camera")
        before = _reference(first, key, source["first"], primary)
        after = _reference(second, key, source["second"], later) if key in later else None
        for tag in TAGS:
            _confirm(key, tag, record, source, second)
            old, new, raw = _score(item, tag, source, record, before, after, times[key])
            initial.append(old)
            strict.append(new)
            compatible.append(raw)
    modes, standard, pair = {}, {}, {}
    for tag in TAGS:
        current = [r for r in strict if r["mode"] == "F6"+tag]
        modes["F4"+tag] = judge.metrics([r for r in initial if r["mode"] == "F4"+tag])
        modes["F6"+tag] = judge.metrics(current)
        standard["F6"+tag] = judge.metrics([r for r in compatible if r["mode"] == "F6"+tag])
        pair[tag] = _paired(current)
    results = dict(plan_sha256=plan_sha, secondary_plan_sha256=_sha(second/"plan.json"),
                   original_capture_sha=_sha(first/"capture.jsonl"), second_capture_sha=_sha(second/"capture.jsonl"),
                   trigger_sha=doc["report"]["trigger_sha"], manifest_sha=manifest_sha, stream_sha=stream_sha,
                   N=len(plan), categories=Counter(r["class"] for r in strict if r["mode"] == "F6Q2"),
                   modes=modes, compatible=standard, paired=pair, union_billed_units=summary["billed_units"],
                   union_pending_units=summary["pending_units"], full_archive_s=sum(times.values()),
                   requested_union_s=sum(times[k] for k in keys if any(
                       branch["requested"] for branch in records[k]["branches"].values())))
    out.mkdir(parents=True, exist_ok=True)
    for name, value in (("rows", strict), ("baseline_rows", initial), ("compatible_rows", compatible),
                        ("summary", results)):
        path = out/(name+".json")
        if path.exists():
            if judge.read(path) != value:
                raise ValueError("different previous F6 score")
        else:
            write_json(path, value)
    print(json.dumps(results, sort_keys=True))
    return results


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    for name in ("first", "second", "work", "out"):
        p.add_argument(name, type=Path)
    p.add_argument("--manifest-sha", required=True)
    p.add_argument("--stream-sha", required=True)
    evaluate(**vars(p.parse_args()))
