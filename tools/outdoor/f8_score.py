"""Evaluation only. Frozen decisions retain the first opportunities, including missed targets."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path

import numpy as np

from navigation_core.storage import write_json
from . import f6_score as previous, judge, range_analysis
from .sensors import read_observation, stereo_observations


TAGS = ("F8", "F8V", "F8N", "F8VN")


def _need(test, reason):
    if not test:
        raise ValueError(reason)


def _side_log(root, keys):
    expected = {key+s for key in keys for s in ("-l", "-r")}
    done, seconds = set(), Counter()
    for line in (root/"capture.jsonl").read_bytes().splitlines():
        row = json.loads(line)
        name = row["name"]
        _need(name in expected and name not in done and 0 <= row["elapsed_s"] < math.inf,
              "invalid stereo recording log")
        seconds[name[:-2]] += row["elapsed_s"]
        if not row["ok"]:
            continue
        for file in ("image.png", "side.json"):
            path = "sensor/"+name+"/"+file
            _need(row["hashes"][path] == previous._sha(root/path), "changed side image or pose")
        done.add(name)
    _need(done == expected, "missing side capture")
    return seconds


def _observed(root, lateral, key, packet, hashes, query):
    truth, mask = previous._reference(root, key, packet, hashes)
    folder = root/"sensor"/key
    camera, scans = read_observation(folder)
    _need(np.linalg.norm(np.asarray(truth["axes_enu"])-camera.optical_to_enu) <= .01
          and previous._sha(folder/"consensus.json") == packet["receipt_sha"], "different calibrated station")
    receipt = judge.read(folder/"consensus.json")
    _need(receipt["query"] == query == judge.read(folder/"sensor.json")["query"],
          "different task description")
    _need(len(packet["bills"]) == len(receipt["components"]) == 6, "incomplete Q2 archive")
    for bill, component in zip(packet["bills"], receipt["components"]):
        window = component["path"]
        raw = judge.read(folder/window)
        _need(bill["window"] == window and bill["receipt_sha"] == component["sha256"] == previous._sha(folder/window)
              and bill["digest"] == component["digest"] == raw["digest"]
              and bill["key"] == component["ledger_id"] == raw["ledger_id"]
              and bill["units"] == round(raw["cost_cny"]*1.e7)
              and bill["elapsed_s"] == raw["elapsed_s"], "receipt or charge changed")
    _, sides = stereo_observations(folder, camera, lateral/"sensor")
    if "f4n" in packet:
        _need(packet["depth_sha"] == hashes[key]["sensor/"+key+"/depth.npz"] ==
              previous._sha(folder/"depth.npz"), "native depth changed")
    for name in ("f4", "f4n"):
        if name not in packet:
            continue
        value = packet[name]
        point = value["surface_enu"]
        _need(value["id"] == key and value["mode"] == name.upper() and value["box"] == receipt["box"]
              and value["digest"] == receipt["digest"] and value["ledger_id"] == receipt["ledger_id"]
              and value["model_cny"] == receipt["cost_cny"] and value["model_s"] == receipt["elapsed_s"]
              and value["stamp_ns"] == camera.stamp_ns and value["eye"] == camera.origin.tolist()
              and value["side_inputs"] == sides and len(sides) == 2 and value["camera"] == packet["channel"]
              and (point is None) == (value["range_m"] is None), "unpaired single-station measurement")
        if point is not None:
            _need(value["box"] and math.isclose(math.dist(point, camera.origin), value["range_m"], abs_tol=1.e-7),
                  "invalid range at selected station")
            if value["source"] == "lidar":
                _need(scans and 0 <= camera.stamp_ns-scans[-1].stamp_ns <= 200_000_000
                      and np.any(np.all(scans[-1].points_enu == np.asarray(point), axis=1)),
                      "unobserved original return")
    return truth, mask


def _account(packets):
    unique = {}
    for packet in packets:
        for b in packet["bills"]:
            old = unique.setdefault(b["key"], b)
            _need(all(old[k] == b[k] for k in ("digest", "job", "units", "elapsed_s"))
                  and b["units"] > 0 and 0 <= b["elapsed_s"] < math.inf, "conflicting model costs")
    _need(len({b["digest"] for b in unique.values()}) == len(unique), "duplicate digest billed twice")
    return dict(ledger=sorted(unique), units=sum(b["units"] for b in unique.values()),
                seconds=sum(b["elapsed_s"] for b in unique.values()),
                calls=dict(Counter(b["kind"] for b in unique.values())),
                new_units=sum(b["units"] for b in unique.values() if b["kind"] == "new"))


def _validate_manifest(doc, summary, decisions, manifest_sha, stream_sha):
    rows = doc["rows"]
    _need(previous._digest(decisions) == stream_sha and
          all(r["manifest_sha"] == manifest_sha and set(r["branches"]) == set(TAGS) for r in decisions)
          and [r["id"] for r in decisions] == [r["id"] for r in rows], "changed decision stream")
    later = [r["second"] for r in rows if r["second"]]
    archive = _account(later)
    _need(doc["cap"] == 16_000_000 and archive["new_units"] <= doc["cap"], "invalid purchase envelope")
    for record in rows:
        _need((record["second"] is not None) == record["ask"]["trigger"] == record["pose"]["review"],
              "unrequested or missing station")
        if not record["second"]:
            continue
        for bill in record["second"]["bills"]:
            kind = ("new" if bill["job"].startswith("F8-") else "cached_f6" if bill["job"].startswith("F6-")
                    else "original_q0" if bill["window"] == "detector.json" else "cached_other")
            _need(kind == bill["kind"], "changed receipt attribution")
    aggregate = dict(N=len(rows), manifest_sha=manifest_sha, stream_sha=stream_sha, branches={})
    totals, triggers = {}, {}
    for tag in TAGS+("union",):
        picked = [r for r in rows if (any(r["routes"].values()) if tag == "union" else r["routes"][tag])]
        packets = [r["second"] for r in picked]
        totals[tag], triggers[tag] = len(picked), previous._digest([r["id"] for r in picked])
        info = dict(requested=len(picked), second_cost=_account(packets),
                    total_cost=_account([r["first"] for r in rows]+packets))
        if tag != "union":
            entries = [r["branches"][tag] for r in decisions]
            info.update(outcomes=dict(Counter(e["decision"] for e in entries)), used=sum(e["used"] for e in entries))
        aggregate["branches"][tag] = info
    report = dict(N=len(rows), captured=len(later), totals=totals, trigger_sha=triggers, archive_cost=archive)
    _need(previous._digest(summary) == previous._digest(aggregate) and
          previous._digest(doc["report"]) == previous._digest(report), "changed cost or trigger report")


def _confirm(tag, row, branch):
    original = row["first"]["f4"]
    screen = bool(row["eligibility"]["reasons"]) if "V" in tag else original["surface_enu"] is None
    requested = bool(screen and row["ask"]["trigger"])
    used = branch["used"]
    _need(type(used) is bool and type(branch["requested"]) is bool and
          branch["requested"] == row["routes"][tag] == requested and (not used or requested),
          "branch attempted an unrequested station")
    packet = row["second"] if requested else None
    second = packet["f4n" if tag.endswith("N") else "f4"] if packet else None
    proof = branch["proof"]
    if used:
        _need(second["surface_enu"] is not None and second["box"] and
              (original["surface_enu"] is None or ("V" in tag and not row["eligibility"]["protected"]
                                                    and second["source"] == "lidar")),
              "invalid replacement of a protected point")
        if original["box"] is None:
            _need(branch["decision"] == "no_first_box_crosschecked" and proof["first_dual"]
                  and proof["prior"]["supported"], "unsupported association without a first detection")
    if requested and second["surface_enu"] is not None:
        _need(proof.get("origin") == row["eligibility"], "receipt selector evidence differs from trigger")
    trigger_ms = row["ask"]["ms"]+row["ask"]["r3_ms"] if screen else 0.
    ms = branch["selector_ms"]
    cost = _account([row["first"], packet] if packet else [row["first"]])
    _need(branch["trigger_ms"] == trigger_ms and 0. <= ms < math.inf and cost == branch["cost"],
          "branch timing or costs changed")
    expected = dict(second if used else original)
    expected.update(mode=tag, base="F4", second_look=requested, use_second=used, decision=branch["decision"],
                    trigger=row["ask"]["why"], shift_m=packet["body_shift_m"] if packet else 0.,
                    initial_detector=original["detector"], initial_ledger_id=original["ledger_id"],
                    initial_digest=original["digest"], second_digest=second["digest"] if second else None,
                    second_ledger_id=second["ledger_id"] if second else None,
                    second_s=second["model_s"] if second else None, decision_ms=trigger_ms+ms,
                    ms=original["ms"]+trigger_ms+ms+(second["ms"] if second else 0.),
                    load_ms=original["load_ms"]+(second["load_ms"] if second else 0.),
                    model_s=cost["seconds"], model_cny=cost["units"]/1.e7)
    _need(previous._digest(branch["final"]) == previous._digest(expected), "selected station or metadata changed")


def _point_hit(measurement, reference, mask):
    if measurement["surface_enu"] is None:
        return None
    delta = np.asarray(measurement["surface_enu"])-reference["camera_enu"]
    x, y, z = np.asarray(reference["axes_enu"]).T@delta
    if z <= 0:
        return False
    u, v = np.rint([255.5+256*x/z, 255.5+256*y/z]).astype(int)
    return bool(0 <= u < 512 and 0 <= v < 512 and mask[max(0, v-2):v+3, max(0, u-2):u+3].any())


def _score(item, row, branch, initial, original, later, elapsed):
    used, requested = branch["used"], branch["requested"]
    packet = row["second"] if requested else None
    selected = later if used else original
    chosen = branch["final"]
    raw = judge.score(item, *selected, chosen, initial)
    first = original[0]
    second = later[0] if packet else None
    shift = delta = timeline = None
    before = [s["stamp_ns"] for s in row["first"]["f4"]["side_inputs"]]
    after = []
    if packet:
        after = [s["stamp_ns"] for s in packet["f4"]["side_inputs"]]
        timeline = "after_stereo" if packet["stamp_ns"] > max(before) else "before_or_during_stereo"
        if first.get("actual_actor") is not None and second.get("actual_actor") is not None:
            shift = math.dist(first["actual_actor"], second["actual_actor"])
        if first.get("surface_m") is not None and second.get("surface_m") is not None:
            delta = second["surface_m"]-first["surface_m"]
    cost = _account([packet] if packet else [])
    raw.update(initial_matched=initial["matched"], initial_valid=initial["valid"], initial_hit05=initial["hit05"],
               requested_second=requested, used_second=used, use_second=used, decision=branch["decision"],
               trigger=row["ask"]["why"], trigger_ms=branch["trigger_ms"], selector_ms=branch["selector_ms"],
               first_ns=row["first"]["stamp_ns"], second_ns=packet["stamp_ns"] if packet else None,
               side_ns=before, second_side_ns=after, timeline=timeline, actor_displacement_m=shift,
               reference_delta_m=delta, second_reference_m=second.get("surface_m") if second else None,
               secondary_class=judge.classification(second) if second else None, second_ledger_id=cost["ledger"],
               acquisition_s=elapsed[2]+elapsed[3] if packet else 0., first_acquisition_s=elapsed[0]+elapsed[1],
               second_central_s=elapsed[2] if packet else 0., second_side_s=elapsed[3] if packet else 0.,
               eye_shift_m=packet["eye_shift_m"] if packet else 0., second_independent_s=cost["seconds"],
               second_independent_cny=cost["units"]/1.e7, second_new_cny=cost["new_units"]/1.e7,
               second_q0_s=packet["bills"][0]["elapsed_s"] if packet else 0.,
               second_q0_cny=packet["bills"][0]["units"]/1.e7 if packet else 0.,
               point_on_mask_2px=_point_hit(chosen, *selected))
    strict = dict(raw)
    if used:
        why = None
        if judge.classification(second) != "observable":
            why = "second_not_observable"
        elif shift is None or not shift <= .05:
            why = "actor_unverified_or_moved"
        if why:
            strict.update(matched=False, valid=False, hit05=False, failure=why)
            for name in ("signed_m", "ae_m", "direction_deg", "visible_xyz_m",
                         "surface_to_anchor_m", "center_to_anchor_m"):
                strict.pop(name, None)
    return strict, raw


def _pairs(current, baseline):
    changes = previous._paired(current)
    observables = [r for r in current if r["class"] == "observable"]
    common = [(b, a) for b, a in zip(baseline, current)
              if b["class"] == "observable" and b["valid"] and a["valid"]]
    changes["false_positive_switches"] = sum(r["used_second"] and r["returned"] and not r["matched"]
                                              for r in current)
    changes["new_half_metre_hits"] = sum(r["used_second"] and r["hit05"] and not r["initial_hit05"]
                                         for r in observables)
    changes["switched_valid_off_mask"] = sum(r["used_second"] and r["valid"] and not r["point_on_mask_2px"]
                                               for r in observables)
    changes["both_valid"] = dict(N=len(common), improved=sum(a["ae_m"] < b["ae_m"] for b, a in common),
                                 worse=sum(a["ae_m"] > b["ae_m"] for b, a in common),
                                 mae_delta_m=float(np.mean([a["ae_m"]-b["ae_m"] for b, a in common]))
                                 if common else None)
    for name in ("first_acquisition_s", "second_side_s", "second_central_s", "selector_ms", "second_new_cny"):
        changes[name] = sum(r[name] for r in current)
    return changes


def evaluate(first, second, stereo, stereo2, work, out, *, manifest_sha, stream_sha):
    doc = judge.read(work/"manifest.json")
    summary = judge.read(work/"summary.json")
    original = judge.read(first/"plan.json")
    original_sha = previous._sha(first/"plan.json")
    _need(original and all(judge.FROZEN.get(item["group"]) == original_sha for item in original)
          and previous._sha(work/"manifest.json") == manifest_sha, "unfrozen initial plan or manifest")
    keys = sorted(r["id"] for r in original)
    _need(len(keys) == len(set(keys)) and keys == [r["id"] for r in doc["rows"]]
          and sorted(p.stem for p in (work/"decisions").glob("*.json")) == keys, "incomplete denominator")
    records = [judge.read(work/"decisions"/(key+".json")) for key in keys]
    _validate_manifest(doc, summary, records, manifest_sha, stream_sha)
    frozen = {r["id"]: r for r in doc["rows"]}
    decisions = {r["id"]: r["branches"] for r in records}
    later_plan = judge.read(second/"plan.json")
    lookup = {item["id"]: item for item in later_plan}
    taken = {r["id"] for r in doc["rows"] if r["ask"]["trigger"]}
    _need(len(lookup) == len(later_plan) and set(lookup) == taken, "different itinerary")
    primary, central = previous._captures(first, set(keys))
    later, follow = previous._captures(second, taken)
    _need(set(primary) == set(keys) and set(later) == taken, "incomplete central captures")
    side, side2 = _side_log(stereo, keys), _side_log(stereo2, taken)
    strict, compatible, baseline = [], [], []
    for item in original:
        key = item["id"]
        row = frozen[key]
        _need(item["channel"] == row["first"]["channel"], "incorrect primary camera")
        before = _observed(first, stereo, key, row["first"], primary, item["query"])
        after = None
        if key in taken:
            leg = lookup[key]
            _need(all(item[k] == leg[k] for k in ("actor", "anchor", "object", "query", "condition", "group"))
                  and leg["channel"] == row["second"]["channel"], "different object or second camera")
            e, n, u = row["pose"]["body_enu"]
            yaw = math.remainder(math.pi/2-row["pose"]["yaw_enu"], 2*math.pi)
            _need(math.dist(leg["ned"], [n, e, -u]) < 1.e-7 and
                  abs(math.remainder(leg["yaw"]-yaw, 2*math.pi)) < 1.e-7, "wrong requested fixture")
            after = _observed(second, stereo2, key, row["second"], later, item["query"])
        base = judge.score(item, *before, row["first"]["f4"])
        base["point_on_mask_2px"] = _point_hit(row["first"]["f4"], *before)
        baseline.append(base)
        for tag in TAGS:
            entry = decisions[key][tag]
            _confirm(tag, row, entry)
            current, prior = _score(item, row, entry, base, before, after,
                                    (central[key], side[key], follow[key], side2[key]))
            strict.append(current)
            compatible.append(prior)
    _, members = range_analysis.cohort(first)
    range_analysis.check_rows(baseline, members, "F4")
    metrics, reference, pairs = dict(F4=range_analysis.describe(baseline)), {}, {}
    for tag in TAGS:
        rows = range_analysis.check_rows(strict, members, tag)
        metrics[tag] = range_analysis.describe(rows)
        reference[tag] = range_analysis.describe(range_analysis.check_rows(compatible, members, tag))
        pairs[tag] = _pairs(rows, baseline)
    paid = doc["report"]["archive_cost"]
    union_keys = [key for key in keys if any(frozen[key]["routes"].values())]
    hashes = {label: previous._sha(path/"capture.jsonl") for label, path in
              (("first", first), ("second", second), ("stereo", stereo), ("stereo2", stereo2))}
    results = dict(plan_sha256=original_sha, secondary_plan_sha256=previous._sha(second/"plan.json"),
                   captures=hashes, manifest_sha=manifest_sha, stream_sha=stream_sha, N=len(original),
                   categories=Counter(r["class"] for r in baseline), modes=metrics, compatible=reference,
                   paired=pairs, trigger_sha=doc["report"]["trigger_sha"], archive_model=paid,
                   branch_model=summary["branches"], actual_increment_cny=paid["new_units"]/1.e7,
                   archive_capture_s=dict(first=sum(central.values()), first_sides=sum(side.values()),
                                          second=sum(follow.values()), second_sides=sum(side2.values())),
                   requested_union_s=sum(follow[k]+side2[k] for k in union_keys))
    out.mkdir(exist_ok=True, parents=True)
    for name, data in (("rows", strict), ("compatible_rows", compatible), ("baseline_rows", baseline),
                       ("summary", results)):
        path = out/(name+".json")
        if path.exists():
            _need(judge.read(path) == data, "different previously archived scores")
        else:
            write_json(path, data)
    print(json.dumps({k: {m: v[m] for m in ("N", "matched", "M", "hit05", "wrong_outputs", "absent_returns")}
                      for k, v in metrics.items()}, sort_keys=True))
    return results


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    for name in ("first", "second", "stereo", "stereo2", "work", "out"):
        cli.add_argument(name, type=Path)
    cli.add_argument("--manifest-sha", required=True)
    cli.add_argument("--stream-sha", required=True)
    evaluate(**vars(cli.parse_args()))
