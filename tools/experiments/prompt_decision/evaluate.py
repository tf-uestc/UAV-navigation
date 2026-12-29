"""Score only sealed single-viewpoint proposals. Never import this file into prompts or navigation."""
from collections import defaultdict
import json
import math

import numpy as np

from benchmarks.uav_on.dataset import distance_to_goal, read_tasks
from navigation_core.geometry.projection import project
from navigation_core.perception.prompt_decision import unpack, resolve, validate
from .common import ARMS, csv_rows, digest, folder, paths, read, save, state, table, units


def legacy_reply(raw):
    try:
        z = json.loads(raw)
        if isinstance(z, list) and len(z) == 1:
            z = z[0]
        return z if isinstance(z, dict) else {}
    except (ValueError, TypeError):
        return {}


def records(root, f, phase, key, arm, ids):
    if arm == "A4":
        batch = [read(p) for p in sorted(f.glob("cloud-*.json"))]
        meta = read(root/"audit/metadata.json")[key]
        if [digest(x) for x in batch] != meta["receipt_hashes"]:
            raise ValueError("historical receipt changed")
        for x in batch:
            x.update(obj=legacy_reply(x["reply"]), fault=x.get("invalid"), charge=units(x["usage"]))
        return batch
    batch = [read(p) for p in sorted((root/"receipts"/phase/key/arm).glob("*.json"))]
    if not 1 <= len(batch) <= 2 or (len(batch) == 2 and not batch[0]["fault"]):
        raise ValueError("missing or extra requests "+key)
    for x in batch:
        obj = unpack(x["reply"])
        fault = validate(obj, ids, arm, require_landmarks=x.get("require_landmarks", True))
        if (x["state"] != key or x["arm"] != arm or x["status"] != "done"
                or x["fault"] != fault or units(x["usage"]) != x["charge"]):
            raise ValueError("inconsistent receipt")
        x["obj"] = obj
    return batch


def decision(arm, last, ids, threshold=.4):
    if arm != "A4":
        return resolve(last["obj"], ids, arm, threshold, require_landmarks=last.get("require_landmarks", True))
    # Compare the same channel. A later independent verifier might overrule a box.
    obj = last["obj"]
    if last["fault"]:
        return dict(intent="HALT", source="invalid_reply", site=None)
    if obj.get("target") is not None:
        return dict(intent="CHECK", source="box", site=None)
    if obj.get("site") in ids:
        return dict(intent="SELECT", source="direct", site=obj["site"])
    if len(ids) == 1:
        return dict(intent="AUTO", source="program_only", site=next(iter(ids)))
    return dict(intent="HALT", source="empty", site=None)


def location(q):
    return [q["y"], q["x"], -q["z"]]


def pixel_audit(views, task, box):
    # An annotation is a point, not a segmentation mask. This is a diagnostic, never a visibility label.
    points = np.atleast_2d(task["pose"])
    possible = inside = False
    for i, frame in enumerate(views["frames"]):
        for n, e, d in points:
            vec = np.array([e, n, -d])-frame["pose"][:3]
            x, y, z = np.asarray(frame["optical_to_world"]).T @ vec
            if z <= 0:
                continue
            u, v = (x/z+1)*500, (y/z+1)*500
            if not (0 <= u <= 1000 and 0 <= v <= 1000):
                continue
            possible = True
            if box and box["view"] == i:
                x0, y0, x1, y1 = box["box"]
                inside |= x0 <= u <= x1 and y0 <= v <= y1
    return int(possible), int(inside)


def classify(row):
    if row["intent"] == "HALT":
        return "invalid" if not row["accepted"] else "no_site"
    if row["intent"] == "AUTO":
        return "program_only"
    if row["intent"] == "LOOK":
        return row["source"]
    if row["intent"] == "CHECK":
        if row["error_m"] is None:
            return "no_depth"
        return "near" if row["near5"] else "offset" if row["near10"] else "far"
    return "supported" if row["first_supported"] else row["first_reason"]


def entry(root, phase, group, key, arm, f, views, sites, obs, episode, task, choices, calls_before):
    ids = set(sites)
    raw = records(root, f, phase, key, arm, ids)
    first, last = raw[0], raw[-1]
    obj = last["obj"]
    act = decision(arm, last, ids)
    move = act["intent"] == "SELECT"
    check = act["intent"] == "CHECK"
    look = act["intent"] == "LOOK"
    selected = choices.get((key, act["site"])) if move else None
    if selected is None and move:
        raise ValueError("no route for selected ID")
    box = obj.get("target") if check else None
    q = project(f, views, box) if box else None
    err = distance_to_goal(location(q), task["pose"]) if q else None
    in_fov, in_box = pixel_audit(views, task, box)
    if box and err is not None and not math.isfinite(err):
        raise ValueError("invalid target")
    budget = 150-int(obs["offset"])
    can_look = budget > 6 and calls_before+len(raw) < 32
    first_id = first["obj"].get("site")
    last_id = obj.get("site")
    valid_first = not first["fault"] and first_id in ids
    valid_last = not last["fault"] and last_id in ids
    score_dict = obj.get("scores", {}) if arm == "P3" and not last["fault"] else {}
    ranks = sorted(score_dict.values(), reverse=True)
    result = dict(group=group, key=key, episode=int(key[:2]), arm=arm,
                  hist_success=int(episode["sr"]), old_verified=int(obs["verified"]),
                  old_in_range=int(obs["in_range"]), old_primary=int(obs["primary_box"]), old_source=obs["source"],
                  old_reason=episode["reason"], old_repeat=int(obs["revisit"]), nsites=len(ids),
                  first_site_raw=first_id if isinstance(first_id, str) else None,
                  last_site_raw=last_id if isinstance(last_id, str) else None,
                  first_fault=first["fault"] or "", final_fault=last["fault"] or "",
                  first_ok=int(not first["fault"]), accepted=int(not last["fault"]),
                  first_id=int(valid_first), final_id=int(valid_last),
                  first_explicit=int(isinstance(first_id, str) and first_id in ids),
                  first_null_pair=int(bool(ids) and first["obj"].get("target", 1) is None
                                      and first["obj"].get("site", 1) is None),
                  fallback=int(arm == "A4" and bool(int(obs["recovered_by_parser"]))),
                  retried=int(len(raw) == 2), retry_ok=int(not last["fault"]) if len(raw) == 2 else None,
                  intent=act["intent"], source=act["source"], selected=act["site"] if move else None,
                  select=int(move), direct=int(move and act["source"] == "direct"), ranked=int(move and arm == "P3"),
                  overridden=int(move and act["site"] != last_id), look=int(look),
                  look_room=int(can_look) if look else None, check=int(check), projected=int(q is not None),
                  error_m=err, in_fov=in_fov, center_in_box=in_box,
                  uncertain=int(obj["uncertain"]) if score_dict else None,
                  best_score=max(ranks) if ranks else None, gap=ranks[0]-ranks[1] if len(ranks)>1 else None,
                  calls=len(raw), seconds=sum(x["seconds"] for x in raw),
                  tokens=sum(x["usage"]["total_tokens"] for x in raw),
                  units=sum(x["charge"] for x in raw), cost_cny=sum(x["charge"] for x in raw)/1e7)
    for col in ("first_supported", "first_reason", "margin", "full_supported", "full_reason", "nominal",
                "nominal_full", "revisit", "revisit_first", "gain", "length", "efficiency", "first_gain", "turns", "moves"):
        result[col] = selected[col] if move else None
    result["achievable"] = int(any(choices[key, site]["first_supported"] for site in sites))
    result["progress_m"] = None
    result["relative_gain"] = None
    if move:
        start = views["origin"]
        pred = [selected["end_y"], selected["end_x"], -start[2]]
        result["progress_m"] = (distance_to_goal([start[1], start[0], -start[2]], task["pose"])
                                - distance_to_goal(pred, task["pose"]))
        result["relative_gain"] = result["gain"]/max(1, max(s["gain"] for s in sites.values()))
    for radius in (3, 5, 10):
        near = int(err is not None and err <= radius)
        result["near%d" % radius] = near
        result["evidence%d" % radius] = int(bool(near or result["first_supported"]))
    result.update(nominal_evidence=int(bool(result["near5"] or result["nominal"])),
                  severe=int(check and not result["near10"]),
                  weak=int(check and not result["near5"]), supported_move=int(bool(result["first_supported"])),
                  invalid_move=int(move and not result["first_supported"]))
    result["diagnosis"] = classify(result)
    detail = dict(reason=str(obj.get("reason", ""))[:340], target=box, scores=score_dict,
                  response_state=obj.get("state") if arm == "P2" else None,
                  initial_reason=str(first["obj"].get("reason", ""))[:240])
    return result, detail


def evaluate(root, old, data, development_only=False):
    cv = read(root/"protocol/freeze.json")
    protocol = read(root/"protocol/manifest.json")
    if digest(protocol) != cv["manifest"]:
        raise ValueError("frozen protocol changed")
    tuning = "refine" if cv["version"] == "v3" else "tune"
    groups = ("tune",) if development_only else ("tune", "main", "extra")
    for phase in ({tuning} if development_only else {tuning, "test"}):
        completed = read(root/"protocol"/(phase+"-complete.json"))
        items = [digest(read(p)) for p in sorted((root/"receipts"/phase).glob("*/*/*.json"))]
        if completed["evidence"] != digest(items) or completed["config"]["version"] != cv["version"]:
            raise ValueError("altered receipt or revision")
    obs = {state(r): r for r in csv_rows(old/"diagnostics/observations.csv")}
    before = {state(r): int(r["ordinal"])-1 for r in csv_rows(old/"diagnostics/calls.csv")
              if r["channel"] == "cloud" and r["attempt"] == "1"}
    ep = {int(r["episode"]): r for r in csv_rows(old/"diagnostics/episodes.csv")}
    idx = paths(old)
    targets = {int(t["episode_id"]): t for t in read_tasks(data, "CabinLake")}
    choices = {(r["state"], r["site"]): r for r in read(root/"audit/routes.json")}
    results, detail = [], defaultdict(dict)
    for group in groups:
        phase = tuning if group == "tune" else "test"
        for key in sorted(protocol["groups"][group]):
            e = int(key[:2])
            f = folder(idx, key)
            views = read(f/"views.json")
            sites = {s["id"]: s for s in read(f/"choices.json")}
            base = None
            for arm in ("A4", *ARMS):
                row, info = entry(root, phase, group, key, arm, f, views, sites, obs[key], ep[e],
                                  targets[e], choices, before[key])
                if base is None:
                    base = row
                row["preserve_id"] = int(row["final_id"] and row["last_site_raw"] == base["last_site_raw"]) if base["final_id"] else None
                row["same_select"] = int(row["selected"] == base["selected"]) if base["select"] else None
                row["keep_evidence"] = row["evidence5"] if base["evidence5"] else None
                row["keep_action"] = int((row["select"] and row["selected"] == base["selected"]) or
                                         (row["check"] and row["near5"] and base["check"])) if base["evidence5"] else None
                row["new_evidence"] = row["evidence5"] if not base["evidence5"] else None
                row["stuck"] = int(obs[key]["null_twice"])
                results.append(row)
                detail[key][arm] = info
    tag = "dev" if development_only else "paired"
    save(root/("audit/"+tag+".json"), results)
    save(root/("audit/"+tag+"-detail.json"), detail)
    table(root/("tables/"+tag+".csv"), results)
    return results
