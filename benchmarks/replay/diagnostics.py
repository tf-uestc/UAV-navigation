"""Historical outcomes, upstream obstacles and one-step action audit. No model calls."""
import argparse
import collections
from concurrent.futures import ProcessPoolExecutor
from functools import partial
import math
import time

import cv2
import numpy as np

from adapters.airsim.preview import preview
from benchmarks.uav_on.dataset import distance_to_goal
from benchmarks.uav_on.evaluator import evaluate
from navigation_core.exploration.routes import KnownRoutes
from navigation_core.geometry.projection import project
from .dataset import arguments, digest, read, save, selected, table
from .episode import decode, states


def xyz(point):
    return [point[k] for k in "xyz"]


def error(point, task):
    x, y, z = point
    return distance_to_goal([y, x, -z], task["pose"])


def angles(x):
    return "front" if abs(x) <= 45 else "rear" if abs(x) > 135 else "side"


def ranges(d):
    return "<=20" if d <= 20 else "20-40" if d <= 40 else "40-60" if d <= 60 else ">60"


def grid_stats(grid, origin, covered):
    u, v = grid.start
    y, x = np.where(grid.seen)
    seen = set(zip(np.rint(origin[0]/grid.res+x-grid.mid).astype(int),
                   np.rint(origin[1]/grid.res-y+grid.mid).astype(int)))
    novel = len(seen - covered)
    covered.update(seen)
    reach = 0
    if grid.free[v, u]:
        reach = cv2.floodFill(grid.free.astype(np.uint8), None, (u, v), 2)[0]
    return dict(origin_clear=float(grid.clear[v, u]), seen=len(x), known=int(grid.free.sum()),
                obstacles=int(grid.wall.sum()), reach=reach, added_m2=novel*grid.res**2,
                total_m2=len(covered)*grid.res**2)


def depth_stats(folder, views):
    raw, invalid, saturated, zero, pixels = 0, 0, 0, 0, 0
    for f in views["frames"]:
        with np.load(str(folder/(f["id"]+".npz"))) as file:
            dep = file["depth"]
            pixels += dep.size
            zero += int(np.sum(~np.isfinite(dep) | (dep <= .22)))
            saturated += int(np.sum(dep >= views["max_depth"]))
            if "depth_perspective" in file:
                arr = file["depth_perspective"]
                raw += arr.size
                invalid += int(np.sum(~np.isfinite(arr) | (arr <= 0)))
    return dict(sat_pixels=saturated, invalid_pixels=zero, depth_pixels=pixels, raw_pixels=raw,
                raw_invalid=invalid if raw else None)


def b0_route(g, origin, site, budget):
    route = site["route"] or [[site["x"], site["y"]]]
    actions, poses = preview(origin, route)

    def known(p, q):
        a, b = g.cell(p), g.cell(q)
        return bool(g.inside(a) and g.inside(b) and g.segment_ok(a, b))

    path = all(known(a, b) for a, b in zip([origin]+route, route))
    move = [i for i, act in enumerate(actions) if act == "forward"]
    safe = [known(poses[i], poses[i+1]) for i in move]
    return dict(path_known=int(path), forward=len(move), turns=len(actions)-len(move),
                quantized_known=int(bool(move) and all(safe)),
                first_move_ok=int(bool(move) and safe[0] and move[0]+1 < budget),
                fits=int(bool(move) and all(safe) and len(actions)<budget),
                miss_m=math.dist(poses[-1][:2], route[-1]), end_x=poses[-1][0], end_y=poses[-1][1])


def audit(ep, out, resume):
    cv2.setNumThreads(1)
    file = out/"records"/(ep.slug+".json")
    if file.exists():
        if not resume:
            raise FileExistsError(file)
        return read(file)
    start = time.perf_counter()
    r = ep.metrics
    task = ep.task
    trace = read(ep.folder/"actions.json")
    score, logs = evaluate(task, trace, r["reason"])
    for k in ("sr", "osr", "dts", "spl", "steps", "turns", "path_m", "collision"):
        if abs(float(r[k]) - float(score[k])) > 1e-5:
            raise ValueError("%s mismatch %s" % (ep.slug, k))
    info = dict(episode=ep.key, group=ep.group, split=ep.split, source=r.get("source", "pano51"),
                size=r["size"], name=r["name"], angle=float(r["angle"]),
                direction=angles(float(r["angle"])), distance=ranges(score["start_m"]))
    outcome = r["cause"]
    distances = [distance_to_goal(s["ned"], task["pose"]) for s in trace]
    entry = next((i for i, d in enumerate(distances) if i and d < 20), None)
    observations, routes, receipts = [], [], []
    seen, visited = set(), []
    last_target = None
    no_site, null_site = 0, 0
    call_index = 0
    for i, row in enumerate(states(ep)):
        origin, s, folder = row["origin"], row["offset"], row["folder"]
        opts = row["choices"]
        choice_ids = {c["id"] for c in opts}
        pro = row["proposals"]
        proposed = decode(pro[-1]) if pro else {}
        val = row["decision"]
        target = val.get("target")
        chosen = val.get("decision", {}).get("site")
        review = row["review"]
        core = dict(**info, step=folder.name, offset=s, survey=i, review=int(review))
        nulls = 0
        for channel, items in [("cloud", pro), ("verify", row["checks"])]:
            for j, rec in enumerate(items):
                call_index += 1
                obj = decode(rec)
                null = bool(channel == "cloud" and opts and obj.get("target", 1) is None
                            and obj.get("site", 1) is None and rec.get("invalid") == "unknown site")
                nulls += int(null)
                usage = rec.get("usage") or {}
                receipts.append(dict(**core, channel=channel, ordinal=call_index, attempt=j+1,
                    status=rec.get("http"), site=obj.get("site"), invalid=rec.get("invalid"),
                    null_pair=int(null), input_hash=rec.get("input_sha256", rec.get("hash")),
                    seconds=rec.get("seconds"), prompt_tokens=usage.get("prompt_tokens"),
                    output_tokens=usage.get("completion_tokens"), tokens=usage.get("total_tokens")))
        grid = KnownRoutes(folder, origin, expand=False)
        here = []
        for site in opts:
            dr = b0_route(grid, origin, site, 150-s)
            here.append(dict(**core, site=site["id"], x=site["x"], y=site["y"], gain=site["gain"],
                             kind=site.get("gain_kind","rays"), length=site["path_m"],
                             chosen=int(not target and chosen==site["id"]), **dr))
        routes.extend(here)
        pose_xyz = origin[:3]
        target_xyz = xyz(target) if target else None
        obj = row["response"].get("target")
        box = obj.get("box") if isinstance(obj, dict) else None
        patch = project(folder, row["views"], obj) if box else None
        if not opts and not review:
            no_site += 1
        if nulls == 2:
            null_site += 1
        prev_gap = math.dist(target_xyz, last_target) if target and last_target else None
        revisit = int(any(math.dist(xy, origin[:2]) <= 2.5 for xy in visited))
        cycle = int(revisit and any(math.dist(pt, origin[:2]) > 2.5 for pt in visited[-2:])
                    and any(math.dist(pt, origin[:2]) <= 2.5 for pt in visited[:-1]))
        repeated = int(bool(visited) and math.dist(visited[-1], origin[:2]) <= 2.5)
        if not review:
            last_target = target_xyz
            visited.append(origin[:2])
        observations.append(dict(**core, x=origin[0], y=origin[1], z=origin[2], yaw=origin[3],
            calls=row["used"], nsites=len(opts), selected=chosen, executed_site=int(any(c["chosen"] for c in here)),
            valid_proposal=int(bool(pro) and proposed.get("site") in choice_ids),
            recovered_by_parser=int(bool(opts and val) and chosen in choice_ids and proposed.get("site") not in choice_ids),
            null_twice=int(nulls == 2), any_fit=int(any(c["fits"] for c in here)),
            any_first=int(any(c["first_move_ok"] for c in here)), revisit=revisit, cycle=cycle,
            stationary=repeated, distance_now=distances[s], in_range=int(distances[s] <= 20),
            new_prompt=int(bool(row["context"].get("received_next_prompt"))),
            primary_box=int(bool(proposed.get("target"))), verify_box=int(bool(box)),
            bbox_area=(box[2]-box[0])*(box[3]-box[1]) / 1e6 if box else None,
            raw_point_error=error(xyz(patch), task) if patch else None,
            verdict=row["identity"].get("verdict"), status=row["response"].get("status"),
            verified=int(target is not None), support=target.get("support") if target else None,
            target_error=error(target_xyz,task) if target else None,
            target_est_range=math.dist(pose_xyz,target_xyz) if target else None, consistency=prev_gap,
            **grid_stats(grid, origin, seen), **depth_stats(folder, row["views"])))
    assert call_index == int(r["vlm_calls"])
    judged = [o for o in observations if not o["review"]]
    last = judged[-1]
    for a, b in zip(observations, observations[1:]):
        a["spent_to_next"] = b["offset"]-a["offset"]
        a["gain_to_next"] = b["added_m2"]
    moved = [i for i, item in enumerate(trace) if item["action"] in ("forward","left","right","ascend","descend")]
    near = [o for o in judged if o["in_range"]]
    stage = "initial" if len(judged)==1 else "early" if last["offset"] < 50 else (
        "middle" if last["offset"]<100 else "late")
    upstream = outcome
    if outcome == "no_site":
        upstream = "origin_wall" if last["origin_clear"] == 0 else (
            "origin_margin" if last["reach"] == 0 else "sparse_frontier")
    elif outcome == "schema_failure":
        upstream = "null_site_twice" if last["null_twice"] else "schema_other"
    elif outcome == "step_limit":
        upstream = "turn_majority" if score["turns"] > 75 else "translation_majority"
    elif outcome == "wrong_stop":
        upstream = "consistent_but_wrong"
    missed = bool(score["osr"] and not score["sr"])
    missed_pattern = None
    if missed:
        credible = [o for o in near if o["verified"]]
        missed_pattern = ("no_survey_inside" if not near else "no_box_inside" if not any(o["verify_box"] for o in near)
                          else "box_not_verified" if not credible else "estimate_outside_12"
                          if all(o["target_est_range"]>12 for o in credible) else "no_valid_pair_or_wrong_stop")
    episode = dict(**info, **score, cause=outcome, stage=stage, upstream=upstream,
        elapsed_s=float(r["elapsed_s"]), calls=call_index, tokens=int(r["tokens_reported"] or 0),
        estimated_cny=float(r["estimated_cny"]) if r.get("estimated_cny") else None,
        closest=min(distances), first_entry=entry, entry_remaining=150-entry if entry is not None else None,
        missed=int(missed), missed_pattern=missed_pattern, inside_observations=len(near),
        first_move=moved[0] if moved else None, no_action=int(len(trace)==1),
        observations=len(observations), decisions=len(judged), first_empty=int(not judged[0]["nsites"]),
        n_empty=no_site, null_twice=null_site, last_candidates=last["nsites"], final_fits=last["any_fit"],
        last_clear=last["origin_clear"], remaining=150-score["steps"],
        coverage=observations[-1]["total_m2"], revisits=sum(o["revisit"] for o in judged),
        cycles=sum(o["cycle"] for o in judged), repeated=sum(o["stationary"] for o in judged),
        confirmed=sum(o["verified"] for o in judged), new_prompts=sum(o["new_prompt"] for o in observations),
        audit_seconds=round(time.perf_counter()-start,4))
    result = dict(episodes=[episode], observations=observations, routes=routes, calls=receipts)
    save(file,result)
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    arguments(p)
    a = p.parse_args()
    episodes = selected(a)
    with ProcessPoolExecutor(max_workers=a.workers) as pool:
        records = list(pool.map(partial(audit, out=a.out, resume=a.resume), episodes))
    for key in records[0]:
        table(a.out/(key+".csv"), [row for data in records for row in data[key]])
    print(len(records), collections.Counter(r["episodes"][0]["cause"] for r in records))


if __name__ == "__main__":
    main()
