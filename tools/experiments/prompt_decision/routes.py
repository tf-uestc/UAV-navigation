"""Reconstruct candidate feasibility from prior sensor data only. Completely independent of the provider."""
import argparse
from collections import Counter
import math
from pathlib import Path
import time

import cv2

from adapters.airsim.preview import preview
from navigation_core.exploration.adaptive import SPEC
from navigation_core.exploration.scoring import check_segments, supported_grid, gain
from .common import csv_rows, folder, paths, read, save, state, table

CFG = SPEC["discrete"]


def review_site(origin, candidate, grid, past, budget, nominal):
    route = candidate.get("route") or [[candidate["x"], candidate["y"]]]
    actions, points = preview(origin, route)
    moves = [n for n, x in enumerate(actions) if x == "forward"]
    if len(moves) != int(nominal["forward"]) or len(actions)-len(moves) != int(nominal["turns"]):
        raise ValueError("path preview changed")
    step = moves[0]+1 if moves else 0
    good, why, margin = check_segments(grid, points[:step+1], CFG)
    if good and step >= budget:
        good, why = False, "budget"
    whole, reason, _ = check_segments(grid, points, CFG)
    if whole and len(actions) >= budget:
        whole, reason = False, "budget"
    pt = points[-1][:2]
    if math.dist(pt, [float(nominal["end_x"]), float(nominal["end_y"])]) > 1e-5:
        raise ValueError("historical endpoint mismatch")
    revisit = any(math.dist(p[:2], pt) <= CFG["visit_radius"] for p in past)
    visits = any(math.dist(p[:2], points[step][:2]) <= CFG["visit_radius"] for p in past)
    first_gain = gain(grid, points[step][:2], CFG["gain_range"]) if step else None
    return dict(first_supported=int(good), first_reason=why, margin=margin, full_supported=int(whole),
                full_reason=reason, nominal=int(nominal["first_move_ok"]), nominal_full=int(nominal["fits"]),
                revisit=int(revisit), revisit_first=int(visits), gain=candidate["gain"], length=candidate["path_m"],
                efficiency=candidate["gain"]/(.75+candidate["path_m"]), first_gain=first_gain,
                turns=len(actions)-len(moves), moves=len(moves), step=step, end_x=pt[0], end_y=pt[1])


def reconstruct(old, root):
    cv2.setNumThreads(1)
    index = paths(old)
    manifest = read(root/"protocol/manifest.json")
    obs = {state(r): r for r in csv_rows(old/"diagnostics/observations.csv")}
    routes = {(state(r), r["site"]): r for r in csv_rows(old/"diagnostics/routes.csv")}
    active = sorted(k for g in ("tune", "main", "extra") for k in manifest["groups"][g])
    results = []
    start = time.monotonic()
    for k in active:
        f = folder(index, k)
        episode = f.parent
        hist = [episode/("step-%03d" % n) for n in range(int(k[3:]))]
        past = [read(p/"views.json")["origin"] for p in hist]
        origin = read(f/"views.json")["origin"]
        choices = read(f/"choices.json")
        if not choices:
            continue
        grid = supported_grid(f, origin, hist, True)
        for site in choices:
            metrics = review_site(origin, site, grid, past, 150-int(obs[k]["offset"]), routes[k, site["id"]])
            results.append(dict(state=k, site=site["id"], **metrics))
    table(root/"tables/candidates.csv", results)
    save(root/"audit/routes.json", results)
    print(len(active), len(results), Counter(r["first_reason"] for r in results), round(time.monotonic()-start, 2))


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("old", type=Path)
    p.add_argument("root", type=Path)
    a = p.parse_args()
    reconstruct(a.old, a.root)
