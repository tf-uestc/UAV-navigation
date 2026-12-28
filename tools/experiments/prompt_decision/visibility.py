"""Evaluation-only post-hoc visibility proxies independent of A4's verifier and the new boxes.

A simulator annotation may be offset from the object surface. There is no semantic visibility
label. A depth-compatible line of sight is not a positive label. No prompts depend on this file.
"""
import argparse
from collections import defaultdict
from pathlib import Path

import numpy as np

from benchmarks.uav_on.dataset import read_tasks
from .common import paths, read, table, folder
from .metrics import view, n, LABELS


def ray_difference(frame, intrinsics, depth, ned, limit):
    """Return (inside image, absolute median depth residual or None) on a 3x3 patch."""
    north, east, down = ned
    camera = np.array([east,north,-down])-np.asarray(frame["pose"][:3])
    x,y,z = np.asarray(frame["optical_to_world"]).T @ camera
    if z <= 0:
        return False, None
    h,w = depth.shape
    u,v = intrinsics[0]*x/z+intrinsics[2], intrinsics[4]*y/z+intrinsics[5]
    if not (-.5<=u<w-.5 and -.5<=v<h-.5):
        return False, None
    i,j = int(v+.5), int(u+.5)
    patch = depth[max(0,i-1):i+2,max(0,j-1):j+2]
    valid = patch[np.isfinite(patch) & (patch>.22) & (patch<limit)]
    if len(valid)<3:
        return True, None
    if frame["depth_type"] == "range":
        expected = np.linalg.norm(camera)
    elif frame["depth_type"] == "planar":
        expected = z
    else:
        raise ValueError("unknown depth convention")
    return True, abs(float(np.median(valid))-float(expected))


def audit_state(directory, task, state):
    v = read(directory/"views.json")
    in_view, residuals = set(), []
    for i,f in enumerate(v["frames"]):
        with np.load(str(directory/(f["id"]+".npz")),allow_pickle=False) as source:
            depth = source["depth"]
        for t in np.atleast_2d(task["pose"]):
            inside, diff = ray_difference(f, v["K"], depth, t, v["max_depth"])
            if inside:
                in_view.add(i)
            if diff is not None:
                residuals.append((diff,i))
    best, index = min(residuals) if residuals else (None,None)
    return dict(key=state, views_in_frame=len(in_view), evaluated=len(residuals), nearest_view=index,
                residual=best, le1=int(best is not None and best<=1),
                le2_5=int(best is not None and best<=2.5), le5=int(best is not None and best<=5))


def audit(root, old, data):
    tasks = {int(t["episode_id"]):t for t in read_tasks(data,"CabinLake")}
    index = paths(old)
    rows = read(root/"audit/paired.json")
    # Derive the independent proxy before looking at the proposed action or detection.
    keys = sorted(set(r["key"] for r in rows))
    audit = {k:audit_state(folder(index,k),tasks[int(k[:2])],k) for k in keys}
    table(root/"tables/ray-audit.csv",list(audit.values()))
    results = []
    for split in ("main","extra","paired","tune","persistent"):
        by_band = defaultdict(list)
        for r in view(rows,split):
            quality = audit[r["key"]]
            for desc, ok in [
                ("all", True), ("in_view", quality["views_in_frame"]>0), ("outside", not quality["views_in_frame"]),
                ("le1", quality["le1"]), ("le2_5", quality["le2_5"]), ("le5", quality["le5"]),
                ("other", not quality["le2_5"])]:
                if ok:
                    by_band[desc,r["arm"]].append(r)
        for (band, arm), batch in sorted(by_band.items()):
            results.append(dict(split=split, band=band, arm=arm, n=len(batch), verifier=n(batch,"old_verified"),
                                check=n(batch,"check"), near5=n(batch,"near5"), severe=n(batch,"severe"),
                                center=n(batch,"center_in_box"), supported_move=n(batch,"supported_move"),
                                evidence5=n(batch,"evidence5")))
    table(root/"tables/visibility.csv", results)
    print(len(keys), "historical observations, no new calls")
    for a in LABELS:
        print(a, [(r["band"],r["n"],r["check"],r["near5"]) for r in results if r["arm"]==a and r["split"]=="main"])


if __name__ == "__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for key in ("root","old","data"):
        p.add_argument(key,type=Path)
    args=p.parse_args()
    audit(args.root,args.old,args.data)
