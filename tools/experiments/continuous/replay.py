"""Calibration and depth audit. Jetson holds A4. Read the remaining archives in place on Windows."""
import argparse
from collections import Counter
import csv
import json
import math
from pathlib import Path

import cv2
import numpy as np

from adapters.airsim.geometry import K, NED_ENU, RAY_NORM, optical, cloud, planar, ego_depth, rotation


def audit(episodes):
    counts = Counter()
    maximum = Counter()
    for episode in episodes:
        counts["episodes"] += 1
        last = 0
        actions = episode/"actions.json"
        history = json.loads(actions.read_bytes()) if actions.exists() else []
        for manifest in sorted(episode.glob("step-*/views.json")):
            root = manifest.parent
            rec = json.loads(manifest.read_bytes())
            if (root/"scan.json").exists():
                captures = json.loads((root/"scan.json").read_bytes())["captures"]
            else:
                # Older synchronized four-view archives do not record an action index.
                if len(rec["frames"]) != 4:
                    raise ValueError("missing multi-exposure scan")
                counts["nominal_only"] += 1
                captures = [dict(camera=i, body=rec["origin"], view=f["id"], stamp=f["stamp"])
                            for i, f in enumerate(rec["frames"])]
            if len(captures) not in (4, 5) or len(captures) != len(rec["frames"]) or not np.allclose(rec["K"], K):
                raise ValueError("wrong intrinsics or camera count")
            stamps = [f["stamp"] for f in rec["frames"]]
            if min(stamps) <= last:
                raise ValueError("stale step")
            last = max(stamps)
            counts["observations"] += 1
            for f, c in zip(rec["frames"], captures):
                if (f["depth_type"] != "range" or c["stamp"] != f["stamp"] or c["view"] != f["id"]):
                    raise ValueError("inconsistent exposure")
                i = c["camera"]
                body = c["body"]
                p, r = optical(body[:3], rotation(body[3]), i)
                maximum["camera_m"] = max(maximum["camera_m"], float(np.linalg.norm(p-f["pose"][:3])))
                maximum["rotation_fro"] = max(maximum["rotation_fro"], float(np.linalg.norm(r-f["optical_to_world"])))
                if history and "action_index" in c:
                    a = history[c["action_index"]]
                    maximum["trajectory_m"] = max(maximum["trajectory_m"],
                                                  float(np.linalg.norm(NED_ENU @ a["ned"] - body[:3])))
                    yaw = math.pi/2-a["yaw"]-body[3]
                    maximum["trajectory_rad"] = max(maximum["trajectory_rad"], abs(math.atan2(math.sin(yaw), math.cos(yaw))))
                    counts["matched_history"] += 1
                with np.load(str(root/(f["id"]+".npz")), allow_pickle=False) as d:
                    key = "depth_perspective" if "depth_perspective" in d else "depth"
                    ranges = d[key].astype(float)
                counts[key] += 1
                z = planar(ranges, rec["max_depth"])
                mm = ego_depth(z)
                valid = np.isfinite(z)
                if np.any(mm[~valid] != 1):
                    raise ValueError("unobserved depth cleared")
                if valid.any():
                    maximum["ray_m"] = max(maximum["ray_m"], float(np.abs((z*RAY_NORM-ranges)[valid]).max()))
                else:
                    counts["empty"] += 1
                rgb = cv2.imread(str(root/(f["id"]+".jpg"))) if not root.drive else cv2.imdecode(
                    np.fromfile(root/(f["id"]+".jpg"), dtype=np.uint8), cv2.IMREAD_COLOR)
                if rgb is None or rgb.shape != (512, 512, 3):
                    raise ValueError("RGB dimensions")
                counts["camera_%d" % i] += 1
                counts["finite"] += int(valid.sum())
                counts["masked"] += int((mm == 1).sum())
                points = cloud(z, 8)
                counts["cloud_stride8"] += len(points)
                if not np.isfinite(points).all():
                    raise ValueError("invalid cloud")
    if not counts["observations"] or max(maximum.values()) > 1e-4:
        raise ValueError(dict(maximum))
    return dict(counts=dict(counts), maximum=dict(maximum))


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("source", type=Path)
    p.add_argument("--groups", nargs="+")
    a = p.parse_args()
    if a.groups:
        with a.source.open(encoding="utf-8-sig") as f:
            index = list(csv.DictReader(f))
        for group in a.groups:
            episodes = [a.source.parent.parent / row["folder"] for row in index if row["group"] == group]
            print(json.dumps({group: audit(episodes)}), flush=True)
    else:
        print(json.dumps({"A4": audit(sorted(a.source.glob("CabinLake-A4-*")))}))
