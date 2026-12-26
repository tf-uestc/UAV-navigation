"""Pinned task annotations only. Simulator assets are never downloaded here."""

import argparse
import collections
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
import math
from pathlib import Path
import re
import random
from navigation_core.settings import load
import statistics
import time
import urllib.request

REV = "401767d69eca1643adf6690ad86160f2a09275d7"
SOURCE = "https://huggingface.co/datasets/Kyaren/UAV-ON-dataset/resolve/" + REV
DEFAULT = Path("outside/UAV-ON-data")
MANIFESTS = Path(__file__).resolve().parents[2] / "docs/uav-on"
SCENES = (
    "Barnyard BrushifyRoad BrushifyUrban CabinLake CityPark CityStreet DownTown "
    "NYC Neighborhood Slum UrbanJapan Venice WesternTown WinterTown"
).split()
FLAGGED = {"CityPark", "BrushifyRoad", "DownTown", "Slum"}
UNSEEN = {"Barnyard", "BrushifyRoad", "CityStreet", "NYC"}


def filename(scene, split):
    if scene not in SCENES or split not in ("valset", "trainset"):
        raise ValueError("unknown scene or split")
    if split == "trainset":
        if scene in UNSEEN:
            raise ValueError("no trainset for " + scene)
        return scene + ("Train.json" if scene == "Neighborhood" else "_train.json")
    return scene + ".json"


def check_file(scene, split, raw):
    digest = hashlib.sha256(raw).hexdigest()
    path = MANIFESTS / (split + ".json")
    if path.exists():
        manifest = json.loads(path.read_bytes())
        if manifest["revision"] != REV or digest != manifest["scenes"][scene]["sha256"]:
            raise ValueError("annotation hash mismatch: " + scene + " " + split)
    return digest


def fetch(root, scene, split):
    key = split + "/" + filename(scene, split)
    path = root / key
    if not path.is_file():
        for attempt in range(3):
            try:
                with urllib.request.urlopen(SOURCE + "/UAV-ON-data/" + key, timeout=35) as response:
                    data = response.read(4_000_001)
                if len(data) > 4_000_000 or not isinstance(json.loads(data), list):
                    raise ValueError("Unexpected data: " + key)
                check_file(scene, split, data)
                path.parent.mkdir(parents=True, exist_ok=True)
                temp = path.with_suffix(".part")
                temp.write_bytes(data)
                temp.replace(path)
                break
            except OSError:
                if attempt == 2:
                    raise
                time.sleep(2**attempt)
    return key, check_file(scene, split, path.read_bytes())


def download(root, scenes, split):
    with ThreadPoolExecutor(4) as pool:
        result = dict(pool.map(lambda s: fetch(root, s, split), scenes))
    print(json.dumps(result, indent=2))


def read_tasks(root, scene, split="valset"):
    raw = (root / split / filename(scene, split)).read_bytes()
    check_file(scene, split, raw)
    rows = json.loads(raw)
    ids = set()
    for row in rows:
        key = str(row["episode_id"])
        if not re.fullmatch(r"[a-zA-Z0-9_-]+", key) or key in ids:
            raise ValueError("invalid or repeated task id in " + scene + ": " + key)
        ids.add(key)
        start = row["start_pose"]
        xyz, q = start["start_position"], start["start_quaternionr"]
        if len(xyz) != 3 or len(q) != 4 or not all(map(math.isfinite, xyz + q)):
            raise ValueError("malformed start " + key)
        targets = row["pose"]
        if targets and isinstance(targets[0], (int, float)):
            targets = [targets]
        if not targets or any(len(p) != 3 or not all(map(math.isfinite, p)) for p in targets):
            raise ValueError("invalid geometry " + key)
        instruction(row)
    return rows


def selection(tasks, seed, count):
    if count is not None and not 1 <= count <= len(tasks):
        raise ValueError("limit outside task count")
    rows = list(tasks)
    random.Random(seed).shuffle(rows)
    return rows[:count]


def cohort_ids(name):
    """Pinned CabinLake samples, or their exact complement in the 51-task split."""
    old = load("uav_on")["cabinlake20"]
    all_ids = [str(i) for i in range(51)]
    if len(old) != 20 or len(set(old)) != 20 or not set(old) <= set(all_ids):
        raise ValueError("invalid historical CabinLake cohort")
    if name == "cabinlake20":
        return old
    if name == "cabinlake31":
        return [i for i in all_ids if i not in old]
    raise ValueError("unexpected frozen cohort")


def selected(args):
    rows = read_tasks(args.data, args.scene)
    if not args.cohort:
        return selection(rows, args.seed, args.limit)
    if args.scene != "CabinLake":
        raise ValueError("unexpected frozen cohort")
    by_id = {str(t["episode_id"]): t for t in rows}
    if len(rows) != 51 or set(by_id) != {str(i) for i in range(51)}:
        raise ValueError("incomplete or duplicate CabinLake validation IDs")
    return [by_id[key] for key in cohort_ids(args.cohort)[: args.limit]]


def instruction(row):
    # Deliberate allowlist. Instance id, scene, pose and distances stay in evaluator.
    return "{}. Size: {}. Description: {}".format(row["true_name"], row["size"], row["description"])


def distance_to_goal(ned, targets):
    if isinstance(targets[0], (int, float)):
        targets = [targets]
    return min(math.dist(ned, t) for t in targets)


def analyze(root, scenes, split):
    all_rows = []
    maps = {}
    for scene in scenes:
        rows = read_tasks(root, scene, split)
        all_rows += rows
        d = [distance_to_goal(t["start_pose"]["start_position"], t["pose"]) for t in rows]
        maps[scene] = dict(
            episodes=len(rows),
            map_names=sorted({r["map_name"] for r in rows}),
            start_3d_le20=sum(v <= 20 for v in d),
            median_m=round(statistics.median(d), 2),
            flagged=scene in FLAGGED,
            unseen=scene in UNSEEN,
            missing_geodesic=sum(not t["info"].get("geodesic_distance") for t in rows),
            sha256=hashlib.sha256((root / split / filename(scene, split)).read_bytes()).hexdigest(),
        )
    distances = [distance_to_goal(t["start_pose"]["start_position"], t["pose"]) for t in all_rows]
    return dict(
        revision=REV,
        split=split,
        total=len(all_rows),
        scenes=maps,
        start_3d_le20=sum(v <= 20 for v in distances),
        metadata_le20=sum(t["info"]["euclidean_distance"] <= 20 for t in all_rows),
        categories=dict(collections.Counter(t["true_name"] for t in all_rows).most_common()),
        sizes=dict(
            collections.Counter(
                next((k for k in ("small", "mid", "big") if k in t["size"]), "unknown") for t in all_rows
            )
        ),
        distance_3d_m=dict(
            collections.Counter("<50" if d < 50 else "50-100" if d < 100 else ">=100" for d in distances)
        ),
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=["fetch", "analyze"])
    parser.add_argument("--root", type=Path, default=DEFAULT)
    parser.add_argument("--split", choices=["valset", "trainset"], default="valset")
    parser.add_argument("--scene", choices=SCENES, action="append")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    scenes = args.scene or [s for s in SCENES if args.split == "valset" or s not in UNSEEN]
    if args.action == "fetch":
        download(args.root, scenes, args.split)
    else:
        report = json.dumps(analyze(args.root, scenes, args.split), indent=2)
        if args.output:
            args.output.parent.mkdir(parents=True, exist_ok=True)
            args.output.write_text(report + "\n", encoding="utf-8")
        else:
            print(report)
