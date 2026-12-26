"""Deterministic internal split. Only source, size, ID enter the split."""
import csv
import hashlib
import json
from collections import defaultdict
from pathlib import Path

BASE = "eedcfc123d3da7ff1b477bdfa1b62cadeb5a4551"
SEED = 20261226


def build(root):
    archive = root / "docs/uav-on/pano90/official4.csv"
    groups = defaultdict(list)
    with archive.open(encoding="utf-8-sig", newline="") as f:
        for row in csv.DictReader(f):
            if row["policy"] == "A":
                groups[(row["source"], row["size"])].append(int(row["episode_id"]))
    assert sorted(sum(groups.values(), [])) == list(range(51))
    hold = []
    counts = {}
    for (batch, size), ids in sorted(groups.items()):
        order = sorted(ids, key=lambda j: hashlib.sha256(f"{SEED}.{j}".encode()).digest())
        n = round(len(order) / 3)
        hold.extend(order[:n])
        counts[batch + "/" + size] = dict(all=len(ids), reserved=n)
    return dict(scene="CabinLake", frozen_base=BASE, seed=SEED,
                stratification=counts, development=sorted(set(range(51))-set(hold)),
                reserved=sorted(hold))


if __name__ == "__main__":
    print(json.dumps(build(Path(__file__).resolve().parents[3]), indent=2))
