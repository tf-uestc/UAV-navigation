"""Pair two experiments by identical task IDs. No simulator or VLM needed."""

import argparse
import csv
import json
from pathlib import Path
from .evaluator import summarize


def compare(left, right, output):
    experiments = []
    for directory in (left, right):
        manifest = json.loads((directory / "manifest.json").read_bytes())
        results = {}
        for key in manifest["episodes"]:
            path = directory / "episodes" / key / "result.json"
            if path.exists():
                row = json.loads(path.read_bytes())
                if row["episode_id"] != key:
                    raise ValueError("misfiled episode")
                results[key] = row
        experiments.append((manifest, results))
    (a, first), (b, second) = experiments
    different = [k for k in set(a) | set(b) if k not in ("mode", "policy") and a.get(k) != b.get(k)]
    if different:
        raise ValueError("unpaired settings: " + str(sorted(different)))
    pairs = [k for k in a["episodes"] if k in first and k in second]
    if not pairs:
        raise ValueError("no paired scored episodes")
    output.mkdir(parents=True, exist_ok=True)
    columns = [
        "sr",
        "osr",
        "dts",
        "spl",
        "collision",
        "steps",
        "turns",
        "path_m",
        "elapsed_s",
        "vlm_calls",
        "reason",
    ]
    with (output / "paired.csv").open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(["episode_id", "start_m"] + [s + "_" + k for s in ("left", "right") for k in columns])
        for key in pairs:
            writer.writerow(
                [key, first[key]["start_m"]] + [r[key][k] for r in (first, second) for k in columns]
            )
    totals = dict(
        scene=a["scene"],
        planned=len(a["episodes"]),
        paired=len(pairs),
        unpaired_ids=[k for k in a["episodes"] if k not in pairs],
        left=a["policy"] + "/" + a["mode"],
        right=b["policy"] + "/" + b["mode"],
        left_only=sum(first[k]["sr"] > second[k]["sr"] for k in pairs),
        right_only=sum(second[k]["sr"] > first[k]["sr"] for k in pairs),
        left_scores=summarize([first[k] for k in pairs]),
        right_scores=summarize([second[k] for k in pairs]),
    )
    (output / "comparison.json").write_text(json.dumps(totals, indent=2), encoding="utf-8")
    return totals


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("left", type=Path)
    p.add_argument("right", type=Path)
    p.add_argument("--out", type=Path, required=True)
    args = p.parse_args()
    print(json.dumps(compare(args.left, args.right, args.out), indent=2))
