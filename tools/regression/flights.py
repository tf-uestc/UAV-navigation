"""Grade the 42 Gazebo flights and parse their recorded verifier replies without VLM calls."""

import argparse
from collections import Counter
import json
import os
from pathlib import Path, PurePosixPath
import sys
import tempfile
from unittest.mock import patch
from zipfile import ZipFile

sys.path.insert(0, str(Path(os.environ.get("REPLAY_CHECKOUT", ".")).resolve() / "tools/phase2"))
from backpack_grade import score
from receiver import normalize_reply, validate_decoded


def read(path):
    return json.loads(path.read_bytes())


def verify_replies(run, policy, stats):
    for site in sorted(run.glob("step-*")):
        if not (site / "views.json").exists():
            continue
        frames = read(site / "views.json")["frames"]
        context = read(site / "context.json") if policy != "A" else None
        interaction = (policy, context["previous"]) if context else None
        reply = None
        for receipt in sorted(site.glob("verify-*.json")):
            stats["replies"] += 1
            try:
                reply = validate_decoded(
                    normalize_reply(read(receipt)["reply"]), len(frames), interaction, False, structured=True
                )
                break
            except (KeyError, ValueError, TypeError, AttributeError):
                continue
        original = site / "recognition.json"
        stored = read(original)["response"] if original.is_file() else None
        stats["recorded_accept" if stored else "recorded_reject"] += 1
        if reply != stored:
            stats["historical_receiver_difference"] += 1


def audit(path):
    stats = Counter()
    rows = []
    Path("test-results").mkdir(exist_ok=True)
    with ZipFile(path) as pack, patch.dict(os.environ, PHASE2_POLICY="A"):
        names = pack.namelist()
        for g in sorted(n for n in names if n.endswith("/grade.json")):
            parent = PurePosixPath(g).parent
            original = json.loads(pack.read(g))["row"]
            status = json.loads(pack.read(str(parent / "execution.json")))["returncode"]
            with tempfile.TemporaryDirectory(dir="test-results") as tmp:
                folder = Path(os.path.relpath(tmp))
                prefix = str(parent / "flight") + "/"
                for name in names:
                    if name.startswith(prefix) and not name.endswith("/"):
                        dest = folder / name[len(prefix) :]
                        if folder.resolve() not in dest.resolve().parents:
                            raise ValueError("invalid archive member")
                        dest.parent.mkdir(parents=True, exist_ok=True)
                        dest.write_bytes(pack.read(name))
                arm = original["policy"]
                verify_replies(folder / "run", arm, stats)
                got = score(folder, arm, original["condition"], original["layout"], original["seed"], status)[
                    "row"
                ]
                fields = (
                    "status",
                    "success",
                    "entered",
                    "landed",
                    "no_collision",
                    "target_error_m",
                    "vlm_calls",
                    "terminal_observations",
                )
                diff = [k for k in fields if got[k] != original[k]]
                if diff:
                    stats["changed_grades"] += 1
                    print(parent, diff)
                rows.append([parent.name] + [got[k] for k in fields] + [got["path_length_m"]])
    return dict(trials=len(rows), passed=sum(x[2] is True for x in rows), stats=stats, rows=rows)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    result = audit(args.archive)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(result, indent=2), encoding="utf-8")
    print(result["trials"], result["passed"], result["stats"])
    if (
        result["trials"] != 42
        or result["stats"]["changed_grades"]
        or result["stats"]["historical_receiver_difference"]
    ):
        raise SystemExit(1)
