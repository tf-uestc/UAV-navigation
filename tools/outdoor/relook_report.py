"""Post-hoc paired Q2/Q6 diagnostics. Only the two completed judge outputs are read."""
import argparse
from collections import Counter
from hashlib import sha256
import json
from pathlib import Path


def _load(folder, mode):
    summary = json.loads((folder/"summary.json").read_bytes())
    data = (folder/"rows.json").read_bytes()
    rows = [row for row in json.loads(data) if row["mode"] == mode]
    index = {r["id"]: r for r in rows}
    if not rows or len(index) != len(rows) or Counter(r["class"] for r in rows) != summary["categories"]:
        raise ValueError("incomplete or duplicate score records")
    return index, summary["plan_sha256"], sha256(data).hexdigest()


def compare(original, augmented, mode):
    a, plan, old = _load(original, mode)
    b, other, new = _load(augmented, mode)
    if plan != other or a.keys() != b.keys():
        raise ValueError("different cohorts")
    groups = {}
    for key, r in a.items():
        s = b[key]
        if r["class"] != s["class"] or r["group"] != s["group"]:
            raise ValueError("different initial denominator")
        bucket = groups.setdefault(r["class"], Counter())
        bucket["N"] += 1
        for name in ("detected", "matched", "returned", "valid", "hit05"):
            bucket["Q2_"+name] += int(r[name])
            bucket["Q6_"+name] += int(s[name])
            bucket["gained_"+name] += int(s[name] and not r[name])
            bucket["lost_"+name] += int(r[name] and not s[name])
            bucket["net_"+name] += int(s[name])-int(r[name])
        for method, row in (("Q2", r), ("Q6", s)):
            bucket[method+"_incorrect_box"] += int(row["detected"] and not row["matched"])
            bucket[method+"_incorrect_return"] += int(row["returned"] and not row["matched"])
    return dict(mode=mode, plan_sha=plan, original_rows_sha=old, relook_rows_sha=new,
                groups=groups)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("original", type=Path)
    parser.add_argument("augmented", type=Path)
    parser.add_argument("--mode", required=True)
    args = parser.parse_args()
    print(json.dumps(compare(**vars(args)), indent=2, sort_keys=True))
