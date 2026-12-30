"""Post-hoc statistics. Only consumes finished scores and independent references.

No controller or estimator calls this module. Grouping, denominators and
distances are always from the initial opportunity, even after reobservation.
"""
import argparse
from collections import Counter
import csv
from hashlib import sha256
import json
import math
from pathlib import Path
import re

import numpy as np

from . import judge


SEED = 633429
N_BOOT = 10000
REQUIRED = tuple("R%d" % i for i in range(8))


def must(test, reason):
    if not test:
        raise ValueError(reason)


def same(a, b):
    return (a is None and b is None) or (
        type(a) in (int, float) and type(b) in (int, float)
        and math.isfinite(a) and math.isfinite(b)
        and math.isclose(a, b, abs_tol=1.e-9, rel_tol=1.e-10))


def cohort(root):
    raw = (root / "plan.json").read_bytes()
    plan = json.loads(raw)
    group = plan[0]["group"]
    must(sha256(raw).hexdigest() == judge.FROZEN[group], "not the registered plan")
    members = {}
    for item in plan:
        k = item["id"]
        f = root/"evaluation"/k/"reference.json"
        ref = judge.read(f) if f.exists() else {}
        category = judge.classification(ref)
        must(k not in members, "duplicate exposure")
        members[k] = dict(item, category=category, surface=ref.get("surface_m"),
                          pixels=ref.get("mask_repeat_pixels"))
    return group, members


def check_rows(records, members, mode):
    indexed = {}
    for r in records:
        if r["mode"] != mode:
            continue
        k = r["id"]
        must(k in members and k not in indexed, "extra or duplicate observation")
        item = members[k]
        must(all(r[t] == item[t] for t in ("object", "group", "condition", "channel",
                                           "planned_negative", "intended_range")) and
             item["category"] == r["class"] and same(item["surface"], r["initial_m"]),
             "changed initial evidence")
        must(all(type(r[t]) == bool for t in ("matched", "detected", "valid", "returned", "hit05")),
             "outcome flags must be booleans")
        must(r["valid"] == (r["matched"] and r["returned"]) and
             r["detected"] == (r["box"] is not None) and
             (not r["matched"] or (r["detected"] and r["iou"] >= .25 and r["coverage"] >= .35)),
             "inconsistent association")
        if not r.get("second_look"):
            must(same(item["surface"], r["reference_m"]) and
                 r["mask_px"] == item["pixels"] and r["final_class"] == r["class"],
                 "unrequested change of view")
        must(r["returned"] == (r["range_m"] is not None) == (r["surface_enu"] is not None),
             "unpaired range or surface point")
        if r["returned"]:
            must(len(r["surface_enu"]) == 3 and all(math.isfinite(n) for n in r["surface_enu"])
                 and 0 < r["range_m"] < math.inf, "invalid reported point")
        if r["valid"]:
            err = r["range_m"] - r["reference_m"]
            must(same(r["signed_m"], err) and same(r["ae_m"], abs(err)) and
                 r["hit05"] == (abs(err) <= .5) and 0 <= r["direction_deg"] <= 180 and
                 0 <= r["visible_xyz_m"] < math.inf, "changed error or threshold")
        else:
            must(not r["hit05"] and r.get("ae_m") is None, "invalid result credited")
        indexed[k] = r
    must(indexed.keys() == members.keys(), "not all opportunities were scored")
    return [indexed[k] for k in members]


def describe(rows):
    obs = [r for r in rows if r["class"] == "observable"]
    valid = [r for r in obs if r["valid"]]
    out = judge.metrics(rows)
    out.update(total=len(rows),
               hit05_rate=out["hit05"]/len(obs) if obs else None,
               no_box=sum(not r["detected"] for r in obs),
               wrong_box=sum(r["detected"] and not r["matched"] for r in obs),
               no_range=sum(r["matched"] and not r["returned"] for r in obs),
               above05=len(valid)-out["hit05"],
               invalid_ref=sum(r["class"] == "unverified" for r in rows),
               returns=sum(r["returned"] for r in obs),
               p95_xyz=judge.stat(valid,"visible_xyz_m",.95),
               largest_m=max((r["ae_m"] for r in valid), default=None),
               source=dict(Counter(r["source"] for r in valid)),
               gross_cny=sum(round((r.get("model_cny") or 0)*1e7) for r in rows)/1e7,
               model_s=sum(r.get("model_s") or 0 for r in rows),
               total_shift_m=sum(r.get("shift_m") or 0 for r in rows))
    must(out["N"] == sum(out[k] for k in ("no_box","wrong_box","no_range","above05","hit05")),
         "unexplained loss")
    return out


def interval(array):
    use = array[np.isfinite(array)]
    return np.quantile(use, [.025, .975]).tolist() if len(use) else None


class ClusterBootstrap:
    """All methods share draws of whole objects, including empty strata."""

    def __init__(self, members, draws=N_BOOT):
        labels = sorted({x["object"] for x in members.values()})
        self.label = {v: j for j, v in enumerate(labels)}
        rand = np.random.default_rng(SEED)
        self.weights = rand.multinomial(len(labels), [1./len(labels)]*len(labels), size=draws)

    def run(self, rows):
        values = np.zeros((len(self.label), 5), dtype=float)
        for r in rows:
            if r["class"] == "observable":
                values[self.label[r["object"]]] += (
                    1, r["matched"], r["valid"], r["hit05"], r.get("ae_m", 0.) or 0.)
        n, d, m, hit, err = (self.weights @ values).T
        with np.errstate(divide="ignore", invalid="ignore"):
            return dict(rate=m/n, matched_rate=d/n, conditional=m/d,
                        hit05_rate=hit/n, mae=err/m)


def pairs(first, second, bs_a, bs_b, boot):
    both = []
    must(len(first) == len(second), "different sample sizes")
    for a, b in zip(first, second):
        must(a["id"] == b["id"] and a["class"] == b["class"], "unpaired")
        if a["class"] == "observable":
            both.append((a, b))
    result = dict(N=len(both), changes={})
    for key in ("matched", "valid", "hit05"):
        result["changes"][key] = dict(
            gain=sum(b[key] and not a[key] for a,b in both),
            loss=sum(a[key] and not b[key] for a,b in both),
            kept=sum(a[key] and b[key] for a,b in both))
    mutual = [(a,b) for a,b in both if a["valid"] and b["valid"]]
    delta = [b["ae_m"]-a["ae_m"] for a,b in mutual]
    paired = np.zeros((len(boot.label),2))
    for (a,_),diff in zip(mutual,delta):
        paired[boot.label[a["object"]]] += (1,diff)
    count, total = (boot.weights @ paired).T
    paired_ci = interval(total[count > 0]/count[count > 0])
    ma = judge.stat([a for a,_ in both if a["valid"]],"ae_m")
    mb = judge.stat([b for _,b in both if b["valid"]],"ae_m")
    result.update(both_valid=len(mutual), common_mae_delta_m=float(np.mean(delta)) if delta else None,
                  common_mae_delta_ci=paired_ci, common_draws=int((count > 0).sum()),
                  own_mae_delta_m=(mb-ma if ma is not None and mb is not None else None),
                  delta_ci={name:interval(bs_b[name]-bs_a[name]) for name in bs_a})
    return result


def strata(rows, members):
    def distance(x):
        return "0–3" if x <= 3 else "3–6" if x <= 6 else "6–12" if x <= 12 else "12–20"

    def area(x):
        return "64–255" if x < 256 else "256–1023" if x < 1024 else "1024–4095" if x < 4096 else "4096+"

    tables = {}
    for r in rows:
        item = members[r["id"]]
        if r["class"] != "observable":
            continue
        for kind, label in (("distance", distance(item["surface"])), ("size", area(item["pixels"])),
                            ("channel",r["channel"]), ("object",r["object"])):
            tables.setdefault((kind,str(label)),[]).append(r)
    return [dict(dimension=kind, level=label, **describe(group))
            for (kind, label), group in sorted(tables.items())]


def write_table(out, data):
    fields = [k for k,x in data[0].items() if not isinstance(x,(dict,list))]
    with out.open("x", encoding="utf-8-sig", newline="") as f:
        w = csv.DictWriter(f, fields, extrasaction="ignore")
        w.writeheader()
        w.writerows(data)


def report(root, output, sources, contrasts=(), pins=None):
    group, members = cohort(root)
    capture = root/"capture.jsonl"
    capture_sha = sha256(capture.read_bytes()).hexdigest() if capture.is_file() else None
    if group != "D":
        must(pins is not None and capture_sha, "independent input pins required for holdout")
    boot = ClusterBootstrap(members)
    methods, statistics, splits, values, hashes = {}, {}, [], {}, {}
    for label, path, mode in sources:
        must(re.fullmatch(r"[A-Za-z0-9_.+-]+",label) and label not in methods, "bad display label")
        raw = path.read_bytes()
        methods[label] = rows = check_rows(json.loads(raw), members, mode)
        hashes[label] = dict(source_sha=sha256(raw).hexdigest(), mode=mode)
        values[label] = boot.run(rows)
        data = describe(rows)
        data.update(ci={k:interval(v) for k,v in values[label].items()})
        data["descriptive_thresholds"] = bool(group != "D" and data["N"] >= 60
            and data["invalid_ref"] == 0 and data["rate"] >= .95 and data["mae"] <= .5)
        statistics[label] = data
        splits.extend(dict(method=label, **entry) for entry in strata(rows, members))
    if pins is not None:
        must(pins == dict(capture_sha=capture_sha,plan_sha=judge.FROZEN[group],inputs=hashes),
             "archive not matched to independent pins")
    must(set(REQUIRED).issubset(methods), "all R0 to R7 are required")
    for m in REQUIRED:
        must(hashes[m]["mode"] == m, "baseline alias")
        for base, other in zip(methods["R0"], methods[m]):
            if m == "R6":
                must(other.get("base") == "R3" and
                     (base["detector"],base["ledger_id"]) ==
                     (other["initial_detector"],other["initial_ledger_id"]),
                     "unpaired first call of active method")
            else:
                must(not other.get("second_look"), "unexpected extra view in static baseline")
                must(all(base[k] == other[k] for k in ("box", "ledger_id", "digest", "detector")),
                     "unpaired primary detections")
    comparisons = []
    for a,b in [("R0",m) for m in REQUIRED[1:]]+list(contrasts):
        comparisons.append(dict(previous=a,method=b,
                                **pairs(methods[a],methods[b],values[a],values[b],boot)))
    result = dict(group=group, plan_sha=judge.FROZEN[group], capture_sha=capture_sha,
                  externally_pinned=pins is not None, inputs=hashes, seed=SEED, draws=N_BOOT,
                  categories=Counter(x["category"] for x in members.values()),
                  summary=statistics, pairs=comparisons, strata=splits)
    payload = json.dumps(result, ensure_ascii=False, sort_keys=True, indent=2, allow_nan=False)
    output.mkdir(parents=True,exist_ok=False)
    write_table(output/"methods.csv",[dict(method=k,**v) for k,v in statistics.items()])
    if splits:
        write_table(output/"strata.csv", splits)
    write_table(output/"pairs.csv", [dict(
        previous=p["previous"],method=p["method"],both_valid=p["both_valid"],
        common_mae_delta_m=p["common_mae_delta_m"], common_draws=p["common_draws"],
        common_mae_delta_lo=(p["common_mae_delta_ci"] or [None,None])[0],
        common_mae_delta_hi=(p["common_mae_delta_ci"] or [None,None])[1],
        own_mae_delta_m=p["own_mae_delta_m"],
        **{stat+"_"+key:value for stat,block in p["changes"].items() for key,value in block.items()},
        **{("own_mae_delta" if stat=="mae" else stat+"_delta")+"_"+tail:value for stat,band in p["delta_ci"].items()
           for tail,value in zip(("lo","hi"),band or (None,None))}) for p in comparisons])
    (output/"analysis.json").write_text(payload,encoding="utf-8")
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root",type=Path)
    p.add_argument("output",type=Path)
    p.add_argument("--group", nargs=3, action="append", metavar=("LABEL","ROWS","MODE"),required=True)
    p.add_argument("--pair",nargs=2,action="append",default=[])
    p.add_argument("--pins",type=Path)
    args = p.parse_args()
    result = report(args.root,args.output,[(tag,Path(f),mode) for tag,f,mode in args.group],
                    args.pair,judge.read(args.pins) if args.pins else None)
    for label,s in result["summary"].items():
        print(label,s["N"],s["matched"],s["M"],s["hit05"],s["mae"],s["p95"])


if __name__ == "__main__":
    main()
