"""Matched cluster estimates. A task, not an angle, image, step or strategy, gets a vote."""
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np

from benchmarks.replay.dataset import catalog, digest, read, save, table
from .rear import ARMS, ROOT, require
from .stops import RULES

OUT = ROOT/"round2"
METRICS = OUT/"metrics"
SEED = 20261227


def export(name, data):
    rows = list(data)
    save(METRICS/(name+".json"), rows)
    table(METRICS/(name+".csv"), rows)
    return rows


def cluster(rows, fn):
    groups = defaultdict(list)
    for r in rows:
        value = fn(r)
        if value is not None:
            groups[r["key"]].append(value)
    counts = [len(values) for values in groups.values()]
    if not counts:
        return dict(n=0, tasks=0, estimate=None, low=None, high=None)
    x = np.array([np.mean(groups[k]) for k in sorted(groups,key=int)])
    rng = np.random.default_rng(SEED)
    boot = x[rng.integers(len(x), size=(10000,len(x)))].mean(axis=1)
    return dict(n=sum(counts), tasks=len(x), estimate=float(x.mean()),
                low=float(np.percentile(boot,2.5)), high=float(np.percentile(boot,97.5)))


def strata(data, groups, stage=False):
    yield "all", data
    for group in groups:
        yield group, [r for r in data if r["group"] == group]
    for split in ("development","reserved"):
        yield split, [r for r in data if r["split"] == split]
    if stage:
        for first in [True,False]:
            yield "initial" if first else "later", [r for r in data if r["first"] == first]
        for group in groups:
            for split in ("development","reserved"):
                yield group+"."+split, [r for r in data if r["group"] == group and r["split"] == split]


def scans():
    for e in catalog(Path(".."), Path("outside/UAV-ON-data")):
        if not e.group.endswith("-90"):
            continue
        name = e.slug+".json"
        a, b = [read(OUT/"rear"/phase/name) for phase in ("pre","post")]
        hint = read(OUT/"opportunity"/name)
        require(a["version"] == b["version"] and a["source"] == b["source"] and
                digest(a["records"]) == b["parent"], "pre seal")
        require(len(a["records"]) == len(b["records"]) == len(hint), "length mismatch")
        for i, (u,v,h) in enumerate(zip(a["records"], b["records"], hint)):
            require(u["step"] == v["step"] == h["step"] and
                    u["depth_frames"] == 4 and v["depth_frames"] == 5 and
                    v["offset"] == u["offset"]+6, "pose pairing")
            require(abs(u["clearance"]-h["pre"]["clear"]) < 1e-5, "independent reconstruction")
            r = dict(key=e.key, group=e.group, split=e.split, step=u["step"], first=i == 0,
                     offset=u["offset"], grid_same=not v["grid_diff"], extra_walls=h["extra_walls"])
            for stage, s in (("pre",u),("post",v)):
                for k in ("free_m2","wall_m2","clearance","sites","seen_m2","build_ms"):
                    r[stage+"_"+k] = s[k]
                if not s["wall_m2"]:
                    # An empty distance transform uses a large finite sentinel.
                    r[stage+"_clearance"] = None
                d = s["decisions"]["B9"]
                r[stage+"_type"] = d["action"]["kind"]
                r[stage+"_move"] = int(d["action"]["kind"] == "visit")
                r[stage+"_moves"] = s["directions"].get("admitted",0)
                r[stage+"_loop"] = d["loop"]
                r[stage+"_valid"] = d["feasible"]
                for key in ("origin","endpoints","segment","open"):
                    r[stage+"_"+key] = h["pre" if stage=="pre" else "later"]["reason"] == key
            for k in ("sensor_only","paid"):
                r[k] = int(v[k]["action"]["kind"] == "visit")
            r["possible"] = h["pre"]["possible"]
            r["affordable"] = h["pre"]["affordable"]
            r["conflict"] = not r["possible"] and any([r["pre_moves"], r["post_moves"], r["pre_move"],
                                                          r["sensor_only"], r["paid"], r["post_move"]])
            for arm in ARMS:
                rec = u["decisions"][arm]
                r[arm+"_ms"] = rec["ms"]
                if not r["pre_move"]:
                    continue
                audit = rec["audit"]
                after = v["recheck"][arm]
                r[arm+"_full"] = int(audit["heavy"] == 1)
                r[arm+"_same"] = int(audit["commands"] == u["decisions"]["B9"]["audit"]["commands"])
                r[arm+"_short"] = int(rec.get("selected",{}).get("shortened",False))
                r[arm+"_retained"] = int(after["valid"])
                r[arm+"_failure"] = None if after["valid"] else after["reason"]
                for key in ("heavy","light","distance","gain","cost","margin"):
                    r[arm+"_"+key] = audit[key]
                if not u["wall_m2"]:
                    r[arm+"_margin"] = None
            yield r


def route_results(groups):
    for stage, part in groups:
        valid = [r for r in part if r["pre_move"]]
        for metric in ("heavy","light","full","gain","distance","cost","retained","ms","margin"):
            for arm in ARMS:
                a, b = arm+"_"+metric, "B9_"+metric
                paired = [r for r in valid if r[a] is not None and r[b] is not None]
                result = cluster(paired, lambda r: r[a]-r[b])
                mean = cluster(paired, lambda r: r[a])["estimate"]
                yield dict(stratum=stage, arm=arm, metric=metric, mean=mean, **result)


def transitions(groups):
    for stage, part in groups:
        visit = [r for r in part if r["pre_move"]]
        look = [r for r in part if r["pre_type"] == "look"]
        for metric in ("sensor_only","paid","post_move"):
            opened = sum(r[metric] for r in part if not r["pre_move"])
            lost = sum(not r[metric] for r in visit)
            yield dict(stratum=stage, outcome=metric, before=len(visit), after=sum(r[metric] for r in part),
                       opened=opened, lost=lost, looks=len(look), look_move=sum(r[metric] for r in look),
                       **cluster(part, lambda r: r[metric]-r["pre_move"]))
        for metric in ("free_m2","seen_m2","wall_m2"):
            yield dict(stratum=stage, outcome=metric,
                       **cluster(part, lambda r: r["post_"+metric]-r["pre_"+metric]))
        for metric in ("post_move","sensor_only"):
            yield dict(stratum=stage, outcome="look_"+metric, **cluster(look, lambda r: r[metric]))
        yield dict(stratum=stage, outcome="turn_budget", **cluster(part, lambda r: r["paid"]-r["sensor_only"]))
        yield dict(stratum=stage, outcome="heading", **cluster(part, lambda r: r["post_move"]-r["paid"]))


def blocked(groups):
    for stage, part in groups:
        for base in ("all","look","visit","halt"):
            sub = [r for r in part if base == "all" or r["pre_type"] == base]
            for opp in ("all","open","origin","segment","endpoints"):
                hits = [r for r in sub if opp == "all" or r["pre_"+opp]]
                if not hits:
                    continue
                yield dict(stratum=stage, pre=base, condition=opp, n=len(hits),
                           post=sum(r["post_move"] for r in hits), sensor=sum(r["sensor_only"] for r in hits),
                           violations=sum(r["conflict"] for r in hits),
                           loops=sum(r["pre_loop"] for r in hits),
                           paths=sum(r["pre_moves"] > 0 for r in hits),
                           post_paths=sum(r["post_moves"] > 0 for r in hits))


def stop_results(data):
    for stage, part in strata(data, ("A4","D4","A4-90","D4-90")):
        correct = [r for r in part if r["correct"] and not r["missing"]]
        false = [r for r in part if not r["correct"] and not r["missing"]]
        for rule in RULES:
            row = dict(stratum=stage, rule=rule, n=len(part), tasks=len(set(r["key"] for r in part)),
                       missing=len(part)-len(correct)-len(false), right=len(correct), wrong=len(false),
                       kept=sum(r[rule] for r in correct), blocked=sum(not r[rule] for r in false))
            for name, group in (("keep", correct),("block", false)):
                for k, v in cluster(group, lambda r:r[rule] if name=="keep" else not r[rule]).items():
                    row[name+"_"+k] = v
            yield row


def main():
    data = export("scans", scans())
    require(len(data) == 469 and len(set(r["key"] for r in data)) == 51, "incomplete")
    groups = list(strata(data, ("A4-90","D4-90"), True))
    export("routes", route_results(groups))
    export("transitions", transitions(groups))
    export("blocked", blocked(groups))
    export("verification", stop_results(read(METRICS/"stops.json")))
    print("maps, H8 exceptions", sum(r["grid_same"] for r in data), sum(r["conflict"] for r in data))
    print("states", dict(Counter(r["pre_type"] for r in data)))


if __name__ == "__main__":
    main()
