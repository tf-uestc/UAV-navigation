"""Cross-check results from independent reruns and embedded replay receipts."""
import argparse
from hashlib import sha256

import numpy as np

from benchmarks.replay.dataset import read, rows, save
from .rear import ROOT, require
from .summarize import METRICS, OUT, cluster, export


def same(row, ref):
    return all(ref[k] == ("" if v is None else str(v)) for k,v in row.items())


def arm_prefix():
    raw = read(OUT/"checks/arm.json")
    local = {r["episode"]:r for r in rows(OUT/"prefix/summary.csv")}
    terminal = {r["key"]:r["decisions"]["B10"].get("selected") for r in read(METRICS/"terminals.json")}
    records = raw["results"]
    require(len(local)==len(records)==51 and {d["row"]["episode"] for d in records} == set(local),"device rows")
    for d in records:
        key = d["row"]["episode"]
        require(same(d["row"],local[key]),"prefix drift")
        require(raw["source"] == local[key]["git"],"version")
        require(d["selected"] == terminal.get(key),"device ranking")
    return dict(n=len(records), platform=raw["machine"], cv=raw["cv"], numpy=raw["numpy"],
                raster=raw["raster"], seconds=sum(r["seconds"] for r in records),
                choices=sum(r["selected"] is not None for r in records))


def prefixes():
    orig = {r["episode"]:r for r in rows(ROOT/"replay/anchor-prefix/summary.csv") if r["variant"]=="B9"}
    checks = []
    for arm, loc in (("B9",None),("B10","prefix"),("B11","prefix11")):
        data = list(rows(OUT/loc/"summary.csv")) if loc else list(orig.values())
        require(len(data)==len(orig)==51 and set(orig)=={r["episode"] for r in data},"pairing")
        for r in data:
            ref = orig[r["episode"]]
            require(all(r[k]==ref[k] for k in ref if k not in ("variant","git","events")),"changed prefix")
            require(arm==r["variant"],"arm")
            if int(r["success"]):
                require(int(r["exact"])==1,"changed success")
        checks.append(dict(arm=arm,git=data[0]["git"],n=len(data),matched=sum(int(r["matched"]) for r in data),
                           calls=sum(int(r["calls"]) for r in data),exact=sum(int(r["exact"]) for r in data),
                           preserved=sum(int(r["success"]) for r in data),
                           visit=sum(r["proposed"]=="visit" and r["exact"]=="0" for r in data),
                           look=sum(r["proposed"]=="look" and r["exact"]=="0" for r in data),
                           changes=sum("robust_reselection" in r["events"] for r in data)))
    export("prefix-crosscheck",checks)
    return checks


def all_choices():
    guard = read(METRICS/"guard.json")
    b11 = {(r["group"],r["key"],r["step"]):r for r in guard}
    require(len(guard)==len(b11)==491,"guard keys")
    result = {}
    def join(g,k,rec):
        ix = (g,k,rec["step"])
        a, b = rec["decisions"]["B10"],b11[ix]
        require(a["action"]["kind"]==b["kind"],"nonvisit drift")
        if not a["audit"]:
            return
        result[ix+("B10",)] = (a["action"],a["audit"]["commands"])
        result[ix+("B11",)] = (b["choice"],b["commands"])
        require(b["cost"] <= b["base_cost"] and b["gain"] >= b["base_gain"],"constraint breach")
    for r in read(METRICS/"terminals.json"):
        join("A4",r["key"],r)
    for f in sorted((OUT/"rear/pre").glob("CabinLake-*.json")):
        group,k = f.stem[len("CabinLake-"):].rsplit("-",1)
        for obs in read(f)["records"]:
            join(group,k,obs)
    require(len(result)==596,"actions")
    return result


def timing(records,expected,device=False):
    keys = set()
    for row in records:
        k = tuple(row[x] for x in ("group","key","step","arm"))
        require(k not in keys and k in expected,"ranking pair")
        keys.add(k)
        action,commands = expected[k]
        sel = row["selected"]
        require(sel["actions"]==commands and all(sel[q]==action[q] for q in ("reason","site","route")),
                "command mismatch")
        require(row["full"] == 16*row["options"] and 16 <= row["checked"] <= row["full"],"timing counts")
    require(keys=={k for k in expected if k[0]=="A4" or not device},"missing timings")
    for scope in (["terminal"] if device else ["four","terminal"]):
        for arm in ("B10","B11"):
            sub = [r for r in records if r["arm"]==arm and (r["group"]=="A4")== (scope=="terminal")]
            unit = cluster(sub, lambda r:r["bounded_ms"]-r["full_ms"])
            row = dict(platform="ARM" if device else "PC",scope=scope,arm=arm,
                       full=sum(r["full"] for r in sub),checked=sum(r["checked"] for r in sub),**unit)
            for col in ("full_ms","bounded_ms"):
                for pct in (50,95):
                    row[col+"_p"+str(pct)] = float(np.percentile([r[col] for r in sub],pct))
            yield row


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--pc-only",action="store_true")
    args = p.parse_args()
    check = dict(prefix=prefixes(),arm=arm_prefix())
    expected = all_choices()
    pc = read(OUT/"checks/latency-pc.json")
    result = list(timing(pc["rows"],expected))
    if not args.pc_only:
        from .closed_summary import receipt
        arm = read(OUT/"checks/latency-arm.json")
        result.extend(timing(arm["rows"],expected,True))
        device = receipt(OUT/"checks/pilot-arm.json.gz")
        laptop = receipt(OUT/"pilot/paired.json.gz")
        dp,lp = device["rows"],laptop["rows"]
        check["pilot"] = dict(n=len(dp),matches=sum(a==b for a,b in zip(dp,lp)),arm=device["elapsed"],
                              pc=laptop["elapsed"])
        closed = receipt(OUT/"checks/paired.json.gz")
        require(closed["provenance"]["source"]==check["prefix"][2]["git"],"ARM controller version")
        check["paired"] = len(closed["rows"])
        check["edge"] = read(METRICS/"edge-check.json")
        check["primary_views"] = sum(r["views"] for r in read(METRICS/"coverage-check.json"))
        require(check["primary_views"]==sum(r["scans"] for r in closed["rows"]),"primary coverage")
        check["edge_cases"] = read(METRICS/"edge-incidents.json")
        a, b = [read(OUT/"checks"/("pilot-drift-"+s+".json")) for s in ("arm","pc")]
        require(len(a)==len(b)==len(dp)-check["pilot"]["matches"],"pilot selections")
        for x,y in zip(a,b):
            require(x["k"]==y["k"] and x["i"]==y["i"],"unmatched pilot cases")
            require(x["native"]["commands"]==x["arm"] and y["native"]["commands"]==x["pc"],"native replay")
        check["pilot"].update(reference_agrees=sum(x["reference"]==y["reference"] for x,y in zip(a,b)),
                              native_distance_agrees=sum(x["native"]["clear"]==y["native"]["clear"] for x,y in zip(a,b)))
        check["device_files"] = {p.name:dict(bytes=p.stat().st_size,sha256=sha256(p.read_bytes()).hexdigest())
                                 for p in (OUT/"checks").glob("*")
                                 if p.name in ("arm.json","paired.json.gz","pilot-arm.json.gz","latency-arm.json",
                                               "edge.json.gz","pilot-drift-arm.json")}
    export("timing",result)
    scans = read(METRICS/"scans.json")
    check["scan"] = dict(n=len(scans),matched=sum(r["grid_same"] for r in scans),
                         exceptions=sum(r["conflict"] for r in scans))
    require(check["scan"]==dict(n=469,matched=469,exceptions=0),"scan checks")
    save(METRICS/"crosscheck.json",check)
    print(len(expected), "selections,",len(result), "timing summaries")


if __name__=="__main__":
    main()
