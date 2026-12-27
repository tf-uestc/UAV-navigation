"""Descriptive checks after the main results. No new candidate selection or tuning."""
import numpy as np

from .rear import require
from .summarize import METRICS, cluster, export, read


def contrasts():
    scans = read(METRICS/"scans.json")
    guarded = {(r["group"],r["key"],r["step"]):r for r in read(METRICS/"guard.json")}
    for r in scans:
        g = guarded[r["group"],r["key"],r["step"]]
        for arm in ("rank","B10","B11"):
            d = {k:r[k] for k in ("key","step","group","first","split","pre_move")}
            d["arm"] = arm
            if r["pre_move"]:
                d["short"] = g["short"] if arm=="B11" else r[arm+"_short"]
                d["changed"] = g["changed"] if arm=="B11" else 1-r[arm+"_same"]
                for k in ("heavy","light","gain","cost","distance"):
                    require(g["base_"+k] == r["B9_"+k],"nominal comparator differs")
                    d[k] = (g[k] if arm=="B11" else r[arm+"_"+k])-r["B9_"+k]
            yield d


def summarize(all_rows):
    for arm in ("rank","B10","B11"):
        all_arm = [r for r in all_rows if r["arm"]==arm]
        moves = [r for r in all_arm if r["pre_move"]]
        filters = dict(moving=moves, changed=[r for r in moves if r["changed"]],
                       shorter=[r for r in moves if r["short"]],
                       changed_full=[r for r in moves if r["changed"] and not r["short"]],
                       single_initial=[r for r in moves if not r["first"] or r["group"]=="A4-90"],
                       subsequent=[r for r in moves if not r["first"]], all_states=all_arm)
        for scope, data in filters.items():
            if not data:
                continue
            # Zero intervention effect for a shared non-motion. This is not a zero safety score.
            paired = cluster(data,lambda r:r.get("heavy",0.))
            keys = sorted({r["key"] for r in data},key=int)
            task = np.array([np.mean([r.get("heavy",0.) for r in data if r["key"]==k]) for k in keys])
            deleted = (task.sum()-task)/(len(keys)-1) if len(keys)>1 else [None]
            if scope=="all_states":
                yield dict(arm=arm,scope=scope,**paired,min_loo=min(deleted),max_loo=max(deleted))
                continue
            counts = {}
            for k in ("heavy","gain","cost","distance"):
                counts[k+"_higher"] = sum(r[k]>1e-8 for r in data)
                counts[k+"_lower"] = sum(r[k]<-1e-8 for r in data)
            joint = sum(r["heavy"]>0 and r["gain"]>=0 and r["cost"]<=0 for r in data)
            yield dict(arm=arm,scope=scope,**paired,min_loo=min(deleted),max_loo=max(deleted),
                       joint=joint,**counts)


def main():
    data = export("route-deltas",contrasts())
    result = export("sensitivity",summarize(data))
    print("sensitivity",len(data),len(result))


if __name__ == "__main__":
    main()
