"""H13 verification with a separate denominator for the identified failure."""
import gzip
import json
from collections import Counter

from .rear import require
from .summarize import OUT, METRICS, read, save, export, cluster
from .closed_summary import ACT,verify_trace,receipt
from .edge_trial import DEV, START, sim
from .visibility_check import examine


def statistics(rows):
    for scope in ("all",*sim.FAMILIES):
        for condition in (False,True):
            sub=[r for r in rows if (scope=="all" or r["family"]==scope) and r["noisy"]==condition]
            b9={r["key"]:r for r in sub if r["arm"]=="B9"}
            b12=[r for r in sub if r["arm"]=="B12"]
            for k in ("fraction","near","contact","actions","forward","looks","scans","vetoes"):
                a=cluster(list(b9.values()),lambda r:r[k])["estimate"]
                b=cluster(b12,lambda r:r[k])["estimate"]
                d=cluster(b12,lambda r:r[k]-b9[r["key"]][k])
                yield dict(family=scope,noisy=condition,metric=k,b9=a,b12=b,**d,
                           higher=sum(r[k]>b9[r["key"]][k] for r in b12),
                           lower=sum(r[k]<b9[r["key"]][k] for r in b12))


def main():
    with gzip.open(OUT/"checks/edge.json.gz","rt") as f:
        result=json.load(f)
    original=receipt(OUT/"checks/paired.json.gz")
    require(result["meta"]["simulator"] == original["provenance"]["script"],"simulator changed")
    dev=result["rows"][:2]
    rows=result["rows"][2:]
    require([r["arm"] for r in dev]==["B9","B12"] and all(r["key"]==DEV for r in dev),"development")
    old=next(r for r in original["rows"] if r["key"]==DEV and not r["noisy"] and r["arm"]=="B9")
    require(dict(old,vetoes=0)==dev[0] and old["contact"],"original mismatch")
    expected=[(START+i,sim.FAMILIES[i//16],n,arm) for i in range(48)
              for n in (False,True) for arm in ("B9","B12")]
    require([(r["key"],r["family"],r["noisy"],r["arm"]) for r in rows]==expected,"pairing")
    for r in result["rows"]:
        verify_trace(r)
        require(r["vetoes"]>=0 and (r["arm"]=="B12" or not r["vetoes"]),"veto counter")
    for i in range(0,len(rows),4):
        require(len({(r["scene"],r["hidden"],r["initial"]) for r in rows[i:i+4]})==1,"unpaired map")
    details=[next(examine(rows[i:i+4])) for i in range(0,len(rows),4)]
    demo=next(examine(dev))
    save(METRICS/"edge-demo.json",dev)
    export("edge-main",[{k:v for k,v in r.items() if k!="trace"} for r in rows])
    export("edge-stats",statistics(rows))
    save(METRICS/"edge-traces.json",[r["trace"] for r in rows])
    cases=[]
    for r in rows:
        if not r["contact"]:
            continue
        boxes,yaw,noise=sim.scene(r["key"],r["family"])
        p=[0.,0.,10.,yaw]
        for i,(*_,code) in enumerate(r["trace"]):
            cmd=[ACT[c] for c in code]
            nominal=sim.motion(p,cmd,None,boxes)
            actual=sim.motion(p,cmd,noise[i] if r["noisy"] else None,boxes)
            if actual[-1]:
                cases.append(dict(arm=r["arm"],key=r["key"],index=i,commands=code,
                                  trace=sim.sha(r["trace"]),nominal_contact=nominal[-1],
                                  actual_contact=actual[-1]))
            p=actual[0]
    save(METRICS/"edge-incidents.json",cases)
    verified=dict(n=len(rows),elapsed=result["elapsed"],meta=result["meta"],demo=demo,
                  views=sum(s["views"] for s in details),actions=sum(r["actions"] for r in rows),
                  contacts=sum(r["contact"] for r in rows),reasons=dict(Counter(r["reason"] for r in rows)))
    save(METRICS/"edge-check.json",verified)
    print(verified["n"],"independent outcomes",verified["views"],"views",verified["contacts"],"contacts")


if __name__=="__main__":
    main()
