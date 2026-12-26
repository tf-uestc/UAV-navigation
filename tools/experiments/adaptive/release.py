"""Keep each geometry audit separate, including adverse and diagnostic-only variants."""
import argparse
from analysis_utils import ROOT, emit, group_split, by, read, rows
from stats import summarize, intervals, compare, single, stratified
from navigation_core.exploration.adaptive import VARIANTS


def aggregate(out, methods, tasks):
    assert len(methods)==359*len(VARIANTS)
    assert len({(r["episode"],r["step"],r["variant"]) for r in methods})==len(methods)
    sums=emit(out/"variants",(dict(split=s,variant=v,**summarize(b))
                              for s,x in group_split(methods) for v,b in by(x,"variant").items()))
    emit(out/"intervals",intervals(sums))
    per_task=emit(out/"task_variants",single(methods))
    emit(out/"paired",compare(per_task))
    emit(out/"stratified",stratified(methods,tasks))
    emit(out/"final_recovery",[r for r in methods if r["empty"] or r["rejected"]])
    emit(out/"stop_decisions",[r for r in methods if r["base_kind"]=="stop"])
    emit(out/"success_regression",[r for r in per_task if r["success"]])
    contacts=[]
    for v,grp in by(methods,"variant").items():
        for stage,p in (("first",[r for r in grp if r["step"]=="step-000"]),("all",grp)):
            first=[next((r for r in e if r["move"]),None) for e in by(p,"episode").values()]
            first=[x for x in first if x]
            contacts.append(dict(variant=v,stage=stage,proposals=len(first),
                                 first_ok=sum(r["first_ok"] for r in first),move_ok=sum(r["move_ok"] for r in first),
                                 **{k:sum(r["kind"]==k for r in p)
                                    for k in ("visit","approach","ascend","descend","halt","stop","look","check")}))
    emit(out/"first",contacts)
    return sums


def prefix(source):
    for variant,records in by(list(rows(source/"summary.csv")),"variant").items():
        assert len(records)==51
        for scope,part in [("all",records)]+list(by(records,"split").items()):
            finish=[r for r in part if r["exact"]=="1"]
            yield dict(variant=variant,split=scope,trials=len(part),same=len(finish),
                       ok_same=sum(int(r["success"]) for r in finish),old_success=sum(int(r["success"]) for r in part),
                       terminal_extension=sum("beyond end" in r["issue"] for r in part),
                       action_diff=sum("action divergence" in r["issue"] for r in part),
                       observation_diff=sum("pose or instruction" in r["issue"] for r in part),
                       matched_calls=sum(int(r["calls"]) for r in part),matched_commands=sum(int(r["matched"]) for r in part))


def main(versions):
    metrics=ROOT/"metrics"
    stack=[dict(version="frozen",**s) for s in read(metrics/"variants.json")]
    tasks=[e for t in (ROOT/"diagnostics/records").glob("*.json") for e in read(t)["episodes"] if e["group"]=="A4"]
    base={}
    for v in versions:
        out=metrics/v
        source=ROOT/"experiments"/v
        records=[r for p in sorted((source/"episodes").glob("*.json")) for r in read(p)["decisions"]]
        for r in records:
            if r["variant"]=="B0":
                assert r["actions"]==base.setdefault((r["episode"],r["step"]),r["actions"])
        sums=aggregate(out,records,tasks)
        stack.extend(dict(version=v,**s) for s in sums)
        if (ROOT/f"replay/{v}-prefix/summary.csv").exists():
            emit(out/"prefix",prefix(ROOT/f"replay/{v}-prefix"))
        for s in sums:
            if s["split"]=="all" and s["variant"] in ("B0","B8","B9"):
                print(v,s["variant"],s["move_ok"],s["repair"],s["escape"],s["looks"],s["positive_changed"])
    emit(metrics/"versions",stack)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("versions",nargs="*",default=["corner-audit","sensor","anchor"])
    main(p.parse_args().versions)
