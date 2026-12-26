"""Join preflight, extra arms, cost ledger and causal limits on search decisions."""
import json
import re
from analysis_utils import ROOT, by, mean, emit, read, paired, wilson
from paired_results import evaluate, costs, score

DIR=ROOT/"jetson"
RAW=DIR/"raw"
OUT=DIR/"summary"


def preflight():
    for name,v in (("smoke","B0"),("smoke-room","B0"),("pilot-B8","B8")):
        base=RAW/name
        folder=next(base.rglob("flight.json")).parent.parent
        calls=list(costs(folder,name))
        j=read(folder/"run"/"flight.json")
        elapsed=int((base/"end").read_text())-int((base/"start").read_text())
        tag=dict(trial=name,variant=v,revision=(base/"revision").read_text().strip(),wall_s=elapsed,
                 calls=len(calls),tokens=sum(r["tokens"] for r in calls),cny=sum(r["charge"] for r in calls))
        if name=="smoke":
            contact=read(folder/"physics-contacts.json")
            yield dict(**tag,scene="warehouse",condition="clear",seed=241,success=j["passed"],
                       landed=j["grounded"],no_collision=contact["passed"],elapsed_s=None,
                       path_m=None,error_m=j["object_error"],entered=None,reason="warehouse_single_move")
            continue
        scene=folder.parents[2].name
        seed=int(folder.name[5:])
        condition=folder.parent.name.split("-")[0]
        s=score(folder,"A",condition,"left",seed,int((base/"rc").read_text()),scene=scene)
        r=s["row"]
        yield dict(**tag,scene=scene,condition=condition,seed=seed,success=r["success"],landed=r["landed"],
                   no_collision=r["no_collision"],elapsed_s=r["elapsed_s"],path_m=r["path_length_m"],
                   error_m=r["target_error_m"],entered=r["entered"],
                   reason=" ".join(k for k,v in s["checks"].items() if not v) or "passed")


def additional():
    dev,calls,track,events=[],[],[],[]
    trials=[]
    verified={s[66:].split("/")[0] for receipt in DIR.glob("*.verified")
              for s in receipt.with_suffix(".sha256").read_text().splitlines()
              if re.match(r"extra\d{2}-B3-t\d+/", s[66:])}
    for name in sorted(verified):
        trials.append(evaluate(RAW/name,dev,calls,track,events))
    emit(OUT/"extra_attempts",trials)
    extra=[r for r in trials if r["status"]!="infrastructure"]
    assert len(extra)==8 and {t["pair"] for t in extra}==set(range(7,15))
    matched=[s for s in read(OUT/"graded.json") if 7<=s["pair"]<=14]+extra
    for _,g in by(matched,"pair").items():
        assert len({t["variant"] for t in g})==len(g)==3
        assert len({(t["seed"],t["scene"],t["condition"],t["layout"],t["git"]) for t in g})==1
    emit(OUT/"triples",sorted(matched,key=lambda s:(s["pair"],s["variant"])))
    emit(OUT/"extra_resources",dev)
    emit(OUT/"extra_calls",calls)
    emit(OUT/"extra_evidence",events)
    emit(OUT/"extra_trajectories",track)
    results=[]
    compare=[]
    for variant,g in sorted(by(matched,"variant").items()):
        n=sum(r["success"] for r in g)
        results.append(dict(variant=variant,trials=len(g),success=n,**wilson(n,len(g)),
                            **{k:mean(r[k] for r in g) for k in ("elapsed_s","path_length_m","vlm_calls","covered","cpu","gpu")},
                            **{k:sum(r[k] for r in g) for k in ("escaped","recovered","rank_changes","landed","no_collision")}))
    for v in ("B3","B8"):
        names=("B0",v)
        for metric in ("success","elapsed_s","path_length_m","vlm_calls"):
            x=[[r[metric] for r in sorted(matched,key=lambda r:r["pair"]) if r["variant"]==name] for name in names]
            compare.append(dict(variant=v,metric=metric,**paired(*x,binary=metric=="success")))
    emit(OUT/"triple_totals",results)
    emit(OUT/"triple_deltas",compare)
    print([(r["variant"],r["success"]) for r in results])
    return trials


def decisions(records):
    for tr in records:
        folder=RAW/tr["trial"]
        run=next(folder.rglob("flight.json")).parent
        flight=read(run/"flight.json")
        for step in flight["steps"]:
            p=run/("step-%02d"%step["index"])
            if not (p/"decision.json").is_file():
                continue
            d=read(p/"decision.json")
            a=read(p/"adaptive.json") if (p/"adaptive.json").exists() else {}
            decision=d["decision"]
            options=a.get("candidates",[])
            proposed=decision.get("site")
            status=next((c["reason"] for c in options if c["site"]==proposed),None)
            choice=step.get("choice") or {}
            selected=a.get("action",{}).get("site")
            yield dict(trial=tr["trial"],variant=tr["variant"],pair=tr["pair"],step=step["index"],
                       elapsed=step["t"],target=int(bool(d["target"])),proposed=proposed,
                       screened=len(options),feasible=sum(c["feasible"] for c in options),
                       preferred_check=status,action=a.get("action",{}).get("kind"),
                       chosen=selected,executed_choice=choice.get("id"),events=" ".join(a.get("events",[])),
                       switched=int(selected is not None and selected!=proposed),plan_ms=a.get("ms"))


def accounts():
    entries=[json.loads(s) for s in (RAW/"budget.jsonl").read_text().splitlines()]
    tags=by(entries,"tag")
    rows=[]
    for base in sorted([*RAW.glob("pair*"),*RAW.glob("extra*"),RAW/"pilot-B8",RAW/"smoke",RAW/"smoke-room"]):
        if not base.is_dir():
            continue
        folder=next(base.rglob("provider.jsonl")).parent
        m=[json.loads(x) for x in (folder/"provider.jsonl").read_text().splitlines()]
        spent=list(costs(folder,base.name))
        settled=[tag for tag in by(m,"tag") if tag in tags and tags[tag][-1]["event"]=="settle"]
        rows.append(dict(trial=base.name,calls=len(spent),settled=len(settled),
                         tokens=sum(t["tokens"] for t in spent),fee=sum(t["charge"] for t in spent),
                         end=int((base/"end").read_text()),start=int((base/"start").read_text())))
    emit(OUT/"costs",rows)
    total=sum(r["fee"] for r in rows)
    actual=entries[-1]["total"]/1e7
    audit=dict(trials=len(rows),wall_s=max(r["end"] for r in rows)-min(r["start"] for r in rows),
               trial_s=sum(r["end"]-r["start"] for r in rows),provider_calls=sum(r["calls"] for r in rows),
               ledger_tags=len(tags),settled_tags=sum(r[-1]["event"]=="settle" for r in tags.values()),
               tokens=sum(r["tokens"] for r in rows),usage_cny=total,ledger_cny=actual,
               reserved_peak=max(r["total"] for r in entries)/1e7)
    emit(OUT/"bill",[audit])
    print(audit)
    if abs(total-actual)>1e-6 or audit["ledger_tags"]!=audit["provider_calls"]:
        raise ValueError("review ledger and call receipts")


if __name__=="__main__":
    import sys
    tests=emit(OUT/"preflight",preflight())
    print([(r["trial"],r["success"]) for r in tests])
    trials=read(OUT/"graded.json")
    if "--primary" not in sys.argv:
        trials+=additional()
    ds=emit(OUT/"decisions",decisions(trials))
    print(len(ds),sum(d["switched"] for d in ds))
    if "--primary" not in sys.argv:
        accounts()
