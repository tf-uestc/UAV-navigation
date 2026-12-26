"""Offline plan, cost scenarios and sealed-run audit for the next 51-task campaign."""
import argparse
import hashlib
import html
import json
from pathlib import Path

from analysis_utils import ROOT, by, emit, mean, paired, read, rows, save, wilson
from benchmarks.common.results import verified
from benchmarks.uav_on.live import ordered
from benchmarks.uav_on.evaluator import evaluate
from benchmarks.uav_on.dataset import selected
from navigation_core.exploration.adaptive import SPEC
from run import make_plan, parser

ARMS=["B0","B9","B8"]
LOCK=Path(__file__).resolve().parents[3]/"docs/adaptive/next/campaign.json"


def plan(data):
    a=parser().parse_args(["--platform","airsim","--scene","CabinLake","--tasks","51","--mode","official4",
                           "--model","qwen3.8-omni-flash","--variants",*ARMS,"--workers","3","--schedule","dynamic",
                           "--data",str(data),"--dry-run"])
    info=make_plan(a)
    if info["annotation"]!="verified":
        raise ValueError("supply the historical validation annotation")
    tasks=selected(a)
    jobs=ordered(tasks,ARMS,a.scene)
    assert len(jobs)==len({r["id"] for r in jobs})==info["total"]==153
    return dict(scene=a.scene,seed=a.seed,mode=a.mode,variants=ARMS,workers=a.workers,ports=info["ports"],
                call_limit=a.call_limit,model=a.model,max_actions=a.max_actions,jobs=jobs,
                adaptive=SPEC,port=a.port,episodes=[str(t["episode_id"]) for t in tasks],
                tasks_sha256=hashlib.sha256(json.dumps(tasks,sort_keys=True).encode()).hexdigest())


def validate_protocol(manifest):
    frozen=read(LOCK)
    # The runtime may decrease concurrency. Match the ordered jobs, not completion order.
    for k in ("scene","mode","seed","model","max_actions","call_limit","port","variants",
              "adaptive","tasks_sha256","episodes","jobs"):
        if manifest.get(k)!=frozen[k]:
            raise ValueError("campaign differs from the frozen protocol: "+k)


def estimate(folder):
    for name,run in (("official4-62","official4/server"),("pano-102","server")):
        log=list(rows(folder/run/"trials.csv"))
        elapsed=max(float(r["ended"]) for r in log)-min(float(r["began"]) for r in log)
        avg=mean(float(r["elapsed_s"]) for r in log)
        for n in [102,153]:
            for scenario,hours in (("wall",elapsed/3600*n/len(log)),("ideal3",avg/3600*n/3)):
                yield dict(source=name,scenario=scenario,old_count=len(log),historical_hours=elapsed/3600,
                           historical_slots=max(int(r["slot"]) for r in log),runs=n,hours=hours,
                           rental_cny=1.14*hours,model_cny=n*mean(float(r["estimated_cny"]) for r in log))


def plot(out,stats):
    svg=['<svg xmlns="http://www.w3.org/2000/svg" width="920" height="350" viewBox="0 0 920 350">',
         '<rect width="920" height="350" fill="#f6f7fa"/>',
         '<g font-family="sans-serif" font-size="19" fill="#183653">',
         '<text x="32" y="38" font-size="24">CabinLake   /   OFFICIAL4     •     SR and Wilson 95% CI</text>']
    for i,r in enumerate(stats):
        y=95+i*80
        left,right=[130+r[k]*570 for k in ("low","high")]
        n=r["n"]
        svg.extend([f'<text x="32" y="{y+6}">{html.escape(r["variant"])}</text>',
                    f'<path stroke="#c7d5e4" d="M130 {y}h570"/>',
                    f'<path stroke-width="6" stroke="#007c7a" d="M{left} {y}H{right}"/>',
                    f'<circle fill="#102e48" cx="{130+570*r["rate"]}" cy="{y}" r="8"/>',
                    f'<text x="712" y="{y+6}">{r["success"]}/{n}   {r["rate"]:.1%}</text>'])
    svg.append('<text x="130" y="316">0%</text><text x="396" y="316">50%</text><text x="655" y="316">100%</text></g></svg>')
    (out/"online.svg").write_text("\n".join(svg),encoding="utf-8")


def audit(folder,out):
    manifest=read(folder/"manifest.json")
    validate_protocol(manifest)
    index={j["id"]:j for j in manifest["jobs"]}
    labels=manifest["variants"]
    if (manifest["mode"]!="official4" or labels!=ARMS or len(index)!=153
            or manifest["scene"]!="CabinLake" or manifest["max_actions"]!=150 or manifest["call_limit"]!=32):
        raise ValueError("not the preregistered protocol")
    if len({(j["episode"],j["policy"]) for j in index.values()})!=153:
        raise ValueError("duplicate episode")
    data=[]
    seen=set()
    for row in rows(folder/"trials.csv"):
        job=index[row["id"]]
        if row["id"] in seen or row["policy"]!=job["policy"] or row["episode_id"]!=job["episode"]:
            raise ValueError("bad job identity")
        seen.add(row["id"])
        rec=folder/row["folder"]
        if folder.resolve() not in rec.resolve().parents:
            raise ValueError("unexpected trial path")
        r=verified(rec,dict(job,n=int(row["attempt"])))
        task=read(rec/"task.json")
        if str(task["episode_id"])!=job["episode"]:
            raise ValueError("annotation mismatch")
        score,_=evaluate(task,read(rec/"actions.json"),r["reason"],manifest["max_actions"])
        if any(score[k]!=r[k] for k in score):
            raise ValueError("scorer mismatch")
        data.append(dict(r,variant=row["policy"]))
    emit(out/"episodes",data)
    table=[]
    groups=by(data,"variant")
    for v in labels:
        g=groups[v]
        if not g:
            continue
        hits=sum(r["sr"] for r in g)
        table.append(dict(variant=v,n=len(g),success=hits,**wilson(hits,len(g)),
                          **{k:mean(r[k] for r in g) for k in ("osr","spl","dts","steps","turns","path_m",
                              "elapsed_s","vlm_calls","estimated_cny","collision")}))
    emit(out/"totals",table)
    plot(out,table)
    a={r["episode_id"]:r["sr"] for r in groups["B0"]}
    diffs=[]
    for v in labels[1:]:
        b={r["episode_id"]:r["sr"] for r in groups[v]}
        ids=sorted(set(a)&set(b))
        if ids:
            diffs.append(dict(variant=v,**paired([a[i] for i in ids],[b[i] for i in ids],True)))
    emit(out/"paired_sr",diffs)
    save(out/"progress.json",dict(expected=len(index),sealed=len(seen),pending=sorted(set(index)-seen)))
    return len(seen)==len(index)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("action",choices=("plan","audit","check"))
    p.add_argument("--data",type=Path,default=Path("outside/UAV-ON-data"))
    p.add_argument("--history",type=Path)
    p.add_argument("--campaign",type=Path)
    p.add_argument("--out",type=Path,required=True)
    a=p.parse_args()
    if a.action=="check":
        expected=plan(a.data)
        if expected!=read(LOCK):
            raise ValueError("unexpected data, policy, configuration or job order")
        print("verified",len(expected["jobs"]),"offline jobs")
    elif a.action=="plan":
        doc=plan(a.data)
        save(a.out/"protocol.json",doc)
        emit(a.out/"queue",doc["jobs"])
        if a.history:
            emit(a.out/"forecast",estimate(a.history))
        print(len(doc["jobs"]),"offline jobs")
    elif not a.campaign or not audit(a.campaign,a.out):
        raise SystemExit("incomplete campaign")
