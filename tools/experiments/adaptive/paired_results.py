"""Independently re-grade local Gazebo archives and join observer-only evidence."""
import argparse
from collections import Counter
import csv
import re

import numpy as np
from analysis_utils import ROOT, by, emit, mean, paired, q, read, save, table
from analysis_utils import wilson
from benchmarks.gazebo.backpack_grade import score
from benchmarks.replay.observation import equivalent


def device(base):
    def match(pattern,s):
        return float(re.search(pattern,s).group(1))
    for line in (base/"resources.txt").read_text().splitlines():
        if not all(x in line for x in ("RAM ","CPU@","GPU@","GR3D_FREQ")):
            continue
        cpu=re.search(r"CPU \[([^\]]+)\]",line).group(1)
        cores=[float(m[:-1]) for m in re.findall(r"\d+%",cpu)]
        yield dict(trial=base.name,time=line[:19],ram_mib=match(r"RAM (\d+)/",line),
                   gpu_pct=match(r"GR3D_FREQ (\d+)%",line),cpu_pct=mean(cores),
                   cpu_c=match(r"CPU@([.0-9]+)C",line),gpu_c=match(r"GPU@([.0-9]+)C",line))


def cover(run):
    cells=set()
    for f in sorted(run.glob("step-*/navigation-grid.npz")):
        with np.load(str(f)) as g:
            res=float(g["resolution"])
            v,u=np.nonzero(g["seen"])
            mid=g["seen"].shape[0]//2
            x=np.rint(g["origin"][0]/res+u-mid).astype(int)
            y=np.rint(g["origin"][1]/res-v+mid).astype(int)
            cells.update(zip(x,y))
        yield dict(step=f.parent.name,observed_m2=len(cells)*res**2,res=res)


def costs(folder,name):
    records=[__import__("json").loads(s) for s in (folder/"provider.jsonl").read_text().splitlines()]
    starts={r["tag"]:r for r in records if r["event"]=="start"}
    for r in records:
        if r["event"]!="finish":
            continue
        src=starts[r["tag"]]
        u=r.get("usage") or {}
        a,b=u.get("prompt_tokens"),u.get("completion_tokens")
        yield dict(trial=name,ordinal=src["ordinal"],model=src["model"],status=r.get("http"),
                   caller=src["caller"],seconds=r["time"]-src["time"],tokens=u.get("total_tokens"),
                   prompt=a,completion=b,charge=(.8*a+2.7*b)/1e6 if None not in (a,b) else None)


def evaluate(base,resources,requests,track,events):
    meta=read(base/"grade.json")
    j=meta["job"]
    side="right" if j["mirror"] else "left"
    folder=base/"data"/j["scene"]/"A"/(j["condition"]+"-"+side)/("seed-%s"%j["seed"])
    local=score(folder,"A",j["condition"],side,j["seed"],meta["rc"],scene=j["scene"])
    local["row"]["evidence_path"]=meta["grade"]["row"]["evidence_path"]
    if not equivalent(local,meta["grade"]):
        raise ValueError("independent evaluation mismatch: "+base.name)
    flight=folder/"run"
    calls=list(costs(folder,base.name)) if (folder/"provider.jsonl").is_file() else []
    requests.extend(calls)
    dev=list(device(base))
    resources.extend(dev)
    obs=list(cover(flight))
    sensors=[read(f) for f in sorted(flight.glob("step-*/adaptive.json"))]
    for idx,f in enumerate(sensors):
        events.append(dict(trial=base.name,step=f.get("index",idx),reason=f["action"]["reason"],kind=f["action"]["kind"],
                           events=" ".join(f["events"]),loop=f.get("loop"),ms=f.get("ms"),candidates=len(f["candidates"])))
    log=Counter(ev for p in sensors for ev in p["events"])
    labels=Counter(x["label"] for x in local["judgments"])
    truth=folder/"truth-trajectory.json"
    if truth.is_file():
        for t,x,y,z in read(truth)["rows"]:
            track.append(dict(trial=base.name,sim_s=t,x=x,y=y,z=z))
    row=local["row"]
    complete=len(calls)==row["vlm_calls"] and all(r["charge"] is not None for r in calls)
    frames=folder/"camera.csv"
    feedback=local["terminal_evidence"]
    return dict(trial=base.name,pair=j["pair"],variant=j["variant"],git=meta["sha"],**row,
                check_failed=" ".join(k for k,v in local["checks"].items() if not v),
                red_pixels=feedback.get("supporting_red_pixels") if feedback else None,
                red=labels["red"],blue=labels["blue"],uncertain=labels["uncertain"],
                grid_count=len(obs),covered=obs[-1]["observed_m2"] if obs else None,
                recovered=log["repaired"],escaped=log["local_escape"],
                rank_changes=sum(r["action"]["kind"]=="visit" and r["action"].get("site")!=r["preferred"] for r in sensors),
                control_ms=mean(r.get("ms") for r in sensors),control_p95=q([r.get("ms") for r in sensors],.95),
                tokens=sum(r["tokens"] for r in calls) if complete else None,
                cny=sum(r["charge"] for r in calls) if complete else None,seconds_vlm=mean(r["seconds"] for r in calls),
                api_p95=q([r["seconds"] for r in calls],.95),n_samples=len(dev),
                cpu=mean(r["cpu_pct"] for r in dev),gpu=mean(r["gpu_pct"] for r in dev),
                cpu_max=q([r["cpu_c"] for r in dev],1),gpu_max=q([r["gpu_c"] for r in dev],1),
                ram_mib=q([r["ram_mib"] for r in dev],1),
                video_frames=len(frames.read_text().splitlines())-1 if frames.exists() else None)


def trial_names(path, pattern):
    """Only verified trial directories, never sibling queue manifests or nested log names."""
    names = set()
    for receipt in path.glob("*.verified"):
        for line in receipt.with_suffix(".sha256").read_text().splitlines():
            name, sep, _ = line[66:].partition("/")
            if sep and re.fullmatch(pattern, name):
                names.add(name)
    return sorted(names)


def results(path,partial=False):
    dev,calls,track,events=[],[],[],[]
    valid = trial_names(path, r"pair\d{2}-B[08]-t\d+")
    items=[evaluate(path/"raw"/name,dev,calls,track,events) for name in valid]
    complete=[i for i in items if i["status"]!="infrastructure"]
    pairs=[v for _,v in by(complete,"pair").items() if len(v)==2]
    if not partial:
        assert len(pairs)==16 and len(complete)==32
    if not pairs:
        raise ValueError("no verified pairs")
    records=[]
    for p in pairs:
        a,b=sorted(p,key=lambda r:r["variant"])
        assert a["variant"]=="B0" and b["variant"]=="B8"
        assert all(a[k]==b[k] for k in ("seed","scene","condition","layout","git"))
        records.extend([a,b])
    dst=path/("progress" if partial else "summary")
    emit(dst/"trials",items)
    emit(dst/"graded",records)
    emit(dst/"calls",calls)
    emit(dst/"resources",dev)
    emit(dst/"evidence",events)
    table(dst/"trajectories.csv",track)
    totals=[]
    fields=["elapsed_s","path_length_m","vlm_calls","covered","observation_batches","cpu","gpu","tokens","cny"]
    for name,grp in sorted(by(records,"variant").items()):
        names={r["trial"] for r in grp}
        api=[r["seconds"] for r in calls if r["trial"] in names]
        matches=[r for r in grp if r["success"]]
        successes=len(matches)
        row=dict(variant=name,runs=len(grp),success=successes,**wilson(successes,len(grp)),
                 mean_success_s=mean(r["elapsed_s"] for r in matches),
                 mean_success_m=mean(r["path_length_m"] for r in matches),
                 collision=sum(not r["no_collision"] for r in grp),landed=sum(r["landed"] for r in grp),
                 mean_api_s=mean(api),p95_api_s=q(api,.95),
                 **{k:mean(r[k] for r in grp) for k in fields},
                 **{k:sum(r[k] for r in grp) for k in ("red","blue","uncertain","recovered","escaped","rank_changes")},
                 **{k:max(r[k] for r in grp) for k in ("ram_mib","cpu_max","gpu_max")})
        totals.append(row)
        print(name,successes,len(grp),row["elapsed_s"],row["path_length_m"],row["rank_changes"])
    emit(dst/"totals",totals)
    differences=[]
    for group,subset in (("all",pairs),("both_pass",[p for p in pairs if all(r["success"] for r in p)])):
        for k in ["success","no_collision","landed"]+fields:
            obs=[[float(r[k]) for r in sorted(p,key=lambda r:r["variant"])] for p in subset if all(r[k] is not None for r in p)]
            if obs:
                differences.append(dict(group=group,metric=k,**paired(*map(list,zip(*obs)),binary=k in ("success","no_collision","landed"))))
    # A sensitivity check treating mirrors from the same layout as a single cluster.
    blocks=by(records,"seed")
    blocks=[v for _,v in blocks.items() if len(v)==4]
    if blocks:
        x=[[mean(r["success"] for r in b if r["variant"]==v) for b in blocks] for v in ("B0","B8")]
        differences.append(dict(group="mirrors_clustered",metric="success",**paired(*x)))
    emit(dst/"deltas",differences)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root",type=type(ROOT),default=ROOT)
    parser.add_argument("--partial",action="store_true")
    args=parser.parse_args()
    results(args.root/"jetson",args.partial)
