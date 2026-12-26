"""Expose signed diagnostics, sensitivity mechanisms, first differences and device timing."""
from analysis_utils import ROOT, emit, rows, by, mean, q, read, load_sets
from navigation_core.exploration.adaptive import VARIANTS
from benchmarks.replay.dataset import catalog
from pathlib import Path


def timing(root):
    refs={}
    devices={"windows":"experiments/windows-timing","jetson-default":"jetson/raw/arm-load",
             "jetson-aligned":"jetson/raw/arm-compare","jetson-idle":"jetson/raw/arm-idle"}
    for device,folder in devices.items():
        if not (root/folder/"timing.csv").exists():
            if device=="jetson-idle":
                continue
            raise FileNotFoundError(folder)
        data=list(rows(root/folder/"timing.csv"))
        for v,g in by(data,"variant").items():
            unique={}
            same=0
            for row in g:
                k=(row["episode"],row["step"],v)
                same+=int(refs.setdefault(k,row["action"])==row["action"])
                unique[k]=float(row["build_ms"])
            samples=[float(r["plan_ms"]) for r in g]
            yield dict(platform=device,variant=v,states=len(unique),timings=len(g),same=same,
                       mean=mean(samples),median=q(samples),p95=q(samples,.95),grid_mean=mean(unique.values()),
                       grid_median=q(list(unique.values())),grid_p95=q(list(unique.values()),.95))


def sensitivity(data):
    dev=[r for r in data if r["split"]=="development"]
    original={(r["episode"],r["step"],r["variant"]):r for r in dev if r["variant"] in VARIANTS}
    for key,x in by(dev,"variant").items():
        ref="B0" if key.startswith("B0-") else "B8"
        pairs=[(original[r["episode"],r["step"],ref],r) for r in x]
        def metrics(a):
            return (a["kind"],a["actions"],a["site"])
        changed=[r for p,r in pairs if metrics(p)!=metrics(r)]
        yield dict(setting=key,reference=ref,states=len(x),modified=len(changed),
                   paths_different=sum(r["actions"]!=p["actions"] for p,r in pairs),
                   task_delta=len(by(changed,"episode")),executable_delta=sum(r["executable"]-p["executable"] for p,r in pairs),
                   admitted_delta=sum(r["move_ok"]-p["move_ok"] for p,r in pairs),
                   turn_delta=sum(r["turns"]-p["turns"] for p,r in pairs))


def strict(root):
    series=["replay/strict","replay/final","jetson/raw/arm-strict","jetson/raw/arm-pinned",
            "jetson/raw/arm-float","jetson/raw/arm-raster"]
    for key in series:
        path=root/key/"summary.csv"
        if not path.is_file():
            continue
        res=list(rows(path))
        yield dict(implementation=key,total=len(res),strict=sum(r["status"]=="strict" for r in res),
                   partial=sum(r["status"]=="partial" for r in res),
                   unverified=sum(r["status"]=="unavailable" for r in res),
                   matched_calls=sum(int(r["matched_calls"] or 0) for r in res),
                   matched_actions=sum(int(r["matched_actions"] or 0) for r in res))


def prefix(root):
    for variant,records in by(list(rows(root/"replay/prefix/summary.csv")),"variant").items():
        for scope,part in [("all",records)]+list(by(records,"split").items()):
            finish=[r for r in part if r["exact"]=="1"]
            yield dict(variant=variant,split=scope,trials=len(part),same=len(finish),
                       ok_same=sum(int(r["success"]) for r in finish),old_success=sum(int(r["success"]) for r in part),
                       terminal_extension=sum("beyond end" in r["issue"] for r in part),
                       action_diff=sum("action divergence" in r["issue"] for r in part),
                       observation_diff=sum("pose or instruction" in r["issue"] for r in part),
                       matched_calls=sum(int(r["calls"]) for r in part),matched_commands=sum(int(r["matched"]) for r in part))


def maps(root):
    for ep in catalog(Path(".."),Path("outside/UAV-ON-data")):
        yield dict(episode=ep.key,group=ep.group,scene=ep.scene,section=ep.split,
                   folder=Path("..",ep.folder.relative_to("..")).as_posix(),observation_sets=len(ep.observations(True)),
                   decision_sets=len(ep.observations()),source=ep.metrics.get("source","pano51"))


def main(root):
    d=root/"metrics"
    emit(d/"cross_device",timing(root))
    emit(d/"consistency",strict(root))
    emit(d/"prefix",prefix(root))
    emit(root/"baseline/index",maps(root))
    _,_,all_data=load_sets(root)
    emit(root/"ablations/sensitivity_deltas",sensitivity(all_data))
    raw=[x for x in all_data if x["variant"] in VARIANTS]
    potentials=[]
    for v,items in by(raw,"variant").items():
        for e,x in by(items,"episode").items():
            heads=next((r for r in x if r["move"]),None)
            if heads:
                potentials.append(dict(episode=e,variant=v,step=heads["step"],offset=heads["offset"],
                                       first_ok=heads["first_ok"],move_ok=heads["move_ok"]))
    emit(d/"first_proposed_move",potentials)


if __name__=="__main__":
    main(ROOT)
