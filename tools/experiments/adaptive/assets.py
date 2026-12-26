"""Build exact figure inputs, with no access to simulator or model services."""
from pathlib import Path

import cv2
import numpy as np

from analysis_utils import ROOT, by, read, emit, save, load_sets
from adapters.airsim.adaptive import commands
from benchmarks.replay.dataset import catalog
from benchmarks.replay.episode import states, enu
from navigation_core.exploration.adaptive import SPEC, VARIANTS
from navigation_core.exploration.scoring import gain
from navigation_core.exploration.scoring import supported_grid
from navigation_core.memory.target_belief import TargetBelief


def delta():
    _,_,items=load_sets(ROOT)
    data={(r["episode"],r["step"],r["variant"]):r for r in items if r["variant"] in VARIANTS}
    changed=[]
    for p in sorted((ROOT/"experiments/corner-audit/episodes").glob("*.json")):
        for row in read(p)["decisions"]:
            old=data.pop((row["episode"],row["step"],row["variant"]))
            differences={k for k in row if k not in ("decision_ms","support_ms") and row[k]!=old[k]}
            if differences:
                changed.append(dict(episode=row["episode"],step=row["step"],variant=row["variant"],
                                    fields=" ".join(sorted(differences)),old=old["site"],new=row["site"],
                                    previous=old["actions"],revised=row["actions"],before=old["move_ok"],after=row["move_ok"]))
    assert not data
    emit(ROOT/"metrics/corner_audit",changed)
    print("changed",len(changed),changed[:3])


def compute(ep,index,trajectory=False):
    seq=list(states(ep))
    row=seq[index]
    p=row["folder"]
    o=row["origin"]
    out=ROOT/"maps/anchor"/("%s-%02d"%(ep.key,index))
    out.mkdir(parents=True,exist_ok=True)
    g=supported_grid(p,o,[s["folder"] for s in seq[:index]],True)
    with np.load(str(p/"navigation-grid.npz")) as original:
        known=original["known"].astype(bool)
        seen=original["seen"].astype(bool)
    frontier=known & (cv2.dilate((~seen).astype(np.uint8),np.ones((3,3),np.uint8))>0)
    f=ROOT/"experiments/anchor/episodes"/(ep.slug+".json")
    plans=read(f)["snapshots"][index]["plans"]
    actions={}
    for variant,record in plans.items():
        names,poses=commands(o,record["action"])
        actions[variant]=dict(record["action"],commands=names,poses=poses)
    save(out/"record.json",dict(episode=ep.key,step=index,origin=o,sites=row["choices"],
                                plans=plans,actions=actions,history=[s["origin"] for s in seq[:index+1]]))
    cfg=SPEC["discrete"]
    value=np.full(g.free.shape,np.nan)
    potential=value.copy()
    if (int(ep.key),index) in ((6,6),(23,2)):
        tr=TargetBelief(SPEC["belief"],cfg)
        for i,s in enumerate(seq[:index+1]):
            tr.update(s["decision"].get("target"),s["origin"],i)
        for v,u in np.argwhere(g.free):
            xy=g.origin+np.array([u-100,100-v])*g.res
            value[v,u]=tr.support(xy,index,2*cfg["step"])
        for v,u in np.argwhere(g.free):
            xy=g.origin+np.array([u-100,100-v])*g.res
            potential[v,u]=gain(g,xy,cfg["gain_range"])
    if (int(ep.key),index) in ((11,0),(9,0),(23,8),(23,2),(26,4),(18,4),(6,6)):
        depth=[]
        for idx,f in enumerate(row["views"]["frames"]):
            with np.load(str(p/(f["id"]+".npz"))) as z:
                depth.append(z["depth"])
            (out/("rgb%d.jpg"%idx)).write_bytes((p/(f["id"]+".jpg")).read_bytes())
        np.savez_compressed(out/"depth.npz",d=np.stack(depth))
    np.savez_compressed(out/"geometry.npz",origin=g.origin,res=g.res,wall=g.wall,known=known,seen=seen,
                        clearance=g.clear,finite=g.seen,allowed=g.free,frontier=frontier,
                        support=value,gain=potential)
    if trajectory:
        history=read(ep.folder/"actions.json")
        emit(ROOT/"trajectories"/ep.slug,[dict(step=i,name=r["action"],x=enu(r)[0],y=enu(r)[1],z=enu(r)[2],
             yaw=enu(r)[3],scan=int(i in {s["offset"] for s in seq})) for i,r in enumerate(history)])


if __name__=="__main__":
    cv2.setNumThreads(1)
    # Keep the historical corner audit and old map exports separate.
    import sys
    if "--corner" in sys.argv:
        delta()
    cases={11:[0],9:[0],23:[2,8],26:[4],18:[4],6:[6],32:[12],30:[3],8:[6],25:[5]}
    for e in catalog(Path(".."),Path("outside/UAV-ON-data")):
        if e.group=="A4":
            for n,i in enumerate(cases.get(int(e.key),[])):
                compute(e,i,n==0)
                print(e.key,i,flush=True)
