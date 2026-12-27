"""Export sensor masks and executed command polylines for selected diagnostic figures."""
from pathlib import Path
import shutil
import tempfile

import cv2
import numpy as np

from adapters.airsim.preview import preview
from benchmarks.replay.dataset import catalog,read,save
from navigation_core.exploration.grid import scaled_candidates
from navigation_core.exploration.robust import planar
from navigation_core.exploration.scoring import supported_grid
from .rear import DEFAULT,inputs,require
from .summarize import METRICS,OUT


def capture(folder, earlier, record, name, arms):
    pos = record["origin"]
    grid = supported_grid(folder,pos,earlier,True)
    mask = np.zeros(grid.free.shape,np.uint8)
    mask[grid.seen] = 1
    mask[grid.free] = 2
    mask[grid.wall] = 3
    base = OUT/"diagnostics"
    np.savez_compressed(base/(name+".npz"),mask=mask)
    result = dict(scale=grid.res,step=record["step"],yaw=pos[3],offset=record.get("offset"),
                  free=float(grid.free.sum())*grid.res**2)
    if "free_m2" in record:
        require(record["free_m2"]==result["free"], "map mismatch")
    for k in arms:
        d = record["decisions"][k]
        info = dict(kind=d["action"]["kind"])
        if d["audit"]:
            cmd,poses = preview(pos,d["action"]["route"])
            require(cmd==d["audit"]["commands"],"changed route")
            info.update(points=(planar(poses)-pos[:2]).tolist(),heavy=d["audit"]["heavy"],gain=d["audit"]["gain"])
        result[k] = info
    save(base/(name+".json"),result)


def main():
    cv2.setNumThreads(1)
    episodes = {(e.group,e.key):e for e in catalog(Path(".."),Path("outside/UAV-ON-data"))}
    for r in read(METRICS/"terminals.json"):
        if not r["decisions"]["B10"].get("selected") or r["decisions"]["B10"]["selected"]["original"]:
            continue
        obs = episodes["A4",r["key"]].observations()
        require(obs[-1].name == r["step"],"terminal position")
        capture(obs[-1],obs[:-1],r,"end-"+r["key"],("B9","B10"))
    for key,step in [("49","step-000"),("25","step-006")]:
        e = episodes["A4-90",key]
        obs = e.observations()
        i = obs.index(e.folder/step)
        for phase in ("pre","post"):
            r = read(DEFAULT/phase/(e.slug+".json"))["records"][i]
            name = "extra-"+key+"-"+phase
            require(r["step"] == step,"pair mismatch")
            if phase == "post":
                capture(obs[i],obs[:i],r,name,("B9",))
                continue
            with tempfile.TemporaryDirectory(dir=DEFAULT/"work") as tmp:
                earlier = obs[:i]
                work = Path(tmp)
                v,_ = inputs(obs[i],4)
                save(work/"views.json",v)
                for frame in v["frames"]:
                    path = frame["id"]+".npz"
                    shutil.copyfile(obs[i]/path,work/path)
                seen = [read(f/"views.json")["origin"][:2] for f in earlier]
                scaled_candidates(work,earlier,seen+[r["origin"][:2]])
                capture(work,earlier,r,name,("B9",))
    print("map views",len(list((OUT/"diagnostics").glob("*.npz"))))


if __name__ == "__main__":
    main()
