"""Read-only video index, SHA-256 verified copies and exact frame extracts for the report."""
import csv
import hashlib
from pathlib import Path
import shutil
import sys

import cv2
import numpy as np

from analysis_utils import ROOT, emit, read, rows


def sha(f):
    with f.open("rb") as src:
        h=hashlib.sha256()
        for block in iter(lambda:src.read(1024**2),b""):
            h.update(block)
        return h.hexdigest()


def extract(p,seq,out):
    frames=list(rows(p/"camera.csv"))
    n=len(frames)
    assets=[]
    v=cv2.VideoCapture(str(p/"camera.mp4"))
    buf=[]
    try:
        assert v.isOpened() and int(v.get(cv2.CAP_PROP_FRAME_COUNT))==n>0
        for i in seq:
            idx=min(n-1,int(n*i)) if type(i)==float else i
            assert 0<=idx<n
            v.set(cv2.CAP_PROP_POS_FRAMES,idx)
            ok,frame=v.read()
            assert ok and round(v.get(cv2.CAP_PROP_POS_FRAMES))==idx+1
            buf.append(frame)
            name="frame-%04d.png"%idx
            if out:
                out.mkdir(exist_ok=True,parents=True)
                (out/name).write_bytes(cv2.imencode(".png",frame)[1].tobytes())
            assets.append(dict(idx=idx,file=name,t=float(frames[idx]["sim_s"]),clock=float(frames[idx]["epoch_s"])))
    finally:
        v.release()
    return buf,assets


def check(p,copy_to):
    stamps=list(rows(p/"camera.csv"))
    movie=p/"camera.mp4"
    v=cv2.VideoCapture(str(movie))
    try:
        assert v.isOpened()
        n=int(v.get(cv2.CAP_PROP_FRAME_COUNT))
        fps=v.get(cv2.CAP_PROP_FPS)
        assert len(stamps)==n>0 and fps==5
        assert all(int(row["frame"])==i for i,row in enumerate(stamps))
        for i in (0,n//2,n-1):
            v.set(cv2.CAP_PROP_POS_FRAMES,i)
            assert v.read()[0]
        h=sha(movie)
        if copy_to:
            copy_to.mkdir(exist_ok=True,parents=True)
            for f in (movie,p/"camera.csv"):
                new=copy_to/f.name
                if not new.exists():
                    shutil.copyfile(f,new)
                assert sha(new)==sha(f)
    finally:
        v.release()
    return dict(n=n,fps=fps,video_s=n/fps,sim0=float(stamps[0]["sim_s"]),
                sim1=float(stamps[-1]["sim_s"]),sha256=h,path=movie.relative_to(ROOT).as_posix())


def preview(names):
    out=Path("outside/")
    for name in names:
        p=next((ROOT/"jetson/raw"/name).rglob("camera.mp4")).parent
        buf,entries=extract(p,[float(x) for x in np.arange(.04,1,.04)],None)
        frames=[]
        for frame,meta in zip(buf,entries):
            small=cv2.resize(frame,(176,132),interpolation=cv2.INTER_AREA)
            cv2.putText(small,str(meta["idx"]),(4,14),cv2.FONT_HERSHEY_SIMPLEX,.43,(10,10,10),3)
            cv2.putText(small,str(meta["idx"]),(4,14),cv2.FONT_HERSHEY_SIMPLEX,.43,(255,255,255),1)
            frames.append(small)
        image=np.vstack([np.hstack(frames[i:i+6]) for i in range(0,len(frames),6)])
        (out/(name+".jpg")).write_bytes(cv2.imencode(".jpg",image)[1].tobytes())


PICK={
    "pair03-B8-t1":[94,378,567,1135,1419,1797],
    "pair05-B8-t1":[76,304,495,761,875],
    "pair07-B8-t1":[90,316,384,452],
    "pair09-B8-t1":[89,415,474,534],
    "pair11-B8-t1":[90,450,1622,1802,2072],
    "pair13-B0-t1":[91,320,411,503,915]
}


def archive():
    out=ROOT/"videos"
    all_meta=[]
    shots=[]
    for p in sorted((ROOT/"jetson/raw").glob("*/data/*/A/*/*/camera.mp4")):
        name=p.relative_to(ROOT/"jetson/raw").parts[0]
        all_meta.append(dict(trial=name,copy=int(name in PICK),**check(p.parent,out/name if name in PICK else None)))
        if name in PICK:
            _,snapshot=extract(p.parent,PICK[name],out/name)
            shots.extend(dict(trial=name,**s) for s in snapshot)
    assert set(PICK)<={s["trial"] for s in all_meta}
    emit(out/"index",all_meta)
    emit(out/"frames",shots)
    print(len(all_meta),"raw films",len(PICK),"copied",len(shots),"frames")


if __name__=="__main__":
    cv2.setNumThreads(1)
    if len(sys.argv)>1:
        preview(sys.argv[1:])
    else:
        archive()
