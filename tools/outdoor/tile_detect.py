"""Overlapping full-frame tiling. Acquisition only, no ground truth or per-case adaptation."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import time

import cv2

from navigation_core.storage import write_json
from .grounding import detect, StudyWallet, LOG

# SAHI-inspired fixed, overlapping views. Always include all four corners.
WINDOWS=tuple((x,y,x+336,y+336) for y in (0,176) for x in (0,176))


def model_input(bgr,k):
    if bgr is None or bgr.shape!=(512,512,3):
        raise ValueError("invalid registered image")
    x,y,r,b=WINDOWS[k]
    return cv2.resize(bgr[y:b,x:r],(1024,1024),interpolation=cv2.INTER_CUBIC)


def global_box(box,k):
    if box is None:
        return None
    x,y,r,b=WINDOWS[k]
    return [(p*(r-x)+1000*o)/512 for o,p in zip((x,y,x,y),box)]


def run(root,execute=False,workers=1,limit=None):
    files=sorted(root.glob("*/sensor.json"))
    if limit is not None:
        files=files[:limit]
    if not files or workers not in (1,2):
        raise ValueError("invalid study")
    print("windows",WINDOWS,"cases",len(files),"maximum calls",4*len(files))
    if not execute:
        return
    cv2.setNumThreads(1)
    start=time.monotonic()
    def work(index):
        journal=root.parent/("tiles-%d.jsonl"%index)
        with journal.open("a",encoding="utf8") as log:
            for j,packet in enumerate(files[index::workers]):
                folder=packet.parent
                photo=cv2.imread(str(folder/"image.png"))
                query=json.loads(packet.read_bytes())["query"]
                for k,rect in enumerate(WINDOWS):
                    t=time.monotonic()
                    item=dict(id=folder.name,window=rect,worker=index,k=k,started_ns=time.time_ns())
                    path=folder/("tile%d.json"%k)
                    existing=json.loads(path.read_bytes()) if path.exists() else None
                    try:
                        rec,hit=detect(model_input(photo,k),query,folder.name+"-tile"+str(k),existing)
                        if existing is None:
                            write_json(path,rec)
                        item.update(ledger_id=rec["ledger_id"],status=rec["status"],cache=hit,
                                    cost_cny=0. if hit else rec["cost_cny"],
                                    mapped_box=global_box(rec["box"],k))
                    except Exception as exc:
                        item.update(status="failed",error=type(exc).__name__)
                        raise
                    finally:
                        item["seconds"]=time.monotonic()-t
                        print(json.dumps(item,separators=(",",":")),file=log,flush=True)
                if j%5==0:
                    print(index,j+1,round(time.monotonic()-start),StudyWallet(LOG).status(),flush=True)
    with ThreadPoolExecutor(max_workers=workers) as pool:
        futures=[pool.submit(work,i) for i in range(workers)]
        for future in futures:
            future.result()
    print("finished",len(files),StudyWallet(LOG).status())


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("root",type=Path)
    parser.add_argument("--execute",action="store_true")
    parser.add_argument("--workers",type=int,choices=(1,2),default=1)
    parser.add_argument("--limit",type=int)
    run(**vars(parser.parse_args()))
