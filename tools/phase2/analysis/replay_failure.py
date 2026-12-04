"""Check a patch against the recorded RGB-D of a failed flight before a new simulation."""
import argparse
import json
import sys
from pathlib import Path
import cv2
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from frontiers import candidates
from room_reference import check
from room_routes import KnownRoutes
from room_policy import write_json


def main(case,out):
    f=json.loads((case/"run/flight.json").read_text())
    trace=[json.loads(row) for row in (case/"run/trace.jsonl").read_text().splitlines()]
    out.mkdir(parents=True,exist_ok=False)
    history=[]
    for row in f["steps"]:
        orig=case/"run"/("step-%02d"%row["index"])
        if not (orig/"views.json").exists():
            continue
        station=out/orig.name
        station.mkdir()
        for path in list(orig.glob("view*.jpg"))+list(orig.glob("view*.npz"))+[orig/"views.json"]:
            (station/path.name).symlink_to(path.resolve())
        views=json.loads((station/"views.json").read_text())
        opts,canvas=candidates(station,history,[s["position"] for s in f["steps"][:row["index"]+1]],
                              dict(x_min=-6,x_max=6,y_min=-4,y_max=4))
        cv2.imwrite(str(station/"map.png"),canvas)
        history.append(station)
        if row["index"]!=len(f["steps"])-1:
            continue
        pt=check(station,views,f["instruction"])
        result=dict(visual_match=pt is not None,range_choices=[],frontiers=len(opts))
        seqs=[v[0] for v in row.get("confirmations",[])]
        detections=[(t,msg) for t,kind,msg in trace if kind=="detect_result" and msg.get("mission_id") in seqs and msg.get("point")]
        if detections:
            time,obs=detections[-1]
            pos=next(msg["position"] for t,k,msg in reversed(trace) if t<=time and k=="odom")
            result["range_choices"]=KnownRoutes(station,pos).standoffs(obs["point"])[:3]
        write_json(out/"result.json",result)
        print(json.dumps(result))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("case",type=Path)
    p.add_argument("out",type=Path)
    a=p.parse_args()
    main(a.case,a.out)
