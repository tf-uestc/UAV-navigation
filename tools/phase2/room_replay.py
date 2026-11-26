"""Replay the blind policy on independent Gazebo camera captures, and verify detections afterward."""
import argparse
import json
import math
from pathlib import Path

import cv2
from frontiers import candidates
from room_policy import merge, observe, write_json

SINGLE="Find the blue pole in the adjacent room."
SHELF="Find the blue pole in the room with the tall shelving unit."
TABLE="Find the blue pole in the room with the table."


def replay(root,out,mode,instruction):
    geometry=json.loads((root/"visibility.json").read_text())
    expected_key="rod_table" if instruction==TABLE else "rod_shelf"
    fence=dict(x_min=-5,x_max=7,y_min=-3,y_max=5)
    memory=[]
    visited=[]
    previous=[]
    rows=[]
    out.mkdir(parents=True,exist_ok=False)
    for name in geometry["positions"]:
        folder=out/name
        folder.mkdir()
        src=root/name
        for path in src.iterdir():
            (folder/path.name).symlink_to(path.resolve())
        views=json.loads((folder/"views.json").read_text())
        visited.append(views["frames"][0]["pose"][:2])
        choices,canvas=candidates(folder,previous,visited,fence)
        write_json(folder/"choices.json",choices)
        cv2.imwrite(str(folder/"map.png"),canvas)
        decision,target,landmarks=observe(folder,instruction,choices,memory,mode)
        merge(memory,landmarks,name)
        write_json(folder/"memory.json",memory)
        previous.append(folder)
        real_visible=any(x.get(expected_key,0)>40 for x in geometry["observations"][name])
        center=geometry["objects"].get(expected_key)
        error=math.dist(center[:2],[target["x"],target["y"]]) if target and center else None
        row=dict(location=name,truth_visible=real_visible,reported=target is not None,
                 error_m=error,site=decision.get("site"),candidates=len(choices),
                 good=(real_visible==(target is not None)) and (not target or (error is not None and error<.50)))
        rows.append(row)
        write_json(out/"replay.json",rows)
        print(json.dumps(row),flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("captures",type=Path)
    p.add_argument("out",type=Path)
    p.add_argument("--mode",choices=("A","B"),default="B")
    p.add_argument("--task",choices=("single","shelf","table"),required=True)
    p.add_argument("--recheck",action="store_true")
    args=p.parse_args()
    instruction=dict(single=SINGLE,shelf=SHELF,table=TABLE)[args.task]
    if args.recheck:
        from room_reference import check
        geom=json.loads((args.captures/"visibility.json").read_text())
        key="rod_table" if args.task=="table" else "rod_shelf"
        rows=[]
        for name,frames in geom["observations"].items():
            folder=args.out/name
            if not (folder/"verify-1.json").exists():
                raise RuntimeError("Missing original identity receipt")
            views=json.loads((folder/"views.json").read_text())
            pt=check(folder,views,instruction,folder/"identity-recheck.json")
            visible=any(frame.get(key,0)>40 for frame in frames)
            center=geom["objects"].get(key)
            error=math.dist([pt["x"],pt["y"]],center[:2]) if center and pt else None
            rows.append(dict(location=name,visible=visible,reported=pt is not None,error_m=error,
                             good=visible==(pt is not None) and (not pt or (error is not None and error<=.5))))
        print(json.dumps(rows))
        write_json(args.out/"identity-recheck.json",rows)
    else:
        replay(args.captures,args.out,args.mode,instruction)
