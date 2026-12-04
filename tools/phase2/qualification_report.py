"""Validate paired simulated camera views and contact-monitored doorway routes."""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np

from backpack_visibility import load_frame,read
from two_room_world import CONDITIONS,geometry


def inspect(root,layout,seed):
    world=geometry(seed,layout=="right")
    rows={}
    panels=[]
    for condition in CONDITIONS:
        folder=root/(condition+"-"+layout)
        flight=read(folder/"run/flight.json")
        event=read(folder/"scene-event.json")
        offset=np.subtract(flight["end_world_xy"],flight["end_map_xy"])
        poses=read(folder/"truth-trajectory.json")["rows"]
        checks=dict(grounded=flight["grounded"] and (folder/"ground.txt").exists(),
                    traversed=flight.get("route_complete") and any(p[1]>world["door_x"]+.4 for p in poses),
                    collision_free=read(folder/"physics-contacts.json")["passed"])
        row=[]
        sizes={}
        for view in ("initial","initial-after","door","side"):
            site=folder/"run"/view
            views=read(site/"views.json")
            rgb,masks=load_frame(site,views,0,offset,world)
            sizes[view]={k:len(p[0]) for k,p in masks.items()}
            stamp=views["frames"][0]["stamp"]
            if view=="initial":
                checks["initial_before_event"]=stamp<=event["panorama"]["max_stamp"]<=event["applied_stamp"]
            if view=="initial-after":
                checks["next_frame_after_event"]=stamp>event["applied_stamp"]
            frame=cv2.resize(rgb,(320,240))
            caption=condition+"-"+layout+"  "+view
            for shade,width in (((0,0,0),3),((255,255,255),1)):
                cv2.putText(frame,caption,(5,18),cv2.FONT_HERSHEY_SIMPLEX,.45,shade,width)
            row.append(frame)
        rows[condition]=dict(sizes=sizes,checks=checks)
        panels.append(np.hstack(row))
    clear,partial,change=[rows[c]["sizes"] for c in CONDITIONS]
    checks=dict(both_visible=all(clear["door"][c]>=100 for c in ("red","blue")),
                partial_at_door=partial["door"]["red"]<.65*clear["door"]["red"] and partial["door"]["blue"]>=100,
                partial_side_reveals=partial["side"]["red"]>=.45*clear["side"]["red"] and partial["side"]["red"]>=100,
                dynamic_reveals=change["initial"]["red"]<.65*change["initial-after"]["red"] and change["initial-after"]["red"]>=80)
    cv2.imwrite(str(root/("camera-"+layout+".jpg")),np.vstack(panels))
    return dict(conditions=rows,comparisons=checks,passed=all(checks.values()) and
                all(all(row["checks"].values()) for row in rows.values()))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("root",type=Path)
    p.add_argument("--seed",type=int,default=241)
    a=p.parse_args()
    result={layout:inspect(a.root,layout,a.seed) for layout in ("left","right")}
    (a.root/"qualification.json").write_text(json.dumps(result,indent=2))
    print(json.dumps({k:v["comparisons"] for k,v in result.items()}))
    raise SystemExit(0 if all(v["passed"] for v in result.values()) else 1)
