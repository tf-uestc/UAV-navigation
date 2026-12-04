"""Audit object-map observations against saved RGB-D frames and Gazebo furniture geometry."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
import sys

import cv2
import numpy as np


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def observation_key(label, obs):
    return (label,obs["step"],obs["view"],obs["stamp"],tuple(obs["box"]),obs["x"],obs["y"],obs["z"])


def furniture_rectangles(world, label):
    model = world.find("model[@name='" + label + "']")
    if model is None:
        return []
    cx,cy = map(float,model.findtext("pose").split()[:2])
    boxes = []
    for part in model.findall("link/visual"):
        size = part.findtext("geometry/box/size")
        if size:
            x,y = map(float,part.findtext("pose").split()[:2])
            dx,dy = map(float,size.split()[:2])
            boxes.append((x+cx,y+cy,dx/2,dy/2))
    return boxes


def check_frame(site, obs, frame_cache):
    views = read(site/"views.json")
    frame = views["frames"][obs["view"]]
    key = (str(site),frame["id"])
    if key not in frame_cache:
        rgb_file = site/(frame["id"]+".jpg")
        rgb = cv2.imdecode(np.fromfile(rgb_file,dtype=np.uint8),cv2.IMREAD_COLOR)
        with np.load(site/(frame["id"]+".npz")) as file:
            dep = file["depth"]
        if rgb is None or rgb.shape[:2] != dep.shape:
            raise ValueError("unpaired RGB-D image " + str(key))
        frame_cache[key] = dep
    dep = frame_cache[key]
    h,w = dep.shape
    cx,cy,cz,yaw = frame["pose"]
    dx,dy = obs["x"]-cx,obs["y"]-cy
    depth = dx*math.cos(yaw)+dy*math.sin(yaw)
    left = -dx*math.sin(yaw)+dy*math.cos(yaw)
    if depth<=0:
        return False
    k = views["K"]
    u = k[2] - k[0]*left/depth
    v = k[5] - k[4]*(obs["z"]-cz)/depth
    x1,y1,x2,y2 = np.array(obs["box"]) * np.array([w,h,w,h])/1000
    crop = dep[max(0,math.floor(y1)):min(h,math.ceil(y2)),max(0,math.floor(x1)):min(w,math.ceil(x2))]
    valid = crop[np.isfinite(crop)]
    supporting = np.count_nonzero(np.abs(valid-depth)<max(.13,.05*depth))
    return (x1-1<=u<=x2+1 and y1-1<=v<=y2+1 and frame["stamp"]==obs["stamp"]
            and frame["pose"]==obs["observer"] and obs["support"]>=8 and supporting>=8)


def audit_flight(folder, case, room_world):
    run = folder/"run"
    flight = read(run/"flight.json") if (run/"flight.json").is_file() else {}
    snapshots = sorted(run.glob("step-*/memory.json"))
    previous = Counter()
    errors = []
    rec = dict(snapshots=len(snapshots),entries=0,multi_station_entries=0,observations=0,
               backed_observations=0,historical_references=0,backed_historical_references=0,
               furniture_observations=[],errors=errors)
    if not snapshots:
        return rec
    for index,path in enumerate(snapshots):
        memory = read(path)
        observations = Counter(observation_key(m["label"],o) for m in memory for o in m["observations"])
        if previous - observations:
            errors.append("lost previously recorded observation at " + path.parent.name)
        ranking = path.parent/"semantic-ranking.json"
        if ranking.is_file():
            earlier = read(snapshots[index-1]) if index>0 else []
            for label,x,y in read(ranking)["reference_locations"]:
                rec["historical_references"] += 1
                if any(m["label"]==label and math.hypot(m["x"]-x,m["y"]-y)<.005 for m in earlier):
                    rec["backed_historical_references"] += 1
                else:
                    errors.append("historical cue missing in earlier map at "+path.parent.name)
        previous = observations
    final = read(snapshots[-1])
    rec["entries"] = len(final)
    frame_cache = {}
    world = room_world(case["kind"],case["seed"],case["mirror"],False).getroot().find("world")
    label = case["task"]
    boxes = furniture_rectangles(world,label) if label in ("shelf","table") else []
    end,odom = flight.get("end_world_xy"),flight.get("end_map_xy")
    offset = [a-b for a,b in zip(end,odom)] if end and odom else None
    taskfiles=sorted(run.glob("task-*.json"))
    task=read(taskfiles[0])["parsed"] if len(taskfiles)==1 else {}
    norm=lambda name: " ".join(name.lower().replace("_"," ").replace("-"," ").split())
    reference_names={norm(x) for x in [task.get("landmark") or "",*task.get("aliases",[])] if x}
    subject=norm(task.get("subject",""))
    rec["conflicting_rankings"]=[]
    if subject and subject not in reference_names:
        for rankpath in sorted(run.glob("step-*/*ranking.json")):
            rank=read(rankpath)
            refs=rank["reference_locations"]
            if not any(norm(ref[0])==subject for ref in refs):
                continue
            remaining=[ref for ref in refs if norm(ref[0])!=subject]
            choices=read(rankpath.parent/"choices.json")
            if remaining:
                recomputed={c["id"]:round(min(math.hypot(c["x"]-ref[1],c["y"]-ref[2]) for ref in remaining)
                    +.20*c["path_m"]-(.48 if c["id"]==rank["cloud_site"] else 0),3) for c in choices}
                alternative=min(recomputed,key=recomputed.get)
            else:
                alternative=rank["cloud_site"]
            rec["conflicting_rankings"].append(dict(station=rankpath.parent.name,chosen=rank["chosen"],
                same_input_choice_ignoring_subject=alternative,used_history=rank["used_history"]))
    for m in final:
        points = m["observations"]
        if any(a["step"]!=b["step"] and math.dist(a["observer"][:2],b["observer"][:2])>.6
               for i,a in enumerate(points) for b in points[i+1:]):
            rec["multi_station_entries"] += 1
        if any(abs(sum(p[k] for p in points)/len(points)-m[k])>.01 for k in ("x","y")):
            errors.append("inconsistent fused position: "+m["label"])
        for obs in points:
            rec["observations"] += 1
            site = run/("step-%02d"%obs["step"])
            if check_frame(site,obs,frame_cache):
                rec["backed_observations"] += 1
            else:
                errors.append("RGB-D evidence mismatch: %s/%s/%s"%(site.name,obs["view"],m["label"]))
            if boxes and offset and obs.get("guides_search"):
                x,y=obs["x"]+offset[0],obs["y"]+offset[1]
                err=min(math.hypot(max(abs(x-cx)-hx,0.),max(abs(y-cy)-hy,0.)) for cx,cy,hx,hy in boxes)
                requested_subject=norm(task.get("subject",""))==norm(m["label"])
                role_conflict=requested_subject and norm(m["label"]) not in reference_names
                rankfiles=list(site.glob("*ranking.json"))
                directly_scored=any(any(norm(ref[0])==norm(m["label"]) and
                                        math.dist(ref[1:3],(obs["x"],obs["y"]))<.01
                                        for ref in read(path)["reference_locations"]) for path in rankfiles)
                rec["furniture_observations"].append(dict(station=obs["step"],view=obs["view"],label=m["label"],
                    footprint_gap_m=round(err,3),subject_marked_as_reference=role_conflict,
                    used_in_same_station_ranking=directly_scored))
    return rec


def audit(batch, project):
    sys.path.insert(0,str(project/"tools/phase2"))
    from room_world import room_world
    manifest = read(batch/"manifest.json")
    flights = {c["id"]:audit_flight(batch/c["id"],c,room_world) for c in manifest["cases"]
               if (batch/c["id"]/"independent-grade.json").is_file()}
    counts = {k:sum(f[k] for f in flights.values()) for k in ("snapshots","entries","multi_station_entries",
              "observations","backed_observations","historical_references","backed_historical_references")}
    gaps = [v["footprint_gap_m"] for f in flights.values() for v in f["furniture_observations"]]
    return dict(commit=manifest["commit"],graded=len(flights),totals=counts,
                errors={k:f["errors"] for k,f in flights.items() if f["errors"]},
                directed_furniture_points=len(gaps),within_half_meter=sum(v<=.5 for v in gaps),
                median_footprint_gap_m=round(float(np.median(gaps)),3) if gaps else None,
                subject_marked_as_reference=[dict(case=case,**obs) for case,f in flights.items()
                    for obs in f["furniture_observations"] if obs["subject_marked_as_reference"]],flights=flights)


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("batch",type=Path)
    parser.add_argument("project",type=Path)
    parser.add_argument("out",type=Path)
    args=parser.parse_args()
    report=audit(args.batch,args.project)
    args.out.write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding="utf-8")
    print(json.dumps({k:v for k,v in report.items() if k!="flights"},ensure_ascii=False))
