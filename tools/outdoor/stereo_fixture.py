"""Additional RGB-only views on an external static rig. No engine depth, labels or flight.

Positions come from the recorded central device estimate and its calibrated
camera axis.  Render poses are checked only by the separate verification path.
"""
import argparse
from hashlib import sha256
import json
import math
from pathlib import Path
import time
import cv2
import numpy as np

from adapters.airsim.geometry import optical, matrix
from adapters.airsim.outdoor import NAME, profile
from adapters.airsim.sim import NED_ENU, OPTICAL_FRD, CAMERAS
from adapters.airsim.stream import DRONE, connect, estimated, quaternion, xyz
from navigation_core.outdoor.contracts import CameraModel
from navigation_core.storage import write_json
from .design import canonical
from .probe import fixture, locate, views, decode
from .sensors import K512

SHIFT=.64


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def rig_plan(root):
    rows=[]
    for meta in sorted(root.glob("*/sensor.json")):
        data=json.loads(meta.read_bytes())
        p=np.asarray(data["first_body_enu"])
        r=np.asarray(data["first_flu_to_enu"])
        ch=data["camera"]
        eye,axes=optical(p,r,ch)
        yaw=math.atan2(r[0,0],r[1,0])
        for side in (-1,1):
            offset=side*SHIFT*axes[:,0]
            rows.append(dict(name=meta.parent.name+("-l" if side<0 else "-r"),
                             sensor_id=meta.parent.name,central_sha=digest(meta),
                             exposure_sha=digest(meta.parent/"image.png"),side=side,
                             camera=ch,center_ns=data["time_ns"],yaw=yaw,
                             ned=(NED_ENU.T@(p+offset)).tolist(),
                             center=eye.tolist(),axes=axes.tolist()))
    if not rows or len({r["name"] for r in rows})!=len(rows):
        raise ValueError("empty or duplicate static rig plan")
    return rows


def verify_pose(row,meta):
    p=np.array(meta["first_body_enu"])
    r=np.array(meta["first_flu_to_enu"])
    if (meta["camera"]!=row["camera"] or meta["sensor_id"]!=row["sensor_id"] or
            meta["side"]!=row["side"] or meta["central_sha"]!=row["central_sha"] or
            meta["exposure_sha"]!=row["exposure_sha"] or
            not row["center_ns"]<meta["first_ns"]<=meta["time_ns"]<=meta["last_ns"] or
            np.linalg.norm(np.array(meta["last_body_enu"])-p)>.012 or
            np.linalg.norm(np.array(meta["last_flu_to_enu"])-r)>.002):
        raise ValueError("invalid static capture")
    eye,axes=optical(p,r,meta["camera"])
    delta=np.asarray(row["axes"]).T@(eye-row["center"])
    if not (np.linalg.norm(delta-[SHIFT*row["side"],0,0])<.015 and
            np.linalg.norm(axes-row["axes"])<.002):
        raise ValueError("out of stereo alignment")
    return CameraModel(meta["time_ns"],512,512,K512,eye,axes,CAMERAS[meta["camera"]][0])


def capture(rpc,row):
    ch=row["camera"]
    locate(rpc,row["ned"],row["yaw"])
    valid=0
    for _ in range(42):
        time.sleep(.022)
        a,A=estimated(rpc.getMultirotorState(vehicle_name=DRONE))
        valid=valid+1 if np.linalg.norm(NED_ENU.T@a-row["ned"])<.012 else 0
        if valid>=4:
            break
    if valid<4:
        raise ValueError("station did not settle")
    for _ in range(2):
        views(rpc,ch,(0,))
    start=rpc.getMultirotorState(vehicle_name=DRONE)
    frame=views(rpc,ch,(0,))[0]
    end=rpc.getMultirotorState(vehicle_name=DRONE)
    p,R=estimated(start)
    q,S=estimated(end)
    meta=dict(sensor_id=row["sensor_id"],side=row["side"],camera=ch,
              central_sha=row["central_sha"],exposure_sha=row["exposure_sha"],
              first_ns=int(start.timestamp),time_ns=int(frame.time_stamp),last_ns=int(end.timestamp),
              first_body_enu=p.tolist(),first_flu_to_enu=R.tolist(),
              last_body_enu=q.tolist(),last_flu_to_enu=S.tolist())
    cam=verify_pose(row,meta)
    # Keep simulator verification isolated from all measurement algorithms.
    center=NED_ENU@np.array(xyz(frame.camera_position))
    axes=NED_ENU@matrix(quaternion(frame.camera_orientation))@OPTICAL_FRD
    ref=dict(origin=center.tolist(),axes=axes.tolist(),time_ns=int(frame.time_stamp),
             error_m=float(np.linalg.norm(center-cam.origin)),
             error_axes=float(np.linalg.norm(axes-cam.optical_to_enu)))
    if ref["error_m"]>.012 or ref["error_axes"]>.003:
        raise ValueError("rendered station disagrees with calibrated rig")
    return meta,decode(frame),ref


def collect(root,out,limit=0):
    rows=rig_plan(root)
    if limit:
        rows=rows[:2*limit]
    out.mkdir(parents=True,exist_ok=True)
    plan=out/"plan.json"
    data=canonical(rows)
    if plan.is_file() and plan.read_bytes()!=data:
        raise ValueError("changed rig plan")
    if not plan.is_file():
        plan.write_bytes(data)
    journal=out/"capture.jsonl"
    done=set()
    if journal.is_file():
        for line in journal.read_bytes().splitlines():
            saved=json.loads(line)
            if saved["ok"]:
                if saved["name"] in done or any(digest(out/k)!=v for k,v in saved["hashes"].items()):
                    raise ValueError("modified rig capture")
                done.add(saved["name"])
    todo=[row for row in rows if row["name"] not in done]
    if not todo:
        return
    run=out/("ue-"+str(time.time_ns()))
    run.mkdir()
    start=time.monotonic()
    with fixture(run) as stack,journal.open("a") as log:
        rpc=connect(20)
        cfg=json.loads(rpc.getSettingsString())
        drone=cfg["Vehicles"][DRONE]
        if (stack.px4 or stack.ego or cfg.get("PhysicsEngineName")!="ExternalPhysicsEngine"
                or drone["VehicleType"]!="SimpleFlight" or drone["Sensors"][NAME]!=profile()):
            raise RuntimeError("isolated stationary fixture required")
        session={p:digest(run/p) for p in ("settings.json","processes.jsonl")}
        for i,row in enumerate(todo):
            stack.check()
            name=row["name"]
            for attempt in range(1,4):
                t=time.monotonic()
                rec=dict(name=name,attempt=attempt,ok=False,engine=run.name,engine_sha=session)
                try:
                    meta,bgr,ref=capture(rpc,row)
                    folder=out/"sensor"/name
                    folder.mkdir(parents=True,exist_ok=True)
                    (out/"check").mkdir(exist_ok=True)
                    image,packet,check=folder/"image.png",folder/"side.json",out/"check"/(name+".json")
                    if not cv2.imwrite(str(image),bgr):
                        raise OSError("camera write failed")
                    meta["png_sha"]=digest(image)
                    write_json(packet,meta)
                    write_json(check,ref)
                    rec.update(ok=True,hashes={str(p.relative_to(out)):digest(p) for p in (image,packet,check)})
                except (ValueError,RuntimeError) as exc:
                    rec["error"]=str(exc)[:130]
                rec["elapsed_s"]=time.monotonic()-t
                print(json.dumps(rec,separators=(",",":")),file=log,flush=True)
                if rec["ok"]:
                    break
                print(name,"retry",attempt,rec["error"],flush=True)
            if i%16==0 or i+1==len(todo):
                print("RGB",i+1,len(todo),round(time.monotonic()-start,1),flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("central_sensor",type=Path)
    p.add_argument("out",type=Path)
    p.add_argument("--execute",action="store_true")
    p.add_argument("--pilot",type=int,default=0)
    a=p.parse_args()
    if a.pilot<0:
        p.error("negative pilot count")
    if a.execute:
        collect(a.central_sensor,a.out,a.pilot)
    else:
        targets=rig_plan(a.central_sensor)
        print(len(targets),sha256(canonical(targets)).hexdigest())
