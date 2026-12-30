"""Capture real off-screen CabinLake exposures on a static movable test fixture.

Only this process knows the scene labels and can toggle stencil materials.
It stores a public sensor packet separately from evaluation-only measurements.
The test fixture is never used to substantiate a flight result.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import time

import cv2
import numpy as np

from adapters.airsim.geometry import enu_flu, optical, matrix, Reject
from adapters.airsim.outdoor import NAME, points_flu, profile
from adapters.airsim.stream import DRONE, connect, estimated, quaternion, xyz
from adapters.airsim.sim import NED_ENU, OPTICAL_FRD
from navigation_core.storage import write_json
from tools.outdoor.design import plans, canonical
from tools.outdoor.probe import fixture, locate, decode, views, show


def check_pose(rpc,p,yaw):
    pose = rpc.simGetVehiclePose(vehicle_name=DRONE)
    q = quaternion(pose.orientation)
    R = matrix(q)
    return (math.dist(xyz(pose.position),p)<.015 and
            abs(math.remainder(math.atan2(R[1,0],R[0,0])-yaw,2*math.pi))<.002)


def stabilize(rpc,p,yaw,ch):
    locate(rpc,p,yaw)
    count=0
    for tick in range(48):
        time.sleep(.025)
        count=count+1 if check_pose(rpc,p,yaw) else 0
        if count>=4:
            break
    else:
        raise RuntimeError("fixture failed to settle")
    # Drain asynchronous UE readbacks, including the render-only reference camera.
    views(rpc,ch)
    state=rpc.getMultirotorState(vehicle_name=DRONE)
    return state


def scan_window(rpc,start_ns,count=5):
    """Collect only fresh, non-repeated ROS-independent acquisition stamps."""
    start=time.monotonic()
    scans=[]
    prev=int(start_ns)
    rejected={"repeated":0,"out_of_order_or_before_fixture":0}
    while time.monotonic()-start < 1.65 and len(scans)<count:
        packet = rpc.getLidarData(lidar_name=NAME,vehicle_name=DRONE)
        stamp=int(packet.time_stamp)
        if stamp <= prev:
            rejected["repeated" if stamp==prev else "out_of_order_or_before_fixture"]+=1
        else:
            prev=stamp
            try:
                flu=points_flu(packet.point_cloud)
            except Reject as exc:
                key=str(exc)
                rejected[key]=rejected.get(key,0)+1
            else:
                scans.append((stamp,flu,show(packet.pose)))
        time.sleep(.013)
    return scans,rejected


def label(rpc,actor,value):
    return rpc.simSetSegmentationObjectID(actor,int(value),False)


def reference(real_z,zero,on,off,repeat_on,label_ok,aligned):
    """The segmented surface and separate planar raster are never sensor inputs."""
    # A packaged UE build can randomise the stencil palette at startup. Use
    # two independently observed on/off cycles, never a preselected RGB code.
    changed=(on!=zero).any(axis=2)
    changed_again=(repeat_on!=off).any(axis=2)
    mask = (changed & changed_again & (zero==off).all(axis=2) & (on==repeat_on).all(axis=2))
    n=int(mask.sum())
    match=int(np.count_nonzero(changed | changed_again))
    valid=bool(label_ok and aligned and (not match or n >= .97*match))
    rec=dict(label_ok=bool(label_ok),stable=bool(aligned),mask_repeat_pixels=n,
             toggle_union=match,reference_verified=valid)
    if n:
        v,u=np.nonzero(mask)
        raw=real_z[v,u]
        good=np.isfinite(raw) & (raw>.1) & (raw<400.)
        nvalid=int(good.sum())
        rec["nvalid"]=nvalid
        rec["measurable_surface"]=bool(nvalid>=.95*n)
        rec["tight_px"]=[int(u.min()),int(v.min()),int(u.max())+1,int(v.max())+1]
        if nvalid:
            uu,vv,z=u[good],v[good],raw[good]
            r=z*np.sqrt(1.+((uu-255.5)/256.)**2+((vv-255.5)/256.)**2)
            rec["surface_m"]=float(np.median(r))
            rec["surface_interval_m"]=np.quantile(r,[.1,.9]).tolist()
            j=int(np.argmin((uu-uu.mean())**2+(vv-vv.mean())**2))
            rec["ref_uv"]=[int(uu[j]),int(vv[j])]
            rec["ref_slant_m"]=float(r[j])
    return rec,mask


def capture(rpc,row,folder,retry):
    ch=row["channel"]
    actor=row["actor"]
    p,yaw=row["ned"],row["yaw"]
    if not label(rpc,actor,0):
        raise RuntimeError("actor did not accept ID reset")
    state=stabilize(rpc,p,yaw,ch)
    a,A=estimated(state)
    scans,drops=scan_window(rpc,state.timestamp)
    # Wind and water in CabinLake move between render passes. Hold the scene
    # only after acquiring the real scans on a stationary, evaluation-only rig.
    # Never pause the flight renderer, or count repeated scans in R5.
    rpc.simPause(True)
    try:
        frames=views(rpc,ch)
        return exposure(rpc,row,folder,retry,state,a,A,scans,drops)
    finally:
        rpc.simPause(False)


def exposure(rpc,row,folder,retry,state,a,A,scans,drops):
    actor,ch=row["actor"],row["channel"]
    p,yaw=row["ned"],row["yaw"]
    for _ in range(3):
        zero=decode(views(rpc,ch,(5,))[0])
    on_ok=label(rpc,actor,42)
    for _ in range(2):
        views(rpc,ch,(5,))
    frames=views(rpc,ch)
    rgb,dz_native,dz,seg=map(decode,frames)
    t0=int(frames[0].time_stamp)
    state2=rpc.getMultirotorState(vehicle_name=DRONE)
    b,B=estimated(state2)
    off_ok=label(rpc,actor,0)
    for _ in range(2):
        views(rpc,ch,(5,))
    repeat=views(rpc,ch,(1,2,5))
    dz_b,dep_b,off=map(decode,repeat)
    again_ok=label(rpc,actor,42)
    for _ in range(3):
        on_b=decode(views(rpc,ch,(5,))[0])
    again_off=label(rpc,actor,0)
    center,axes=optical(a,A,ch)
    camera=NED_ENU@np.asarray(xyz(frames[0].camera_position))
    measured=NED_ENU@matrix(quaternion(frames[0].camera_orientation))@OPTICAL_FRD
    delta=np.clip((np.trace(axes.T@measured)-1.)*.5,-1.,1.)
    angle=float(np.degrees(np.arccos(delta)))
    # Diagnostic gates concern the *reference*. Never remove an inaccurate navigation pose.
    stable=check_pose(rpc,p,yaw)
    stamps=[int(f.time_stamp) for f in frames]
    origins=[xyz(f.camera_position) for f in frames+repeat]
    attitudes=[quaternion(f.camera_orientation) for f in frames+repeat]
    repeated=float(np.mean(np.isclose(dz,dz_b,rtol=.005,atol=.04)))
    same_centers=max(math.dist(origins[0],pt) for pt in origins)<.01
    same_dirs=max(np.linalg.norm(matrix(q)-matrix(attitudes[0])) for q in attitudes)<.002
    if not (stable and same_centers and same_dirs and repeated>.95):
        raise RuntimeError("reference exposure has not stabilized "
                           f"pose={stable} origins={same_centers} attitudes={same_dirs} "
                           f"depth_agreement={repeated:.5f}")
    gt,mask=reference(dz,zero,seg,off,on_b,on_ok and off_ok and again_ok and again_off,stable)
    if not gt["reference_verified"] and retry<3:
        raise RuntimeError("unstable instance stencil")
    # Check projection conventions independently at non-edge pixels.
    vv,uu=np.indices(dz.shape)
    true_range=dz*np.sqrt(1.+((uu-255.5)/256.)**2+((vv-255.5)/256.)**2)
    ref256=cv2.resize(true_range,(256,256),interpolation=cv2.INTER_AREA)
    compare=(ref256<70)&(dz_native>0)&np.isfinite(dz_native)
    diff=np.abs(ref256[compare]-dz_native[compare])
    obj=rpc.simGetObjectPose(actor)
    actor_pos=xyz(obj.position)
    if not all(map(math.isfinite,actor_pos)):
        actor_pos=None
    gt.update(static_render_lock=True,camera_enu=camera.tolist(),axes_enu=measured.tolist(),
              camera_error_m=math.dist(camera,center),camera_error_deg=angle,
              actual_actor=actor_pos,anchor=row["anchor"],repeat_ratio=repeated,
              repeat_perspective=float(np.mean(np.isclose(dz_native,dep_b,rtol=.005,atol=.04))),
              planar_vs_perspective=np.quantile(diff,[.5,.95]).tolist() if len(diff) else [],
              frame_stamps=stamps,frame_centers=origins,frame_quaternions=attitudes,
              scan_pose_check=[s[2] for s in scans],attempt=retry,
              measured_body=show(rpc.simGetVehiclePose(vehicle_name=DRONE)))
    # Off-axis reference plane and sensor range have different raster sizes and types.
    raw_dir=folder/"sensor"/row["id"]
    score_dir=folder/"evaluation"/row["id"]
    raw_dir.mkdir(parents=True,exist_ok=True)
    score_dir.mkdir(parents=True,exist_ok=True)
    if not cv2.imwrite(str(raw_dir/"image.png"),rgb):
        raise IOError("lossless reference write")
    if not cv2.imwrite(str(raw_dir/"rgb.jpg"),rgb,[cv2.IMWRITE_JPEG_QUALITY,95]):
        raise IOError("RGB write")
    for key,m in (("before",zero),("after",off),("on",seg),("repeat_on",on_b),("mask",mask.astype("uint8")*255)):
        if not cv2.imwrite(str(score_dir/(key+".png")),m):
            raise IOError("label write")
    np.savez_compressed(score_dir/"plane.npz",planar=dz,repeat=dz_b)
    write_json(score_dir/"reference.json",gt)
    legal=[s for s in scans if 0<=t0-s[0]<=10**9]
    # Preserve missing/stale scans as evidence, without making them valid.
    np.savez_compressed(raw_dir/"lidar.npz",**{"s%d"%k:v[1] for k,v in enumerate(legal)})
    np.savez_compressed(raw_dir/"depth.npz",perspective=dz_native)
    write_json(raw_dir/"sensor.json",dict(
        camera=ch,time_ns=t0,depth_ns=stamps[1],query=row["query"],
        first_body_enu=a.tolist(),first_flu_to_enu=A.tolist(),first_ns=int(state.timestamp),
        last_body_enu=b.tolist(),last_flu_to_enu=B.tolist(),last_ns=int(state2.timestamp),
        scans_ns=[s[0] for s in legal],point_counts=[len(s[1]) for s in legal],
        after_exposure=sum(s[0]>t0 for s in scans),drops=drops))
    paths=[p for d in (raw_dir,score_dir) for p in d.iterdir() if p.is_file()]
    return dict(id=row["id"],stored=True,attempt=retry,
                hashes={str(p.relative_to(folder)):hashlib.sha256(p.read_bytes()).hexdigest()
                        for p in sorted(paths)})


def process(folder,rows,exe=None):
    folder.mkdir(exist_ok=True,parents=True)
    plan=folder/"plan.json"
    payload=canonical(rows)
    if plan.exists() and plan.read_bytes()!=payload:
        raise ValueError("refusing to change a frozen sample list")
    if not plan.exists():
        plan.write_bytes(payload)
    index=folder/"capture.jsonl"
    done={}
    if index.exists():
        for line in index.read_bytes().splitlines():
            record=json.loads(line)
            if record.get("stored"):
                for p,h in record["hashes"].items():
                    if hashlib.sha256((folder/p).read_bytes()).hexdigest()!=h:
                        raise ValueError("capture digest changed")
                done[record["id"]]=record
    pending=[r for r in rows if r["id"] not in done]
    if not pending:
        return
    run=folder/("ue-"+str(time.time_ns()))
    run.mkdir()
    t=time.monotonic()
    with fixture(run,**({"exe":exe} if exe else {})) as stack, index.open("a") as fp:
        rpc=connect(20)
        cfg=json.loads(rpc.getSettingsString())
        if cfg["Vehicles"][DRONE]["Sensors"][NAME]!=profile():
            raise RuntimeError("unverified LiDAR profile")
        if not rpc.simSetSegmentationObjectID(".*",0,True):
            raise RuntimeError("stencil layer unavailable")
        for ix,row in enumerate(pending):
            stack.check()
            for attempt in range(1,4):
                started=time.monotonic()
                try:
                    record=capture(rpc,row,folder,attempt)
                except Exception as e:
                    record=dict(id=row["id"],stored=False,attempt=attempt,error=type(e).__name__,
                                detail=str(e)[:180])
                record["elapsed_s"]=time.monotonic()-started
                print(json.dumps(record,separators=(",",":")),file=fp,flush=True)
                if record["stored"]:
                    break
                print("capture retry",record,flush=True)
            if ix%10==0 or ix+1==len(pending):
                print("capture",ix+1,len(pending),round(time.monotonic()-t,1),flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("out",type=Path)
    p.add_argument("--group",choices=("D","H","J"),default="D")
    p.add_argument("--calibrate",action="store_true")
    a=p.parse_args()
    batch=plans(a.group)
    if a.calibrate:
        if a.group!="D":
            p.error("calibration uses development objects only")
        batch=[r for r in batch if r["object"] in (28,23) and r["condition"] in (0,4,8,11,14,16,17,18)]
    process(a.out,batch)
