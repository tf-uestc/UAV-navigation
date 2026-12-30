"""SITL demonstration only: record real images, recognise and approach via EGO.

The stationary target's observed foreground is a standoff reference. No route
vertex is taken from the fixture file, the scene API, or the evaluator.
"""
from dataclasses import asdict
from hashlib import sha256
import json
import math
import re
from pathlib import Path
import threading
import time

import cv2
import numpy as np

from adapters.airsim.geometry import optical
from adapters.airsim.stream import DRONE,connect
from navigation_core.outdoor.contracts import CameraModel,Cloud,TargetView
from navigation_core.outdoor.foreground import estimate
from navigation_core.storage import write_json
from .grounding import detect
from .sensors import K512


def observation(cam,body,measurement):
    """Hold altitude and stop 4 m (horizontal) from a measured surface."""
    if (measurement.source!="lidar" or measurement.surface_enu is None or
            measurement.confidence<.42 or measurement.support<3):
        raise ValueError("no supported LiDAR foreground")
    surface=np.asarray(measurement.surface_enu)
    x=np.asarray(body,float)
    uv,z=cam.project(surface)
    if (x.shape!=(3,) or not np.isfinite(x).all() or z<=0 or
            not (0<=uv[0]<cam.width and 0<=uv[1]<cam.height) or
            not 0<measurement.range_m(cam)<=20.):
        raise ValueError("outside demonstration envelope")
    heading=surface[:2]-x[:2]
    distance=float(np.linalg.norm(heading))
    if not 6.<=distance<=21.:
        raise ValueError("no useful approach at the safe standoff")
    goal=x.copy()
    goal[:2]+=(distance-4.)*heading/distance
    return goal.tolist()


class Frames:
    """A separate AirSim image client. No kinematics or simulator poses are requested."""
    def __init__(self,root):
        self.root=Path(root)
        self.dest=self.root/"frames"
        self.dest.mkdir()
        self.stop=threading.Event()
        self.error=None
        self.latest=None
        self.thread=threading.Thread(target=self.loop,daemon=True)

    def loop(self):
        rpc=None
        try:
            import airsim
            rpc=connect(4)
            request=airsim.ImageRequest("0",airsim.ImageType.Scene,False,False)
            last=0
            n=0
            with (self.root/"frames.jsonl").open("x") as log:
                while not self.stop.is_set():
                    wall=time.monotonic_ns()
                    frame,=rpc.simGetImages([request],vehicle_name=DRONE)
                    done=time.monotonic_ns()
                    stamp=int(frame.time_stamp)
                    if stamp<last or stamp<=0 or frame.width!=512 or frame.height!=512:
                        raise RuntimeError("unexpected exposure or image clock")
                    if stamp==last:
                        self.stop.wait(.006)
                        continue
                    color=np.frombuffer(frame.image_data_uint8,dtype=np.uint8).reshape(512,512,-1)[:,:,:3].copy()
                    ok,data=cv2.imencode(".png",color,[cv2.IMWRITE_PNG_COMPRESSION,1])
                    if not ok:
                        raise RuntimeError("recording failed")
                    file="%06d.png"%n
                    (self.dest/file).write_bytes(data)
                    meta=dict(index=n,file=file,sim_ns=stamp,mono_ns=(wall+done)//2,rpc_ms=(done-wall)*1e-6,
                              sha256=sha256(data).hexdigest())
                    print(json.dumps(meta,separators=(",",":")),file=log,flush=True)
                    self.latest=(meta,color)
                    n+=1
                    last=stamp
                    self.stop.wait(max(.003,.080-(time.monotonic_ns()-wall)*1e-9))
        except BaseException as e:
            self.error=type(e).__name__
        finally:
            if rpc is not None:
                rpc.client.close()

    def check(self):
        if self.error:
            raise RuntimeError("camera recorder "+self.error)

    def new(self,check):
        start=time.monotonic_ns()
        while time.monotonic_ns()-start<5_000_000_000:
            check()
            self.check()
            shot=self.latest
            if shot and shot[0]["mono_ns"]>start:
                return shot
            time.sleep(.009)
        raise TimeoutError("no fresh video exposure")

    def close(self):
        self.stop.set()
        self.thread.join(6.)
        if self.thread.is_alive():
            raise RuntimeError("recorder did not finish")
        self.check()


def assemble(reg,pose,scans,height,stamp):
    """Calibrate an RGB exposure and earlier scans against the measured odometry."""
    p,R=pose
    body,att=reg.world(p),reg.R@R
    eye,axes=optical(body,att,0)
    cam=CameraModel(stamp,512,512,K512,eye,axes,"front")
    if not scans or not 0<=stamp-scans[-1].stamp<=200_000_000:
        raise ValueError("stale sensor packet")
    meta=[]
    clouds=[]
    for s in scans:
        if s.sim_stamp!=s.stamp or not 0<=stamp-s.stamp<=1_000_000_000:
            raise ValueError("unpaired scan clock")
        origin=reg.world(s.body+s.attitude@np.array([0.,0.,height]))
        cloud=Cloud(s.stamp,origin+s.points@(reg.R@s.attitude).T,origin)
        clouds.append(cloud)
        meta.append(dict(time_ns=s.stamp,body=s.body.tolist(),attitude=s.attitude.tolist(),
                         origin_enu=origin.tolist(),n=len(s.points)))
    return cam,tuple(clouds),dict(body=body.tolist(),rotation=att.tolist(),camera_origin=eye.tolist(),
               optical_to_enu=axes.tolist(),sim_ns=stamp,mount_z=height,scans=meta)


class Demo:
    def __init__(self,route,folder,log):
        fields={"id","kind","split","query","start_enu","yaw_enu","timeout_s","mount_z","horizon",
                "vertices","gate_m","retarget_route","trigger_m","fault","obstacle","unknown"}
        if (route["kind"]!="video" or route["split"]!="D" or route.get("vertices") or
                set(route)-fields or any(route.get(k) is not None for k in
                    ("retarget_route","trigger_m","fault","obstacle","unknown")) or
                not isinstance(route.get("query"),str) or
                not re.fullmatch(r"[A-Za-z][A-Za-z ,.'()-]{2,330}",route["query"])):
            raise ValueError("a demo cannot supply a route or fault")
        self.query=route["query"]
        self.root,self.log=Path(folder),log
        self.frames=Frames(folder)

    def begin(self):
        self.frames.thread.start()

    def recognize(self,flight,*,phase="start"):
        if phase not in ("start","finish"):
            raise ValueError("unknown capture")
        frame,image=self.frames.new(flight.check)
        now=frame["sim_ns"]
        pos=flight.telemetry.history.at(now,wait=.24)
        scans=flight.lidar_worker.at_exposure(now)[-5:]
        cam,clouds,meta=assemble(flight.registration,pos,scans,flight.planner.lidar.mount_z,now)
        raw=self.root/(phase+"-lidar.npz")
        np.savez_compressed(raw,**{"scan%d"%i:v.points for i,v in enumerate(scans)})
        write_json(self.root/(phase+"-measurement.json"),dict(meta,frame=frame,raw_sha=sha256(raw.read_bytes()).hexdigest()))
        self.log("demo_exposure",phase=phase,**frame)
        scaled=cv2.resize(image,(1024,1024),interpolation=cv2.INTER_CUBIC)
        rec,hit=detect(scaled,self.query,self.root.name+"-"+phase)
        result_ns=time.monotonic_ns()
        write_json(self.root/(phase+"-detection.json"),rec)
        self.log("demo_detection",phase=phase,index=frame["index"],stamp_ns=now,received_mono_ns=result_ns,
                 cached=hit,ledger_id=rec["ledger_id"],box=rec["box"],status=rec["status"],
                 cost_cny=0. if hit else rec["cost_cny"],model_s=rec["elapsed_s"])
        flight.check()
        self.frames.check()
        if rec["box"] is None:
            if phase=="start":
                raise ValueError("no visual identification")
            return None
        view=TargetView(cam,tuple(rec["box"]),clouds)
        result=estimate(view)
        self.log("demo_surface",phase=phase,mono_ns=time.monotonic_ns(),range_m=result.range_m(cam),
                 **asdict(result))
        if phase=="finish":
            return result
        if math.dist(flight.pose()[:3],meta["body"])>.12:
            raise ValueError("unsteady recognition position")
        goal=observation(cam,meta["body"],result)
        self.log("demo_observation",mono_ns=time.monotonic_ns(),position=meta["body"],goal=goal,standoff_m=4.)
        return [goal]

    def close(self):
        self.frames.close()
