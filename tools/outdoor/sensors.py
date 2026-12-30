"""Sensor-side readers. No access to object labels, scoring or simulator APIs."""
import json
from pathlib import Path
import numpy as np
import cv2

from navigation_core.outdoor.contracts import CameraModel, Cloud, TargetView
from navigation_core.interfaces import Frame, PoseENU
from navigation_core.geometry.projection import project
from adapters.airsim.geometry import optical
from adapters.airsim.outdoor import OFFSET_FRD
from adapters.airsim.sim import CAMERAS

K512 = np.array([[256.,0,255.5],[0,256.,255.5],[0,0,1.]])
K256 = np.array([[128.,0,127.5],[0,128.,127.5],[0,0,1.]])


def read_observation(folder):
    m=json.loads((folder/"sensor.json").read_bytes())
    p=np.array(m["first_body_enu"],float)
    r=np.array(m["first_flu_to_enu"],float)
    if np.linalg.norm(np.array(m["last_body_enu"])-p)>.012 or np.linalg.norm(
            np.array(m["last_flu_to_enu"])-r)>.002:
        raise ValueError("stationary rig moved")
    eye,axes=optical(p,r,m["camera"])
    cam=CameraModel(m["time_ns"],512,512,K512,eye,axes,CAMERAS[m["camera"]][0])
    origin=p+r@(OFFSET_FRD*[1,-1,-1])
    scans=[]
    with np.load(folder/"lidar.npz",allow_pickle=False) as packet:
        if len(packet.files)!=len(m["scans_ns"]):
            raise ValueError("scan index mismatch")
        for k,t in enumerate(m["scans_ns"]):
            if t<=m["first_ns"] or t>cam.stamp_ns:
                raise ValueError("unbracketed scan")
            local=packet["s%d"%k]
            if len(local)!=m["point_counts"][k]:
                raise ValueError("incomplete cloud")
            scans.append(Cloud(t,origin+local@r.T,origin))
    return cam,tuple(scans)


def native_depth(folder):
    with np.load(folder/"depth.npz",allow_pickle=False) as f:
        dep=f["perspective"]
    if dep.shape!=(256,256):
        raise ValueError("invalid range image")
    return dep


def quantize(dep):
    v=(np.clip(np.nan_to_num(dep,nan=0.),0,100)/100*255).astype(np.uint8)
    out=v.astype(np.float32)*(100./255)
    out[v==255]=100.
    return out


def legacy(camera, box, depth, directory):
    """Call the unmodified repository R0 code. Standalone directory per request."""
    from navigation_core.outdoor.contracts import Estimate
    obs=Frame("view0",camera.stamp_ns,PoseENU(*camera.origin,0.),"range",
              tuple(map(tuple,camera.optical_to_enu)))
    np.savez(str(directory/"view0.npz"),depth=quantize(depth))
    out=project(directory,dict(K=K256.flatten().tolist(),frames=[obs.record()],max_depth=100.),
                dict(view=0,box=list(box)))
    if out is None:
        return Estimate(None,None,"R0",0.,0,"legacy_no_measurement")
    return Estimate(tuple(out[k] for k in "xyz"),None,"depth_legacy",1.,out["support"])


def view_for(camera,scans,box,depth=None):
    scaled=None if depth is None else cv2.resize(depth,(camera.width,camera.height),
                                                 interpolation=cv2.INTER_NEAREST)
    return TargetView(camera,tuple(box),scans,scaled)
