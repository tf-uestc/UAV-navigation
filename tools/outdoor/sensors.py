"""Sensor-side readers. No access to object labels, scoring or simulator APIs."""
import json
from pathlib import Path
import numpy as np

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
    if not m["first_ns"]<=m["time_ns"]<=m["last_ns"]:
        raise ValueError("unbracketed exposure")
    # A recorded empty archive still requires both scan index lists.
    stamps,counts=m.get("scans_ns"),m.get("point_counts")
    if (not isinstance(stamps,list) or not isinstance(counts,list) or len(stamps)!=len(counts)
            or any(type(t) is not int for t in stamps)
            or any(type(n) is not int or n<0 for n in counts)):
        raise ValueError("invalid scan metadata")
    if any(a>=b for a,b in zip(stamps,stamps[1:])):
        raise ValueError("repeated or unordered scans")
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
        if len(packet.files)!=len(stamps) or set(packet.files)!={"s%d"%k for k in range(len(stamps))}:
            raise ValueError("scan index mismatch")
        for k,t in enumerate(stamps):
            if t<=m["first_ns"] or t>cam.stamp_ns:
                raise ValueError("unbracketed scan")
            local=packet["s%d"%k]
            if (not isinstance(local,np.ndarray) or local.dtype.kind not in "fiu"
                    or local.shape!=(counts[k],3)):
                raise ValueError("incomplete cloud")
            scans.append(Cloud(t,origin+local@r.T,origin))
    return cam,tuple(scans)


def native_depth(folder):
    with np.load(folder/"depth.npz",allow_pickle=False) as f:
        dep=f["perspective"]
    if dep.shape!=(256,256) or dep.dtype.kind!="f":
        raise ValueError("invalid range image")
    return dep


def stereo_observations(folder,cam,lateral):
    """Calibrated side RGB only. No rig plan, render pose, segmentation or depth."""
    from hashlib import sha256
    import cv2
    primary=sha256((folder/"sensor.json").read_bytes()).hexdigest()
    original=sha256((folder/"image.png").read_bytes()).hexdigest()
    others=[]
    inputs=[]
    for sign,suffix in ((-1,"-l"),(1,"-r")):
        side=lateral/(folder.name+suffix)
        if not (side/"side.json").is_file():
            return [],[]
        info=(side/"side.json").read_bytes()
        m=json.loads(info)
        body=np.asarray(m["first_body_enu"])
        att=np.asarray(m["first_flu_to_enu"])
        data=(side/"image.png").read_bytes()
        if (m["side"]!=sign or m["sensor_id"]!=folder.name or m["central_sha"]!=primary or
                m["exposure_sha"]!=original or sha256(data).hexdigest()!=m["png_sha"] or
                not cam.stamp_ns<m["first_ns"]<=m["time_ns"]<=m["last_ns"] or
                not np.linalg.norm(m["last_body_enu"]-body)<=.012 or
                not np.linalg.norm(m["last_flu_to_enu"]-att)<=.002 or
                CAMERAS[m["camera"]][0]!=cam.name):
            raise ValueError("mismatched secondary observations")
        eye,orientation=optical(body,att,m["camera"])
        right=cam.optical_to_enu.T@(eye-cam.origin)
        if (not np.linalg.norm(right-[.64*sign,0.,0.])<.015 or
                not np.linalg.norm(orientation-cam.optical_to_enu)<.002):
            raise ValueError("unexpected parallel rig calibration")
        color=cv2.imdecode(np.frombuffer(data,dtype=np.uint8),cv2.IMREAD_COLOR)
        if color is None or color.shape!=(512,512,3):
            raise ValueError("invalid secondary RGB")
        other=CameraModel(m["time_ns"],512,512,K512,eye,orientation,cam.name)
        others.append((other,color))
        inputs.append(dict(stamp_ns=m["time_ns"],side=sign,pose_sha=sha256(info).hexdigest(),
                           png_sha=m["png_sha"],baseline=right.tolist()))
    return others,inputs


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


def view_for(camera,scans,box):
    return TargetView(camera,tuple(box),scans)


def near_view(camera,box,depth,depth_ns):
    """Preserve the number of independent depth samples. Never upsample support."""
    cam=CameraModel(depth_ns,256,256,K256,camera.origin,camera.optical_to_enu,camera.name)
    return TargetView(cam,tuple(box),(),depth)
