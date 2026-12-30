"""Diagnostics only. No test labels or simulator pose are accessible to the flight stack."""
import argparse
import json
import math
import time
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np

from adapters.airsim.stack import Stack
from adapters.airsim.sim import Pose
from adapters.airsim.stream import DRONE, connect, xyz, quaternion
from adapters.airsim.outdoor import NAME, points_flu, profile

EXE = Path("/home/uavsim/CabinLake/CabinLake/Binaries/Linux/CabinLake-Linux-Shipping")


def fixture(folder, exe=EXE):
    args = SimpleNamespace(upstream=Path("outside/UAV_ON"), scene="CabinLake", controller="simpleflight",
                           motion="fixture", outdoor_lidar=True, sensor_fixture=True, ue_user="uavsim",
                           ue_bin=exe)
    return Stack(args, Pose((0., 0., 0.), 0.), folder)


def views(rpc, channel, kinds=(0,2,1,5)):
    import airsim
    frames = rpc.simGetImages([airsim.ImageRequest(str(channel), k, k in (1,2), False) for k in kinds],
                              vehicle_name=DRONE)
    if len(frames)!=len(kinds):
        raise RuntimeError("incomplete capture")
    for k, f in zip(kinds, frames):
        if f.width != (256 if k==2 else 512) or f.width!=f.height:
            raise RuntimeError(("bad image", k,f.width,f.height))
    return frames


def decode(f):
    if f.pixels_as_float:
        return np.asarray(f.image_data_float,np.float32).reshape(f.height,f.width)
    return np.frombuffer(f.image_data_uint8,np.uint8).reshape(f.height,f.width,-1)[:,:,:3].copy()


def locate(rpc, p, yaw):
    import airsim
    rpc.simSetVehiclePose(airsim.Pose(airsim.Vector3r(*p), airsim.to_quaternion(0.,0.,yaw)),
                          True, vehicle_name=DRONE)


def show(pose):
    return [xyz(pose.position),quaternion(pose.orientation)]


def probe(out):
    out.mkdir(exist_ok=False, parents=True)
    with fixture(out):
        rpc=connect(20)
        cfg=json.loads(rpc.getSettingsString())
        print("settings",cfg["Vehicles"][DRONE]["Sensors"][NAME],flush=True)
        print("settings match",cfg["Vehicles"][DRONE]["Sensors"][NAME]==profile())
        print("objects",rpc.simListSceneObjects(".*([fF]ood|Boat_01a|[Cc]ooler).*")[:24])
        name="SM_food_cart_193"
        print("label",rpc.simGetSegmentationObjectID(name),show(rpc.simGetObjectPose(name)))
        print("reset",rpc.simSetSegmentationObjectID(".*",0,True))
        print("set",rpc.simSetSegmentationObjectID(name,42,False),rpc.simGetSegmentationObjectID(name))
        locate(rpc, [-161.,162.,-2.5], 0.)
        time.sleep(.6)
        print("vehicle",show(rpc.simGetVehiclePose(vehicle_name=DRONE)))
        for i in range(4):
            imgs=views(rpc,i)
            print("channel",i,[(f.image_type,f.width,round(f.time_stamp/1e9,4)) for f in imgs],
                  [xyz(imgs[0].camera_position),quaternion(imgs[0].camera_orientation)])
            b,dep,dz,mask=map(decode,imgs)
            cv2.imwrite(str(out/("c%d.jpg"%i)),b)
            cv2.imwrite(str(out/("m%d.png"%i)),mask)
            print("depth",dep[128,128],dz[256,256],"colors",np.unique(mask.reshape(-1,3),axis=0)[:7].tolist())
        prev=0
        for j in range(6):
            d=rpc.getLidarData(lidar_name=NAME,vehicle_name=DRONE)
            pts=np.asarray(d.point_cloud).reshape(-1,3)
            if len(pts):
                r=np.linalg.norm(pts,axis=1)
                el=np.degrees(np.arctan2(-pts[:,2],np.linalg.norm(pts[:,:2],axis=1)))
                print("cloud", len(pts),np.quantile(r,[0,.1,.9,1]),np.quantile(el,[0,.1,.9,1]),
                      "delta", (d.time_stamp-prev)/1e9, show(d.pose))
                try:
                    print("usable",len(points_flu(d.point_cloud)))
                except Exception as e:
                    print("reject",str(e))
                np.savez_compressed(out/("scan-%d.npz"%j),points=pts.astype(np.float32))
            prev=d.time_stamp
            time.sleep(.085)
        print("vehicle2",show(rpc.simGetVehiclePose(vehicle_name=DRONE)))
        print("state",show(rpc.getMultirotorState(vehicle_name=DRONE).kinematics_estimated))
        print("DONE",flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("out",type=Path)
    probe(p.parse_args().out)
