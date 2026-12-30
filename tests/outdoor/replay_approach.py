"""Offline equivalence check for the two approved D movie02 sensor captures only."""
import argparse
from dataclasses import asdict, replace
from hashlib import sha256
import io
import json
from pathlib import Path
from types import SimpleNamespace as Msg

import numpy as np

from adapters.airsim.geometry import Registration, optical
from adapters.ros.outdoor import SensorReader
from navigation_core.localization.transforms import transform
from navigation_core.outdoor import approach
from navigation_core.outdoor.contracts import TargetView
from tools.outdoor import video
from tools.outdoor.sensors import K512
from .test_ros_sensors import header, mount, rig


# Immutable pre-extraction fixture commitments. No labels, coordinates, detector or simulator calls.
EVENTS = "ddf2b1620c5428e635f1f0faa0a755eead548f5dd11bbbd557a9fb2fe3822555"
PACKETS = {
    "start": ("f155fcae80dd9f94efd19c8d3a862757c352e5c58294b1c89556b35c352b1e0c",
              "871f55d1b044446ad3a154875c59fd150576db3fb22606c69990abb6aa74824c",
              "469823e0f88c7cd74e0732ee36777a6d0c3f62ee1fb5ea62349c7121de3ee693"),
    "finish": ("07e2db9c6b08b175d34d92f5a497e5b59a194ff8aa3fbe3cc1c76ae1fe1758b6",
               "d5fe256273adb1a1e0ec1c5d753346719dce98b08560ad7bb3de994daefe8d2b",
               "a2878fdb1a905bd8eb9c67e21756da800e52cb400cc9711d50fe5e1104127b9a")}
BASELINE = {"start":"317508bf1167cde59af828cc72ba8b76a0eec7645c78174db4413d49739870a8",
            "finish":"467339eeeea5e3a585f8eb20346ce6cae048d18b4f6aad9d739923a2770bd190"}


def encoded(value):
    return json.dumps(value,sort_keys=True,allow_nan=False,separators=(",",":")).encode()


def pinned(path, expected):
    data = path.read_bytes()
    if sha256(data).hexdigest() != expected:
        raise ValueError("unexpected replay input")
    return data


def odometry(stamp, position, rotation):
    # Invert the recorded rotation into the xyzw fields of a ROS-like Odometry.
    r = rotation
    t = np.trace(r)
    sizes = np.r_[1.+2.*np.diag(r)-t, 1.+t]
    i = int(sizes.argmax())
    q = np.empty(4)
    q[i] = .5*np.sqrt(sizes[i])
    scale = 4.*q[i]
    anti = np.array([r[2,1]-r[1,2],r[0,2]-r[2,0],r[1,0]-r[0,1]])
    if i == 3:
        q[:3] = anti/scale
    else:
        q[3] = anti[i]/scale
        for j in range(3):
            if i != j:
                q[j] = (r[i,j]+r[j,i])/scale
    pose = Msg(position=Msg(**dict(zip("xyz",position))), orientation=Msg(**dict(zip("xyzw",q))))
    return Msg(header=header("map",stamp),child_frame_id="base_link",pose=Msg(pose=pose))


def sensor_inputs(reg, pose, scans, height, stamp, box):
    """Represent the same single-time AirSim scans as ROS-like PointCloud2 messages."""
    eye, axes = optical(np.zeros(3),np.eye(3),0)
    calibration = replace(rig(), enu_from_parent=transform(reg.t,reg.R),
                          body_from_lidar=mount(z=height), body_from_optical=transform(eye,axes),
                          max_age_ns=1_000_000_000,max_pose_gap_ns=150_000_000,max_range_m=70.05)
    poses = [odometry(s.stamp,s.body,s.attitude) for s in scans]
    poses.append(odometry(stamp,*pose))
    source = SensorReader(calibration,poses,clock_id="offline",now_ns=stamp)
    batches = []
    for scan in scans:
        data = np.asarray(scan.points,dtype="<f4").tobytes()
        pc = Msg(header=header("mid360",scan.stamp),height=1,width=len(scan.points),
                 fields=[Msg(name=k,datatype=7,offset=i*4,count=1) for i,k in enumerate("xyz")],
                 is_bigendian=False,point_step=12,row_step=len(data),data=data)
        batches.append(source.point_cloud2(pc,offset_field_ns=None))
    # F1 uses the recorded detector rectangle. No pixel values or synthetic detections enter it.
    fields = dict(header=header("camera_link_optical",stamp),width=512,height=512)
    rgb = Msg(**fields,encoding="rgb8",step=1536,data=bytes(512*1536),is_bigendian=False)
    info = Msg(**fields,K=K512.ravel().tolist(),D=[0.]*5)
    return source, (rgb,info,box), dict(intrinsics="K",scans=batches)


def compare(reg, pose, scans, height, stamp, box):
    camera,clouds,meta = video.assemble(reg,pose,scans,height,stamp)
    view = TargetView(camera,box,clouds)
    source, args, kwargs = sensor_inputs(reg,pose,scans,height,stamp,box)
    other = source.target_view(*args,**kwargs)
    np.testing.assert_array_equal(camera.K,other.camera.K)
    np.testing.assert_allclose(camera.origin,other.camera.origin,atol=1e-12,rtol=0.)
    np.testing.assert_allclose(camera.optical_to_enu,other.camera.optical_to_enu,atol=1e-12,rtol=0.)
    if other.box != view.box or len(other.scans) != len(clouds):
        raise ValueError("exposure mismatch")
    for a,b in zip(clouds,other.scans):
        if a.stamp_ns != b.stamp_ns:
            raise ValueError("scan time mismatch")
        np.testing.assert_allclose(a.origin,b.origin,atol=1e-12,rtol=0.)
        np.testing.assert_array_equal(a.points_enu,b.points_enu)
    advice = approach.suggest(view,meta["body"])
    ros = source.suggest(*args,**kwargs)
    # The archive has rotation matrices, not the source odometry quaternion.
    # Only the newly reconstructed ROS confidence may incur final-bit rounding.
    sim_data, ros_data = asdict(advice), asdict(ros)
    sim_conf = sim_data["measurement"].pop("confidence")
    ros_conf = ros_data["measurement"].pop("confidence")
    np.testing.assert_array_max_ulp(sim_conf,ros_conf,maxulp=8)
    if sim_data != ros_data:
        raise ValueError("adapters disagree")
    return advice, camera, meta, abs(sim_conf-ros_conf)


def replay(folder, events_file):
    events = [json.loads(row) for row in pinned(events_file,EVENTS).splitlines()]
    registration, = [e for e in events if e["event"] == "registered"]
    reg = Registration(np.zeros(3),0.,registration["translation"],0.)
    np.testing.assert_array_equal(reg.R,registration["transform"])
    result = {}
    for phase, hashes in PACKETS.items():
        det, capture, data = (pinned(folder/(phase+"-"+name),key) for name,key in
                              zip(("detection.json","measurement.json","lidar.npz"),hashes))
        meta = json.loads(capture)
        if sha256(data).hexdigest() != meta["raw_sha"]:
            raise ValueError("unbound sensor data")
        with np.load(io.BytesIO(data),allow_pickle=False) as raw:
            scans = [Msg(stamp=s["time_ns"],sim_stamp=s["time_ns"],body=np.array(s["body"]),
                         attitude=np.array(s["attitude"]),points=raw["scan%d"%i])
                     for i,s in enumerate(meta["scans"])]
        pose = reg.local(meta["body"]), np.asarray(meta["rotation"])
        advice, cam, rebuilt, delta = compare(reg,pose,scans,meta["mount_z"],meta["sim_ns"],json.loads(det)["box"])
        if any(meta[k] != v for k,v in rebuilt.items()):
            raise ValueError("recorded sensor pose changed")
        surface, = [e for e in events if e["event"] == "demo_surface" and e["phase"] == phase]
        measured = asdict(advice.measurement)
        if (surface["range_m"] != advice.range_m or
                encoded(measured) != encoded({k:surface[k] for k in measured})):
            raise ValueError("archived measurement changed")
        try:
            old_api = video.observation(cam,meta["body"],advice.measurement)
        except ValueError as exc:
            old_api = str(exc)
        digest = sha256(encoded([measured,advice.range_m,old_api])).hexdigest()
        if digest != BASELINE[phase]:
            raise ValueError("pre-extraction baseline changed")
        if phase == "start":
            command, = [e for e in events if e["event"] == "demo_observation"]
            if command["goal"] != old_api or tuple(old_api) != advice.observation_enu:
                raise ValueError("archived standoff changed")
        elif advice.observation_enu is not None or advice.reason != surface["reason"]:
            raise ValueError("abstention changed")
        result[phase] = dict(sha256=digest,scans=len(scans),support=advice.measurement.support,
                             range_m=advice.range_m,reason=advice.reason,ros_confidence_delta=delta)
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("packets",type=Path)
    parser.add_argument("events",type=Path)
    inputs = parser.parse_args()
    print(json.dumps(replay(inputs.packets,inputs.events),sort_keys=True,allow_nan=False))
