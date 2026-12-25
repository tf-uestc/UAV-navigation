"""Generate the sensor and LIO configs in this SITL run's private directory."""
import hashlib
import json
import os
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from navigation_core.localization.transforms import mounting, inverse

def pose(values):
    return " ".join(str(x) for x in values)


def contact_model(folder, iris, model, config):
    """Resolve only this instance's Iris include. Never edit the installed model."""
    profile=os.environ.get("UAV_LIO_CONTACT",config["profile"])
    if profile=="stock":
        return dict(profile=profile)
    if profile!="compliant":
        raise ValueError("invalid FAST-LIVO2 SITL contact profile")
    include=model.find(".//include[uri='model://iris']/uri")
    if include is None:
        raise ValueError("expected the PX4 Iris include")
    src=iris.parent.parent/"iris"
    body=ET.parse(src/"iris.sdf")
    ode=body.find("./model/link[@name='base_link']/collision[@name='base_link_inertia_collision']/surface/contact/ode")
    if ode is None:
        raise ValueError("missing Iris body contact surface")
    # Spread the collision impulse across ODE ticks at 250 Hz. The stock
    # rigid constraint can exceed the simulated PX4 accelerometer's 16 g.
    applied=dict(profile=profile)
    for key in ("kp","kd","max_vel"):
        value=float(config[key])
        if not 0 < value < float("inf"):
            raise ValueError("invalid contact parameter "+key)
        field=ode.find(key)
        if field is None:
            field=ET.SubElement(ode,key)
        field.text=str(value)
        applied[key]=value
    dest=folder/"models"/"iris_lio_contact"
    dest.mkdir(parents=True)
    (dest/"model.config").write_bytes((src/"model.config").read_bytes())
    body.write(dest/"iris.sdf")
    include.text="model://iris_lio_contact"
    return applied


def generate(folder, iris, build, camera, imu, lidar):
    cfg = json.loads((ROOT / "configs/localization/rig.yaml").read_text())
    scan, module = build / "scan.csv", build / "plugin/libuav_mid360.so"
    if lidar and (not module.is_file() or
                  hashlib.sha256(scan.read_bytes()).hexdigest() != cfg["mid360"]["scan_sha256"]):
        raise ValueError("missing sensor module or invalid beam table")
    spec = cfg["camera"][camera]
    model = ET.parse(iris)
    contact=contact_model(folder,iris,model,cfg["sitl_contact"]) if lidar else None
    model.find(".//include[uri='model://depth_camera']/pose").text = pose(spec["xyz_rpy"])
    if camera == "d435i":
        source = ROOT / "simulation/px4_gazebo_classic/models/depth_camera"
        dest = folder / "models/depth_camera"
        dest.mkdir(parents=True)
        (dest/"model.config").write_bytes((source/"model.config").read_bytes())
        depth = ET.parse(source/"depth_camera.sdf")
        for key, val in {"horizontal_fov":"hfov", "update_rate":"hz", "updateRate":"hz",
                         "clip/near":"near", "clip/far":"far", "pointCloudCutoff":"near",
                         "pointCloudCutoffMax":"far"}.items():
            depth.find(".//"+key).text = str(spec[val])
        depth.write(dest/"depth_camera.sdf")
    im = cfg["imu"][imu]
    laser = cfg["mid360"]["xyz_rpy"]
    if lidar or camera == "d435i":
        plugin = ET.SubElement(model.find("model"), "plugin", name="mid360", filename=str(module))
        for k,v in dict(csv=scan, mount=pose(laser), imu_mount=pose(im),
                        camera_mount=pose(spec["xyz_rpy"]), camera_imu=int(camera=="d435i"),
                        stride=cfg["mid360"]["stride"]).items():
            ET.SubElement(plugin,k).text=str(v)
    model.write(folder/"iris.sdf")
    imu_lidar = inverse(mounting(im)) @ mounting(laser)
    body_optical = mounting(spec["xyz_rpy"])
    body_optical[:3,:3] = body_optical[:3,:3] @ [[0,0,1],[-1,0,0],[0,-1,0]]
    cam_lidar = inverse(body_optical) @ mounting(laser)
    settings = dict(camera=camera, imu=imu, body_imu=im, body_lidar=laser, body_camera=spec["xyz_rpy"],
                    extrin_calib=dict(extrinsic_T=imu_lidar[:3,3].tolist(),
                                      extrinsic_R=imu_lidar[:3,:3].ravel().tolist(),
                                      Rcl=cam_lidar[:3,:3].ravel().tolist(),
                                      Pcl=cam_lidar[:3,3].tolist()))
    if contact is not None:
        settings["sitl_contact"]=contact
    (folder/"rig.json").write_text(json.dumps(settings, indent=2))
    return settings


if __name__ == "__main__":
    generate(Path(sys.argv[1]), Path(sys.argv[2]), Path(os.environ["UAV_RUNTIME_HOME"]),
             os.environ.get("UAV_CAMERA","default"), os.environ.get("UAV_IMU","internal"),
             os.environ.get("UAV_LOCALIZATION")=="fast_livo")
