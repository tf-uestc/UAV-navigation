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


def generate(folder, iris, build, camera, imu, lidar):
    cfg = json.loads((ROOT / "configs/localization/rig.yaml").read_text())
    scan, module = build / "scan.csv", build / "plugin/libuav_mid360.so"
    if lidar and (not module.is_file() or
                  hashlib.sha256(scan.read_bytes()).hexdigest() != cfg["mid360"]["scan_sha256"]):
        raise ValueError("missing sensor module or invalid beam table")
    spec = cfg["camera"][camera]
    model = ET.parse(iris)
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
    optical_body = mounting(spec["xyz_rpy"])
    optical_body[:3,:3] = optical_body[:3,:3] @ [[0,0,1],[-1,0,0],[0,-1,0]]
    cam_lidar = inverse(optical_body) @ mounting(laser)
    settings = dict(camera=camera, imu=imu, body_imu=im, body_lidar=laser, body_camera=spec["xyz_rpy"],
                    extrin_calib=dict(extrinsic_T=imu_lidar[:3,3].tolist(),
                                      extrinsic_R=imu_lidar[:3,:3].ravel().tolist(),
                                      Rcl=cam_lidar[:3,:3].ravel().tolist(),
                                      Pcl=cam_lidar[:3,3].tolist()))
    (folder/"rig.json").write_text(json.dumps(settings, indent=2))
    return settings


if __name__ == "__main__":
    generate(Path(sys.argv[1]), Path(sys.argv[2]), Path(os.environ["UAV_RUNTIME_HOME"]),
             os.environ.get("UAV_CAMERA","default"), os.environ.get("UAV_IMU","internal"),
             os.environ.get("UAV_LOCALIZATION")=="fast_livo")
