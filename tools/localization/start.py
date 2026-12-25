"""Start the installed LIO process in an isolated simulated ROS graph."""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import rospy
import yaml
sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
from adapters.localization.bridge import Bridge, require_sim
from tools.localization.sitl_ekf import handover


def start_lio(ws, dest, rig, imu):
    require_sim()
    home=ws/"src/FAST-LIVO2/config"
    params=yaml.safe_load((home/"mid360_d435i.yaml").read_text())
    params["common"].update(img_en=0,lidar_en=1,imu_topic=imu,lid_topic="/uav/sim/mid360/lidar")
    params["extrin_calib"]=rig["extrin_calib"]
    params["imu"].update(imu_en=True,imu_int_frame=40,acc_cov=.002,gyr_cov=.0001)
    params["preprocess"].update(point_filter_num=1, scan_line=4,blind=.3)
    params["uav"].update(imu_rate_odom=True,gravity_align_en=False)
    params["evo"]["pose_output_en"]=False
    params["pcd_save"].update(pcd_save_en=False,colmap_output_en=False)
    params["image_save"]["img_save_en"]=False
    params["laserMapping"]=yaml.safe_load((home/"camera_pinhole.yaml").read_text())
    (dest/"lio.json").write_text(json.dumps(params,indent=2))
    for ns, values in params.items():
        rospy.set_param("/"+ns,values)
    env=dict(os.environ)
    env["LD_LIBRARY_PATH"]=str(ws/"devel/lib")+":"+env.get("LD_LIBRARY_PATH","")
    env["OMP_NUM_THREADS"]="2"
    return subprocess.Popen([str(ws/"devel/lib/fast_livo/fastlivo_mapping"),
            "__name:=laserMapping","/mavros/vision_pose/pose:=/uav/localization/unused_raw_pose"],
            cwd=dest,stdout=subprocess.DEVNULL,stderr=open(dest/"lio.err","wb"),env=env)


def main(dest, source):
    # Background shells can mark SIGINT ignored. Let rospy handle it explicitly.
    signal.signal(signal.SIGINT, signal.default_int_handler)
    rospy.init_node("uav_localization")
    require_sim()
    root=Path(json.loads((dest/"start.json").read_text())["owner"]["log"]).parent
    rig=json.loads((root/"rig.json").read_text())
    (dest/"rig.json").write_text(json.dumps(rig,indent=2))
    imu="/uav/sim/mid360/imu" if rig["imu"]=="internal" else "/mavros/imu/data_raw"
    bridge=Bridge(source,rig,imu)
    proc=None
    try:
        if source=="fast_livo":
            proc=start_lio(Path(os.environ["LIVOX_WORKSPACE"]),dest,rig,imu)
        ready=False
        while not rospy.is_shutdown():
            if proc and proc.poll() is not None:
                raise RuntimeError("FAST-LIVO2 exited: "+str(proc.returncode))
            state=bridge.tick()
            if state["fault"]:
                print(state,flush=True)
                raise RuntimeError(state["fault"])
            if state["valid"] and not ready:
                print(state,flush=True)
                if bridge.alignment is not None:
                    (dest/"map_from_local.json").write_text(json.dumps(bridge.alignment.map_from_local.tolist()))
                    handover(dest, require_sim)
                    if not bridge.tick()["valid"]:
                        raise RuntimeError("lost odometry during handover")
                (dest/"localization-ready").write_text(json.dumps(state))
                ready=True
            time.sleep(.1)
    finally:
        if proc and proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(5)
            except subprocess.TimeoutExpired:
                proc.terminate()
                proc.wait(5)


if __name__=="__main__":
    main(Path(sys.argv[1]).resolve(),sys.argv[2])
