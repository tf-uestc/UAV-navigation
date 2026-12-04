"""Supplementary camera-only test: both landmarks disappear at a real, reachable fork."""
import argparse
import json
import os
import signal
import socket
import subprocess
import sys
import time
from pathlib import Path
HERE=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(HERE))
from make_world import board, furniture
from room_world import room_world
from room_policy import write_json


def camera_trial(folder,half_width):
    folder.mkdir()
    tree=room_world("dual",0,False,True)
    world=tree.getroot().find("world")
    board(furniture(world,"junction_baffle",4.10,1.0),"panel",(0,0,1.55),
          (.14,2*half_width,3.1),".62 .61 .58")
    tree.write(str(folder/"fixture.world"),encoding="utf-8",xml_declaration=True)
    env=dict(os.environ,ROS_MASTER_URI="http://127.0.0.1:11425",GAZEBO_MASTER_URI="http://127.0.0.1:11426",
             ROS_IP="127.0.0.1",DISPLAY=":1",XAUTHORITY="/root/.Xauthority",GAZEBO_MODEL_DATABASE_URI="")
    env["GAZEBO_PLUGIN_PATH"]="/opt/ros/noetic/lib:"+env.get("GAZEBO_PLUGIN_PATH","")
    env["LD_LIBRARY_PATH"]="/usr/lib/x86_64-linux-gnu/gazebo-11/plugins:/opt/ros/noetic/lib:"+env.get("LD_LIBRARY_PATH","")
    handles=[]
    logs=[]
    def start(argv,name):
        f=(folder/(name+".log")).open("w")
        logs.append(f)
        h=subprocess.Popen(argv,env=env,stdout=f,stderr=subprocess.STDOUT,start_new_session=True)
        handles.append(h)
    try:
        for port in (11425,11426):
            with socket.socket() as sock:
                if sock.connect_ex(("127.0.0.1",port))==0:
                    raise RuntimeError("dedicated sensor test port already in use")
        start(["roscore","-p","11425"],"master")
        for _ in range(50):
            time.sleep(.2)
            if subprocess.call(["rosparam","list"],env=env,stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)==0:
                break
        subprocess.run(["rosparam","set","/use_sim_time","true"],env=env,check=True)
        start(["/opt/VirtualGL/bin/vglrun","-d","egl0","gzserver","--verbose","-s","libgazebo_ros_api_plugin.so",str(folder/"fixture.world")],"server")
        subprocess.run([sys.executable,str(HERE/"room_world.py"),"probe",str(folder),"--kind","dual",
                        "--seed","0"],env=env,check=True,timeout=180)
    finally:
        for h in reversed(handles):
            if h.poll() is None:
                os.killpg(h.pid,signal.SIGTERM)
                try:
                    h.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    os.killpg(h.pid,signal.SIGKILL)
                    h.wait()
        for f in logs:
            f.close()
    data=json.loads((folder/"visibility.json").read_text())
    peaks={loc:{k:max(row[k] for row in rows) for k in ("shelf","table","rod_shelf","rod_table")}
           for loc,rows in data["observations"].items()}
    qualified=(all(peaks["start"][k]>200 for k in ("shelf","table")) and all(v==0 for v in peaks["junction"].values()))
    write_json(folder/"occlusion-grade.json",dict(half_width=half_width,qualified=qualified,peaks=peaks))
    return data,qualified


def main(root):
    root.mkdir()
    for n,width in enumerate((1.64,1.78,1.91)):
        folder=root/("render-%d"%n)
        data,qualified=camera_trial(folder,width)
        if qualified:
            break
    else:
        raise RuntimeError("no fixture met both measured visibility criteria")
    # Replay only the two blind search decisions. No object pose enters the
    # navigation calls; metadata here are read solely by the independent grader.
    sub=root/"fixed"
    sub.mkdir()
    data["positions"]={k:data["positions"][k] for k in ("start","junction")}
    write_json(sub/"visibility.json",data)
    for name in data["positions"]:
        (sub/name).symlink_to((folder/name).resolve(),target_is_directory=True)
    from room_replay import replay,SHELF,TABLE
    records=[]
    for arm in "AB":
        for goal,task in (("shelf",SHELF),("table",TABLE)):
            result=root/(arm+"-"+goal)
            replay(sub,result,arm,task)
            row=json.loads((result/"replay.json").read_text())[-1]
            choices=json.loads((result/"junction/choices.json").read_text())
            candidate=next((c for c in choices if c["id"]==row["site"]),None)
            if not candidate or len(choices)<2:
                raise RuntimeError("hidden fork needs multiple reachable alternatives")
            records.append(dict(arm=arm,goal=goal,site=candidate["id"],candidates=len(choices),
                                correct_side=(candidate["y"]-1)*(1 if goal=="shelf" else -1)>0,
                                landmark_pixels=0))
    write_json(root/"comparison.json",records)
    print(json.dumps(records),flush=True)


if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("out",type=Path)
    main(ap.parse_args().out)
