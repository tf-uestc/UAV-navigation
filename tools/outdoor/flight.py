"""Owned CabinLake simulator, independent of the blind-navigation task executor.

Fixed routes have no language or target annotations. They are isolated, model-free
motion probes. Their scores describe physical route following only. The video
demonstration has an explicit paid sensor front end and no motion injection.
"""
import argparse
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import time
from types import SimpleNamespace

from adapters.airsim.motion import Motion
from adapters.airsim.sim import Pose
from adapters.airsim.stack import Stack
from adapters.airsim.stream import DRONE
from benchmarks.uav_on.dataset import read_tasks
from benchmarks.uav_on.session import launch, Recorder, Limits
from navigation_core.continuous import Journal
from navigation_core.storage import write_json
from tools.experiments.continuous.resources import Monitor
from .probe import EXE


def canonical(data):
    return json.dumps(data,sort_keys=True,separators=(",",":"),ensure_ascii=True,allow_nan=False).encode()


def digest(f):
    return sha256(f.read_bytes()).hexdigest()


def dev_routes():
    pose=Pose.start(read_tasks(Path("outside/UAV-ON-data"),"CabinLake")[0]["start_pose"])
    e,n,z,yaw=pose.enu()
    def point(x,y=0.):
        return [e+x*math.cos(yaw)-y*math.sin(yaw),n+x*math.sin(yaw)+y*math.cos(yaw),z]
    def fixed(name,vs,kind="straight",fault=None,retarget=None):
        return dict(id=name,kind=kind,split="D",start_enu=[e,n,z],yaw_enu=yaw,
                    vertices=vs,gate_m=.5,timeout_s=205.,retarget_route=retarget,
                    trigger_m=2.,fault=fault,obstacle=None,unknown=None)
    return [fixed("warm",[point(1.4)]),fixed("line",[point(11.)]),
            fixed("turn",[point(5.),point(5.,4.)],"turn"),
            fixed("redirect",[point(9.)],"dynamic",retarget=[point(6.,2.5)])]+[
            fixed(f,[point(8.)],"fault",fault=f) for f in
            ("stale_map","stale_odom","planner_timeout","planner_stall","emergency_stop","cancel")]


def sim_mark(flight,log,event,**fields):
    import rospy
    start=time.monotonic_ns()
    value=int(flight.rpc.getMultirotorState(vehicle_name=DRONE).timestamp)
    log(event,sim_ns=value,mono_ns=(time.monotonic_ns()+start)//2,ros_ns=rospy.Time.now().to_nsec(),
        wall_ns=time.time_ns(),**fields)
    return value


class Trigger:
    def __init__(self,route):
        self.trigger=route.get("trigger_m")
        self.fault=route.get("fault")
        self.retarget=route.get("retarget_route")
        self.used=False

    def __call__(self,ctx):
        if (self.used or self.trigger is None or ctx["trajectory"] is None or
                ctx["distance_m"]<self.trigger or math.dist(ctx["velocity"],[0,0,0])<.15):
            return None
        self.used=True
        if self.retarget is not None:
            return dict(kind="retarget",route=self.retarget)
        return dict(kind=self.fault)


class TimedLimits(Limits):
    def __init__(self,recording,timeout):
        super().__init__(recording)
        self.deadline=math.inf
        self.timeout=timeout
        verify=self.check
        def check():
            verify()
            if time.monotonic()>self.deadline:
                raise TimeoutError("route time limit")
        self.check=check


def settle(flight,log,sim_start):
    # Capture the actual response after command completion/braking. No evaluator
    # pose or velocity is available to the controller or to stop selection.
    until=time.monotonic()+12.
    while time.monotonic()<until:
        flight.check()
        now=flight.rpc.getMultirotorState(vehicle_name=DRONE).timestamp
        if now-sim_start>=2_500_000_000:
            sim_mark(flight,log,"post_hold")
            return
        time.sleep(.04)
    raise TimeoutError("post-motion trace")


def document_map(flight,log):
    import rospy
    root="/ego_planner_node/"
    vals={k:rospy.get_param(root+k) for k in ("fsm/managed_control","fsm/require_known_space",
          "fsm/outdoor_rolling","grid_map/obstacles_inflation","grid_map/airsim_lidar",
          "grid_map/outdoor_lidar","grid_map/lidar_model","grid_map/resolution",
          "grid_map/max_ray_length","grid_map/local_update_range_x","grid_map/local_update_range_z",
          "grid_map/local_update_range_y","grid_map/enable_independent_cloud","grid_map/virtual_ceil_height",
          "manager/max_vel","manager/max_acc","manager/stop_to_stop","fsm/planning_horizon",
          "manager/planning_horizon")}
    log("map_config",settings=vals,use_sim_time=rospy.get_param("/use_sim_time"),
        mount_z=flight.planner.lidar.mount_z,depth_publisher=flight.depth is not None,
        laser_receipts=flight.planner.lidar.summary(),session=flight.planner.ready[1])


def exercise(flight,route,folder,log,proof,video=None):
    trigger=Trigger(route) if route.get("retarget_route") is not None or route.get("fault") else None
    flight.stationary()
    flight.planner.on_map_session=lambda: document_map(flight,log)
    launch(flight,log)
    proof["start_ok"]=True
    with Recorder(flight.telemetry,folder,kinematics=True) as trace:
        limits=TimedLimits(trace,route["timeout_s"])
        flight.monitor=limits
        sim_mark(flight,log,"recorder_start",journal_mono_s=log.start,trace_mono_s=trace.begin)
        if video is not None:
            video.begin()
        try:
            vertices=route["vertices"] if video is None else video.recognize(flight)
            if not vertices:
                raise ValueError("no admissible route")
            sim_mark(flight,log,"flight_begin",vertices=vertices)
            limits.deadline=time.monotonic()+limits.timeout
            ok=False
            try:
                generation=flight.follow_route(vertices,inject=trigger)
                if trigger and not trigger.used:
                    raise RuntimeError("motion event not exercised")
                ok=True
            finally:
                limits.deadline=math.inf
                t=sim_mark(flight,log,"flight_end",completed=ok)
                settle(flight,log,t)
            if video is not None:
                # The arrival image is obtained only after a full stationary
                # interval and is never a correction supplied to the tracker.
                video.recognize(flight,phase="finish")
                # Film the actual reaction interval instead of freezing or
                # extending the final frame in the encoder.
                confirmed=time.monotonic_ns()
                while True:
                    image_mark,_=video.frames.new(flight.check)
                    if image_mark["mono_ns"]-confirmed>=1_150_000_000:
                        break
                sim_mark(flight,log,"video_end")
            proof.update(complete=True,reason="completed",generation=generation)
        finally:
            if video is not None:
                video.close()
            flight.monitor=None


def build_hash(release):
    """Verify exact executable and source manifests for one independent run."""
    src=Path(release)
    records=json.loads(src.read_bytes())
    if any(digest(Path(name))!=expected for name,expected in records.items()):
        raise ValueError("released tree changed")
    import rospkg
    # Use the installed ROS package to locate the actual executable.
    pkg=Path(rospkg.RosPack().get_path("ego_planner"))
    binary=pkg.parent.parent/"lib/ego_planner/ego_planner_node"
    if not binary.is_file():
        raise ValueError("EGO not installed")
    return dict(ego=digest(binary),release=digest(src),px4=digest(Path(os.environ["SITL_BUILD"])/"bin/px4"))


def run(a):
    roster=dev_routes() if not a.manifest else json.loads(a.manifest.read_bytes())
    if not a.manifest:
        for task in roster:
            task.update(mount_z=a.mount_z if a.mount_z is not None else -.08,horizon=a.horizon or 2.8)
    elif a.horizon is not None:
        raise ValueError("use the declared manifest horizon")
    if len({r["id"] for r in roster})!=len(roster):
        raise ValueError("duplicate route")
    route=next(r for r in roster if r["id"]==a.name)
    e,n,z=map(float,route["start_enu"])
    pose=Pose((n,e,-z),math.remainder(math.pi/2-route["yaw_enu"],2*math.pi))
    video=route["kind"]=="video"
    probe=getattr(a,"clock_probe",False)
    if probe and (video or route["split"]!="D"):
        raise ValueError("only development probes are permitted")
    slot=int(os.getenv("UAV_EGO_SLOT","0"))
    if not a.execute:
        print(json.dumps(route))
        return
    if not a.folder or not a.release or not os.getenv("SITL_BUILD"):
        raise ValueError("explicit output and installed SITL build required")
    if a.manifest and a.manifest.read_bytes()!=canonical(roster):
        raise ValueError("noncanonical route manifest")
    if route["split"]!="D" and (sha256(canonical(roster)).hexdigest()!=a.frozen_sha or a.mount_z is not None):
        raise ValueError("unfrozen holdout manifest")
    if time.time()+route["timeout_s"]+150>=1798722720:
        raise RuntimeError("protect archive and shutdown window")
    spec=SimpleNamespace(stage="mission" if video else "smoke",controller="px4_sitl",motion="ego",
                         lidar=True,outdoor_lidar=True,rolling=a.mode,scene="CabinLake",
                         mount_z=a.mount_z if a.mount_z is not None else route.get("mount_z"),
                         call_limit=0,upstream=Path("outside/UAV_ON"),ue_user="uavsim",
                         horizon=route.get("horizon",2.8),
                         ue_bin=EXE,sitl_build=Path(os.environ["SITL_BUILD"]))
    folder=a.folder
    folder.mkdir(exist_ok=False,parents=True)
    journal=Journal(folder/"events.jsonl")
    (folder/"manifest.json").write_bytes(canonical(roster))
    write_json(folder/"route.json",route)
    proof=dict(stage="clock_probe" if probe else ("video" if video else "route"),reason="started",mode=a.mode,route_id=route["id"],
               run_id=folder.name,start_ok=False,complete=False,split=route["split"],slot=slot,
               native_clock="passthrough_epoch_uint32_ms",
               config_sha=None,manifest_sha=digest(folder/"manifest.json"),build_sha=None,
               started_ns=time.time_ns())
    write_json(folder/"attempt.json",proof)
    try:
        builds=build_hash(a.release)
        proof.update(build_sha=sha256(canonical(builds)).hexdigest(),builds=builds)
        write_json(folder/"attempt.json",proof)
        with Monitor(folder/"resources.jsonl") as mon, Stack(spec,pose,folder) as stack:
            proof["config_sha"]=digest(folder/"settings.json")
            flight=Motion(stack,journal)
            try:
                demo=None
                if video:
                    from .video import Demo
                    demo=Demo(route,folder,journal)
                if probe:
                    for _ in range(100):
                        flight.check()
                        if flight.airborne or flight.telemetry.link[1].armed:
                            raise RuntimeError("unexpected arming")
                        time.sleep(.05)
                    proof.update(reason="unarmed clock probe finished")
                else:
                    exercise(flight,route,folder,journal,proof,video=demo)
            finally:
                flight.close()
        write_json(folder/"host.json",mon.summary())
    except Exception as exc:
        proof.update(complete=False,reason=str(exc)[:190] if not video else type(exc).__name__,
                     error=type(exc).__name__)
        if not video:
            raise
        raise RuntimeError("video flight failed: "+type(exc).__name__) from None
    finally:
        proof.update(ended_ns=time.time_ns())
        write_json(folder/"attempt.json",proof)
        print(json.dumps(proof),flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("name")
    p.add_argument("mode",choices=("E0","E1","E2"))
    p.add_argument("--folder",type=Path)
    p.add_argument("--release",type=Path)
    p.add_argument("--manifest",type=Path)
    p.add_argument("--frozen-sha")
    p.add_argument("--mount-z",type=float)
    p.add_argument("--horizon",type=float,choices=(2.,2.8))
    p.add_argument("--execute",action="store_true")
    p.add_argument("--clock-probe",action="store_true")
    run(p.parse_args())
