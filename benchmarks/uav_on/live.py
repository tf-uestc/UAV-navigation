"""AirSim binding for independent processes, with no scoring data exposed to SearchPolicy."""
import gzip
import json
import math
import os
from pathlib import Path
import socket
import tempfile
import time

import numpy as np
import requests

from adapters.airsim.sim import SimClient
from benchmarks.common.state import read, save, append, lines
from benchmarks.common.worker import main, start, stop
from benchmarks.common.scheduler import run
from benchmarks.common.results import checksum
from navigation_core.perception.vlm import API
from .dataset import instruction, selected, read_tasks
from .evaluator import evaluate, export
from .runner import Calls, run_one, manifest


def available(port):
    try:
        with socket.create_connection(("127.0.0.1",port),timeout=.3):
            return True
    except OSError:
        return False


class Engine:
    """One managed local Linux process per slot. Never kill an unknown port owner."""
    worker_module = "benchmarks.uav_on.live"
    def __init__(self, index, args):
        import pwd
        self.user = pwd.getpwnam(args.ue_user)
        if self.user.pw_uid == 0:
            raise ValueError("UE requires a non-root user")
        self.index, self.port = index, args.port + index - 1
        self.root = args.out.resolve()
        self.program = args.ue_bin.resolve()
        self.scene = args.scene
        self.settings = read(args.ue_settings)
        self.proc = None
        self.ready = False
        self.path = self.root/("worker-%d"%index)
        self.path.mkdir(exist_ok=True)

    def alive(self):
        return self.proc is not None and self.proc.poll() is None

    def ensure(self):
        if self.alive() and self.ready and available(self.port):
            return
        self.stop()
        if available(self.port):
            raise RuntimeError("port already in use %d" % self.port)
        for retry in range(3):
            home = Path(tempfile.mkdtemp(prefix="uavon-slot%d-"%self.index,dir="/tmp"))
            cfg = home/"settings.json"
            save(cfg, dict(self.settings,ApiServerPort=self.port,LocalHostIp="127.0.0.1"))
            os.chmod(cfg,0o644)
            os.chown(home,self.user.pw_uid,self.user.pw_gid)
            env = dict(HOME=str(home),USER=self.user.pw_name,LOGNAME=self.user.pw_name,
                       XDG_RUNTIME_DIR=str(home),TMPDIR=str(home),LANG="C.UTF-8",
                       PATH="/usr/local/bin:/usr/bin:/bin")
            cmd = [str(self.program),self.scene,"-RenderOffscreen","-NoSound","-NoVSync",
                   "--settings="+str(cfg),"-UserDir="+str(home),"-abslog="+str(home/"UE.log")]
            self.proc = start(cmd,self.path/("ue-%d.log"%time.time_ns()),env=env,
                              cwd=self.program.parents[3],user=self.user)
            append(self.root/"events.jsonl",event="engine",slot=self.index,home=str(home),
                   port=self.port,pid=self.proc.pid)
            for _ in range(120):
                if not self.alive():
                    break
                if available(self.port):
                    time.sleep(1)
                    self.ready = True
                    return
                time.sleep(.5)
            self.stop()
        raise RuntimeError("UE failed to start after three attempts")

    def stop(self):
        stop(self.proc)
        self.proc = None
        self.ready = False


class Instrumented(SimClient):
    def __init__(self, port, folder):
        self.folder = folder
        super().__init__(port)

    def record(self, action, pose, hit):
        p = self.rpc.simGetVehiclePose()
        actual = p.position.to_numpy_array().tolist()
        angle = self.api.to_eularian_angles(p.orientation)[2]
        append(self.folder/"physical.jsonl", action=action, command=pose.ned, ned=actual,
               error=math.dist(pose.ned,actual), yaw_error=(math.degrees(angle-pose.yaw)+180)%360-180,
               hit=bool(hit))

    def reset(self, pose):
        super().reset(pose)
        self.record("start",pose,False)

    def execute(self, action, pose):
        collision = super().execute(action,pose)
        self.record(action,pose,collision)
        return collision

    def images(self, cameras):
        data = super().images(cameras)
        for rgb,depth,stamp in data:
            if rgb is None or not np.any(np.isfinite(depth)&(depth>0)) or stamp <= 0:
                raise RuntimeError("invalid sensor data")
        if len(cameras)==1 and cameras[0]==1:
            info = self.rpc.simGetCameraInfo("1")
            yaw = self.api.to_eularian_angles(info.pose.orientation)[2]
            append(self.folder/"rear.jsonl",stamp=int(data[0][2]),yaw_ned=yaw)
        return data


class Transport:
    """Keep the exact JSON payloads, never the headers."""
    def __init__(self, folder):
        self.folder = folder
        self.count = 0
        (folder/"calls").mkdir()

    def __call__(self,url,**kwargs):
        if url != API:
            raise ValueError("unexpected endpoint")
        self.count += 1
        path = self.folder/"calls"/("%03d"%self.count)
        with gzip.open(str(path)+".request.json.gz","wt",encoding="utf8",compresslevel=1) as f:
            json.dump(kwargs["json"],f,ensure_ascii=False)
        t = time.monotonic()
        data,status = {},0
        try:
            r = requests.post(url,allow_redirects=False,**kwargs)
            status = r.status_code
            if status in (401,403):
                raise RuntimeError("credential rejected")
            if r.ok:
                data = r.json()
                save(path.with_suffix(".response.json"),data)
            return r
        finally:
            usage = data.get("usage") or {}
            inp = usage.get("prompt_tokens",0)
            out = usage.get("completion_tokens",0)
            cached = (usage.get("prompt_tokens_details") or {}).get("cached_tokens",0)
            # Historical pricing assumption from cabinlake20, not a provider invoice.
            append(self.folder/"billing.jsonl",number=self.count,status=status,model=data.get("model"),
                   seconds=round(time.monotonic()-t,3),usage=usage,tokens=usage.get("total_tokens",0),
                   estimated_cny=(inp*.8-cached*.7+out*2.7)/1e6)


def trial(cfg,job,folder):
    import cv2
    cv2.setNumThreads(1)
    os.environ["VLM_MODEL"] = cfg["model"]
    if os.environ.get("UAV_ON_KEY_FILE"):
        os.environ["VLM_API_KEY"] = Path(os.environ["UAV_ON_KEY_FILE"]).read_text().strip()
    if not os.environ.get("VLM_API_KEY"):
        raise ValueError("missing credentials")
    task = next(t for t in read_tasks(Path(cfg["data"]),cfg["scene"]) if str(t["episode_id"])==job["episode"])
    port = cfg["port"]+job["slot"]-1
    save(folder/"task.json",task)
    started = time.monotonic()
    client = Instrumented(port,folder)
    calls = Calls(cfg["call_limit"],Transport(folder))
    variant = job["policy"] if cfg.get("variants") else None
    trace,reason = run_one(client,task["start_pose"],instruction(task),"A" if variant else job["policy"],
                           cfg["mode"],folder,calls,cfg["max_actions"],variant)
    bills = list(lines(folder/"billing.jsonl"))
    if reason == "schema_failure" and bills and bills[-1]["status"] != 200:
        raise RuntimeError("VLM transport")
    row,logs = evaluate(task,trace,reason,cfg["max_actions"])
    row.update(elapsed_s=round(time.monotonic()-started,3),vlm_calls=calls.used,
               tokens_reported=calls.tokens if calls.metered else None,metered_calls=calls.metered,
               api_seconds=sum(b["seconds"] for b in bills),estimated_cny=sum(b["estimated_cny"] for b in bills),
               observations=len(list(folder.glob("step-*/views.json"))),port=port)
    export(folder/"official",cfg["scene"],task,row,logs)
    return row


def ordered(tasks, policies, scene):
    by_id = {str(t["episode_id"]):t for t in tasks}
    leading = ["45","29","25"] if scene=="CabinLake" else []
    order = list(dict.fromkeys([i for i in leading if i in by_id]+list(by_id)))
    return [{"episode":e,"policy":p,"id":"%s-%s-%s"%(scene,e,p)}
            for i,e in enumerate(order) for p in (policies if i%2==0 else policies[::-1])]


def launch(a):
    if not (a.ue_bin and a.ue_settings):
        raise ValueError("dynamic mode requires --ue-bin and --ue-settings")
    tasks = selected(a)
    cfg = manifest(a,tasks)
    cfg.pop("policy")
    labels = cfg.get("variants") or a.policies
    jobs = ordered(tasks,labels,a.scene)
    cfg.update(backend="airsim",jobs=jobs,port=a.port,data=str(a.data.resolve()),
               git=os.environ.get("UAV_ON_REVISION"),settings_sha=checksum(a.ue_settings),
               engine_sha=checksum(a.ue_bin),policies=labels)
    return run(cfg,a.out,a.workers,a.resume,6 if a.pilot else None,
               factory=lambda index:Engine(index,a),cores=a.cores)


if __name__ == "__main__":
    main(trial)
