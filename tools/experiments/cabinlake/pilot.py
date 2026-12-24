"""Launch from repo with PYTHONPATH=tools/phase2. Keep observation and policy module unmodified."""
import argparse, json, time, os, math, sys
from pathlib import Path
import requests
from uavon.sim import SimClient, Flight, CAMERAS
from uavon.runner import batch, selection, manifest
from uavon.data import DEFAULT, read_tasks
from uavon.compare import compare
import numpy as np
import cv2

out=Path(os.getenv('CABINLAKE_OUT','test-results/cabinlake'))/'runs'
out.mkdir(exist_ok=True, parents=True)
tasks=selection(read_tasks(DEFAULT,'CabinLake'),42,3)
assert [str(t['episode_id']) for t in tasks]==['25','23','19']
os.environ['VLM_MODEL']='qwen3.8-omni-flash'
def log(path,data):
    with open(path,'a') as f:
        f.write(json.dumps(dict(t=time.time(),**data))+'\n')

def probe():
    s=SimClient(41451)
    f=Flight(s,tasks[0]['start_pose'])
    def record(tag):
        p=s.rpc.simGetVehiclePose()
        q=s.api.to_eularian_angles(p.orientation)
        delta=math.dist(p.position.to_numpy_array(), f.pose.ned)
        dyaw=math.degrees(q[2]-f.pose.yaw)
        print(tag,delta,(dyaw+180)%360-180,'paused',s.rpc.simIsPause(),'collision',s.rpc.simGetCollisionInfo().has_collided,flush=True)
    record('reset')
    for i,(rgb,d,ts) in enumerate(s.images(range(4))):
        assert rgb.shape==(512,512,3) and d.shape==(256,256)
        assert np.any(d>0) and np.std(rgb)>1
        cv2.imwrite(str(out/('probe-%d.jpg'%i)),rgb)
        ang=s.api.to_eularian_angles(s.rpc.simGetCameraInfo(str(i)).pose.orientation)
        print(i,ts, np.percentile(d,[5,50,95]),np.degrees(ang),flush=True)
    for action in ['rotl','rotr','forward']:
        t=time.monotonic()
        f.act(action)
        record(action)
        print('seconds',time.monotonic()-t,flush=True)
    print('probe OK',flush=True)

class LoggedClient(SimClient):
    def track(self,name,pose,hit):
        p=self.rpc.simGetVehiclePose()
        angles=self.api.to_eularian_angles(p.orientation)
        actual=p.position.to_numpy_array().tolist()
        log(current/'physical.jsonl',dict(action=name,command=pose.ned,ned=actual,
            error=math.dist(pose.ned,actual),yaw_error=(math.degrees(angles[2]-pose.yaw)+180)%360-180,hit=bool(hit)))
    def reset(self,pose):
        super().reset(pose)
        self.track('reset',pose,False)
    def execute(self,name,pose):
        hit=super().execute(name,pose)
        self.track(name,pose,hit)
        return hit

def send(url,**kw):
    assert url=='https://dashscope.aliyuncs.com/compatible-mode/v1/chat/completions'
    r=requests.post(url,**kw)
    data=r.json() if r.ok else {}
    log(current/'billing.jsonl',dict(status=r.status_code,usage=data.get('usage'),model=data.get('model')))
    return r

def run():
    global current
    if not os.environ.get('VLM_API_KEY'): raise RuntimeError('Set VLM_API_KEY before running')
    configs=[]
    for pol,mode in [('A','official4'),('A','rot8'),('D','official4'),('D','rot8')]:
        a=argparse.Namespace(policy=pol,mode=mode,out=out,scene='CabinLake',seed=42,call_limit=32,port=41451)
        root=out/a.scene/pol/mode
        root.mkdir(parents=True,exist_ok=True)
        expected=manifest(a,tasks)

        path=root/'manifest.json'
        if path.exists():
            assert json.loads(path.read_bytes())==expected
        else:
            path.write_text(json.dumps(expected,indent=2))
        configs.append((a,root))
    for idx,task in enumerate(tasks):
        for a,root in configs:
            key=str(task['episode_id'])
            current=root/'episodes'/key
            if (current/'result.json').exists():continue
            print('START',time.strftime('%F %T'),a.policy,a.mode,key,flush=True)
            # Iterate exactly one row while keeping full manifest for future resumptions.
            from uavon import runner
            original=runner.manifest
            runner.manifest=lambda args, rows: original(args,tasks)
            try: batch(a,[task],LoggedClient,send)
            finally: runner.manifest=original
            assert (current/'result.json').exists()
            print('DONE',time.strftime('%F %T'),a.policy,a.mode,key,flush=True)
    for i,j in [(0,1),(2,3),(0,2),(1,3)]:
        compare(configs[i][1],configs[j][1],out/('pair%d%d'%(i,j)))
    print('COMPLETE',flush=True)

if __name__=='__main__':
    if sys.argv[1]=='probe': probe()
    elif sys.argv[1]=='run': run()
