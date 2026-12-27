"""H11 deterministic planar sensor harness. No flight, network, images or model replies."""
import argparse
from hashlib import sha256
import gzip
import json
import math
from pathlib import Path
import platform
import random
import tempfile
import time

import cv2
import numpy as np

from adapters.airsim.preview import preview
from navigation_core.exploration.adaptive import Adaptive, abstention
from navigation_core.exploration.grid import scaled_candidates
from navigation_core.exploration.robust import RobustRecovery
from navigation_core.exploration.scoring import supported_grid

ARMS = ("B9","no-look","B10","B11")
FAMILIES = ("cabins","aisles","courtyards")
START = 2026122800
N = 48
LIMIT = 60


def sha(value):
    return sha256(json.dumps(value,sort_keys=True,separators=(",",":")).encode()).hexdigest()


def scene(seed, family):
    rng = random.Random(seed)
    boxes = [[-54,-54,-52,54], [52,-54,54,54], [-54,-54,54,-52], [-54,52,54,54]]
    if family == "cabins":
        for i in range(-2,3):
            for j in range(-2,3):
                if not (i or j) or rng.random() < .15:
                    continue
                cx, cy = 19*i+rng.uniform(-3,3), 19*j+rng.uniform(-3,3)
                w, h = rng.uniform(3,6),rng.uniform(3,6)
                boxes.append([cx-w,cy-h,cx+w,cy+h])
    elif family == "aisles":
        for x in (-42,-25,-8,8,25,42):
            y = rng.uniform(-22,22)
            g = rng.uniform(5,9)
            w = rng.uniform(1.6,3.3)
            boxes.extend([[x-w,-40,x+w,y-g],[x-w,y+g,x+w,40]])
    elif family == "courtyards":
        for d in (14,32):
            for axis in (0,1):
                for sign in (-1,1):
                    g = rng.uniform(4.5,7)
                    c = rng.uniform(g-d+1,d-g-1)
                    for start,end in [(-d,c-g),(c+g,d)]:
                        x0,x1 = sign*d-1,sign*d+1
                        boxes.append([start,x0,end,x1] if axis else [x0,start,x1,end])
    else:
        raise ValueError("family")
    yaw = rng.uniform(-math.pi,math.pi)
    noise = [(rng.uniform(-math.pi,math.pi),rng.choice((-1,1))*math.radians(4)) for _ in range(12)]
    return np.array(boxes,dtype=float), yaw, noise


def hit(boxes, xy, rays, margin=0.):
    """First forward ray / rectangle intersection in metric units for unit vectors."""
    rays = np.asarray(rays)
    inv = np.divide(1.,rays,out=np.zeros_like(rays,dtype=float),where=rays!=0.)
    near, far = [], []
    for i in (0,1):
        lo = boxes[:,i]-margin-xy[i]
        hi = boxes[:,i+2]+margin-xy[i]
        a = inv[:,i,None]*lo
        b = inv[:,i,None]*hi
        parallel = rays[:,i,None] == 0.
        near.append(np.where(parallel, np.where((lo<=0)&(hi>=0),-np.inf,np.inf), np.minimum(a,b)))
        far.append(np.where(parallel,np.inf,np.maximum(a,b)))
    entry = np.maximum(np.maximum(near[0],near[1]),0)
    exit_ = np.minimum(far[0],far[1])
    return np.min(np.where(exit_ >= entry,entry,np.inf),axis=1)


def ground(boxes):
    x,y = np.mgrid[-50:51:2,-50:51:2]
    pts = np.column_stack((x.ravel(),y.ravel()))
    inside = ((pts[:,None,:] >= boxes[:,:2]-.5) & (pts[:,None,:] <= boxes[:,2:]+.5)).all(axis=2)
    return pts[~inside.any(axis=1)]


def visible(boxes, pose, points):
    delta = points-pose[:2]
    dist = np.linalg.norm(delta,axis=1)
    head = np.array([math.cos(pose[3]),math.sin(pose[3])])
    choice = (dist<=35) & ((delta@head) >= -dist*math.sqrt(.5)-1e-9)
    vec = delta[choice]/np.maximum(dist[choice,None],1e-9)
    choice[choice] = hit(boxes,pose,vec) > dist[choice]
    return choice


def sensor(boxes, pose, folder):
    frames = []
    folder.mkdir()
    for i, delta in enumerate((0.,math.pi/2,-math.pi/2)):
        yaw = pose[3]+delta
        c,s = math.cos(yaw), math.sin(yaw)
        matrix = [[s,0,c],[-c,0,s],[0,-1,0]]
        u = (np.arange(256)-127.5)/128
        d = np.column_stack((c+u*s,s-u*c))
        d /= np.linalg.norm(d,axis=1)[:,None]
        depth = np.minimum(hit(boxes,pose,d),100.).astype(np.float32)
        name = "view%d"%i
        np.savez(folder/(name+".npz"),depth=depth[None,:])
        frames.append(dict(id=name,pose=pose[:3]+[yaw],optical_to_world=matrix,depth_type="range"))
    views = dict(origin=pose, frames=frames, max_depth=100., K=[128,0,127.5,0,128,0,0,0,1])
    (folder/"views.json").write_text(json.dumps(views))


def controller(arm):
    if arm in ("B10","B11"):
        return RobustRecovery(preview,guarded=arm=="B11")
    return Adaptive("B9","discrete",preview,overrides={"look_limit":0} if arm=="no-look" else {})


def motion(pose, commands, noise, boxes):
    q = list(pose)
    advances = used = 0
    near = contact = False
    for cmd in commands:
        used += 1
        if cmd in ("rotl","rotr"):
            q[3] += math.pi/12*(1 if cmd=="rotl" else -1)
            continue
        if cmd != "forward":
            raise ValueError("unexpected command")
        if not advances and noise is not None:
            q[3] += noise[1]
        step = 5*np.array([math.cos(q[3]),math.sin(q[3])])
        if not advances and noise is not None:
            step += .4*np.array([math.cos(noise[0]),math.sin(noise[0])])
        length = np.linalg.norm(step)
        ray = step[None,:]/length
        near |= bool(hit(boxes,q,ray,2.)[0] <= length)
        if hit(boxes,q,ray,.5)[0] <= length:
            contact = True
            break
        q[0] += float(step[0])
        q[1] += float(step[1])
        advances += 1
    q[3] = math.remainder(q[3],2*math.pi)
    return q, used, advances, near, contact


def simulate(seed,family,arm,noisy,work):
    boxes, yaw, noise = scene(seed,family)
    mask = ground(boxes)
    pos = [0.,0.,10.,yaw]
    player = controller(arm)
    history, visits, trace = [],[],[]
    used = advances = looks = new_look = 0
    near = contact = after_look = False
    reason = "decision_limit"
    for decision in range(12):
        if used >= LIMIT:
            reason = "action_limit"
            break
        current = visible(boxes,pos,mask)
        if decision == 0:
            union = current.copy()
            initial = int(union.sum())
        fresh = int((current & ~union).sum())
        new_look += fresh if after_look else 0
        union |= current
        folder = work/("s%02d"%decision)
        sensor(boxes,pos,folder)
        visits.append(pos[:2])
        sites,_ = scaled_candidates(folder,history,visits)
        grid = supported_grid(folder,pos,history,True)
        history.append(folder)
        result = player.plan(pos,grid,sites,*abstention(),LIMIT-used,32-2*(decision+1))
        action = result["action"]
        after_look = action["kind"] == "look"
        if after_look:
            commands = ["rotl"]*action["count"]
            looks += 1
        elif action["kind"] == "visit":
            commands, _ = preview(pos,action["route"])
        elif action["kind"] == "halt":
            reason = action["reason"]
            commands = []
        else:
            raise ValueError("unexpected decision")
        if used+len(commands)>LIMIT:
            raise ValueError("budget")
        codes = "".join({"forward":"F","rotl":"L","rotr":"R"}[c] for c in commands)
        trace.append([*[round(z,5) for z in pos[:2]],round(pos[3],6),fresh,codes])
        if not commands:
            break
        pos, spent, steps, trigger, contact = motion(pos,commands,noise[decision] if noisy else None,boxes)
        used += spent
        advances += steps
        near |= trigger
        if contact:
            reason = "contact"
            break
    denominator = len(mask)-initial
    return dict(key=seed,family=family,arm=arm,noisy=noisy,scene=sha([boxes.tolist(),yaw,noise]),
                initial=initial,hidden=denominator,new=int(union.sum())-initial,
                fraction=(int(union.sum())-initial)/denominator,actions=used,forward=advances,
                looks=looks,look_new=new_look,near=int(near),contact=int(contact),
                scans=len(trace),reason=reason,trace=trace)


def batch(seed,family,root):
    rows = []
    for noisy in (False,True):
        for arm in ARMS:
            with tempfile.TemporaryDirectory(dir=root) as tmp:
                rows.append(simulate(seed,family,arm,noisy,Path(tmp)))
    if len({(r["scene"],r["initial"],r["hidden"]) for r in rows})!=1:
        raise ValueError("pairing")
    return rows


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out",type=Path)
    p.add_argument("--smoke",action="store_true")
    p.add_argument("--resume",action="store_true")
    p.add_argument("--source",required=True)
    args = p.parse_args()
    cv2.setNumThreads(1)
    args.out.mkdir(exist_ok=True,parents=True)
    provenance = dict(source=args.source,script=sha256(Path(__file__).read_bytes()).hexdigest(),
                      machine=platform.machine(),cv=cv2.__version__,numpy=np.__version__,smoke=args.smoke)
    all_rows, elapsed = [], 0.
    for i in range(3 if args.smoke else N):
        if (args.out.parent/"pause").exists() or (args.out/"pause").exists():
            raise RuntimeError("paused before next seed")
        seed = START-3+i if args.smoke else START+i
        family = FAMILIES[i if args.smoke else i//16]
        path = args.out/("%d.json"%seed)
        if path.exists():
            saved = json.loads(path.read_bytes())
            if not args.resume or saved["provenance"]!=provenance or len(saved["rows"])!=8:
                raise ValueError("stale")
        else:
            start = time.monotonic()
            rows = batch(seed,family,args.out)
            saved = dict(provenance=provenance,rows=rows,elapsed=time.monotonic()-start)
            tmp = path.with_suffix(".part")
            tmp.write_text(json.dumps(saved,separators=(",",":")))
            tmp.replace(path)
        all_rows.extend(saved["rows"])
        elapsed += saved["elapsed"]
        print(i+1,seed,round(elapsed,2),flush=True)
    dest = args.out/"paired.json.gz"
    with gzip.open(dest,"xt",encoding="ascii") as f:
        json.dump(dict(provenance=provenance,elapsed=elapsed,rows=all_rows),f,separators=(",",":"))
    print(sha256(dest.read_bytes()).hexdigest(),dest.stat().st_size)


if __name__ == "__main__":
    main()
