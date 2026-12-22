"""Fixed-action migration of phase-2 search. No target pose or oracle in navigate()."""
import hashlib
import json
import math
import os
from pathlib import Path
import random
import time

import requests

from navigation_core import SearchPolicy, SCALE
from room_policy import write_json
from .data import REV, instruction
from .metrics import evaluate, export, report
from .sim import EndEpisode, Flight, Survey, MAX_ACTIONS

# Keep the SITL thresholds in normalized map units. No lookup of goal truth.
STANDOFF = 2.4*SCALE
RECHECK = .65*SCALE


class Calls:
    def __init__(self, limit, send):
        self.limit, self.send, self.used = limit, send, 0
        self.tokens, self.metered = 0, 0

    def __call__(self,*a,**kw):
        if self.used>=self.limit:
            raise EndEpisode('call_limit')
        self.used += 1
        response = self.send(*a,**kw)
        if response.ok:
            usage = response.json().get('usage') or {}
            if isinstance(usage.get('total_tokens'),int):
                self.tokens += usage['total_tokens']
                self.metered += 1
        return response


def face(flight, xy):
    x,y,_,heading = flight.pose.enu()
    if math.dist([x,y],xy)<.1:
        return
    delta = (math.degrees(math.atan2(xy[1]-y,xy[0]-x)-heading)+180)%360-180
    for _ in range(round(abs(delta)/15)):
        flight.act('rotl' if delta>0 else 'rotr')


def follow(flight, waypoints):
    # Quantize the existing measured route. Do not teleport to a site or turn for free.
    before = len(flight.trace)
    for xy in waypoints:
        if math.dist(flight.pose.enu()[:2],xy)<2.5:
            continue
        face(flight,xy)
        while True:
            now = math.dist(flight.pose.enu()[:2],xy)
            if math.dist(flight.pose.after('forward').enu()[:2],xy) >= now:
                break
            flight.act('forward')
    return len(flight.trace)>before


def navigate(flight, camera, policy, root):
    anchor = None
    for index in range(MAX_ACTIONS):
        folder = root/('step-%03d'%index)
        folder.mkdir()
        camera.out = folder
        camera.survey()
        target, site = policy.decide(folder)
        if target:
            point = [target[k] for k in 'xyz']
            x,y,z,_ = flight.pose.enu()
            dist = math.dist([x,y,z],point)
            if dist<=STANDOFF and anchor is not None and math.dist(anchor,point)<=RECHECK:
                flight.act('stop')
            anchor = point
            if dist<=STANDOFF:
                # Another independent, newly acquired observation before accepting.
                # When already aligned, Survey charges a turn out and back.
                face(flight, point[:2])
            elif abs(z-point[2])>math.dist([x,y],point[:2]):
                flight.act('ascend' if point[2]>z else 'descend')
            else:
                face(flight,point[:2])
                flight.act('forward')
            continue
        anchor = None
        if not site or not follow(flight,site.get('route') or [[site['x'],site['y']]]):
            raise EndEpisode('no_site')
    raise RuntimeError('episode did not consume its action budget')


def run_one(client, start, goal, policy_name, mode, root, calls):
    flight = Flight(client,start)
    camera = Survey(flight,mode,goal)
    policy = SearchPolicy(policy_name,camera,goal,post=calls)
    try:
        navigate(flight,camera,policy,root)
    except EndEpisode as e:
        return flight.trace,str(e)
    except RuntimeError as exc:
        # Invalid model answers count as failures. Transport errors remain pending.
        if str(exc) in ('room verification unavailable','bounded cloud retries exhausted; see receipts'):
            receipts = [*camera.out.glob('cloud-*.json'),*camera.out.glob('verify-*.json')]
            if receipts and all('reply' in json.loads(p.read_bytes()) for p in receipts):
                return flight.trace,'schema_failure'
        raise
    finally:
        write_json(root/'actions.json',flight.trace)


def selection(tasks, seed, count):
    if count is not None and not 1<=count<=len(tasks):
        raise ValueError('limit outside task count')
    rows = list(tasks)
    random.Random(seed).shuffle(rows)
    return rows[:count]


def code_hash():
    root = Path(__file__).resolve().parent.parent
    digest = hashlib.sha256()
    for path in sorted([*root.glob('*.py'),*(root/'uavon').glob('*.py')]):
        digest.update(path.name.encode())
        digest.update(path.read_bytes().replace(b'\r\n',b'\n'))
    return digest.hexdigest()


def manifest(args, tasks):
    return dict(revision=REV, source_sha256=code_hash(), scene=args.scene, mode=args.mode,
                policy=args.policy, seed=args.seed, max_actions=MAX_ACTIONS, call_limit=args.call_limit,
                model=os.environ.get('VLM_MODEL'), episodes=[str(t['episode_id']) for t in tasks],
                tasks_sha256=hashlib.sha256(json.dumps(tasks,sort_keys=True).encode()).hexdigest())


def batch(args, tasks, client_factory, send=requests.post):
    # Separate roots prevent mixing variants and metrics. Resume only exact manifests.
    root = args.out/args.scene/args.policy/args.mode
    root.mkdir(parents=True,exist_ok=True)
    frozen = manifest(args,tasks)
    lock = root/'manifest.json'
    if lock.exists():
        if json.loads(lock.read_bytes())!=frozen:
            raise ValueError('changed experiment, select another output directory')
    else:
        write_json(lock,frozen)
    client = None
    for task in tasks:
        key = str(task['episode_id'])
        dest = root/'episodes'/key
        if (dest/'result.json').exists():
            continue
        dest.mkdir(parents=True,exist_ok=True)
        attempt = dest/('attempt-%d'%time.time_ns())
        attempt.mkdir()
        calls = Calls(args.call_limit,send)
        start = time.monotonic()
        try:
            if client is None:
                client = client_factory(args.port)
            trace, reason = run_one(client,task['start_pose'],instruction(task),
                                    args.policy,args.mode,attempt,calls)
            row, logs = evaluate(task,trace,reason)
            row.update(elapsed_s=round(time.monotonic()-start,3),vlm_calls=calls.used,
                       tokens_reported=calls.tokens if calls.metered else None,
                       metered_calls=calls.metered,attempt=attempt.name)
            export(root/'official',args.scene,task,row,logs)
            write_json(dest/'result.json',row)
            print(key, reason, 'actions',row['steps'],'calls',calls.used,flush=True)
        except Exception as exc:
            # No automatic paid retries for outages or broken simulator sessions.
            write_json(attempt/'interruption.json',dict(error=type(exc).__name__,vlm_calls=calls.used))
            raise
        finally:
            report(root,frozen)
    return report(root,frozen)
