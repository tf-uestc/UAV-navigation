"""Extend the frozen three-task pilot. Copy verified pilot artifacts, then only execute missing rows."""
import pilot as p
from uavon import runner
from subset import selection
from uavon.metrics import report, evaluate
from uavon.compare import compare
from pathlib import Path
import shutil, json, os, sys, subprocess, time, traceback, re, hashlib
def read(file): return json.loads(file.read_bytes())
out=p.out.parent/'twenty'
def normalize(a,task,root):
    k=str(task['episode_id'])
    dest=root/'episodes'/k
    r=read(dest/'result.json')
    assert r['episode_id']==k and r['vlm_calls']<=32 and r['steps']<=150
    actions=read(dest/r['attempt']/'actions.json')
    expected,_=evaluate(task,actions,r['reason'])
    assert all(r[key]==value for key,value in expected.items())
    desc=list((root/'official'/'CabinLake').glob('*/task_'+k+'/object_description.json'))
    assert len(desc)==1 and read(desc[0])==task
    assert (desc[0].parent/'log/trajectory.jsonl').is_file()
    return r

def setup():
    tasks=selection(p.read_tasks(p.DEFAULT,'CabinLake'))
    assert len(tasks)==20 and tasks[:3]==p.tasks
    configs=[]
    for pol,mode in [('A','official4'),('A','rot8'),('D','official4'),('D','rot8')]:
        a=p.argparse.Namespace(policy=pol,mode=mode,out=out,scene='CabinLake',seed=42,call_limit=32,port=41451)
        old=p.out/a.scene/pol/mode
        assert read(old/'manifest.json')==p.manifest(a,p.tasks)
        root=out/a.scene/pol/mode
        frozen=p.manifest(a,tasks)
        if not root.exists():
            for t in p.tasks:normalize(a,t,old)
            temp=root.with_name('.'+mode+'-'+str(os.getpid()))
            shutil.copytree(old,temp)
            (temp/'manifest.json').write_text(json.dumps(frozen,indent=2))
            report(temp,frozen)
            temp.rename(root)
        assert read(root/'manifest.json')==frozen
        for t in p.tasks:
            assert normalize(a,t,old)==normalize(a,t,root)
        configs.append((a,root))
    return tasks,configs

def check(tasks,configs):
    for a,root in configs:
        rows=[normalize(a,t,root) for t in tasks]
        assert len(rows)==20
        summary=report(root,read(root/'manifest.json'))
        assert summary['pending']==0 and summary['start_inside']['count']==0
        raw=subprocess.check_output([sys.executable,'outside/UAV_ON/utils/classify_metric.py','--base_root',str(root/'official')],encoding='utf-8')
        (root/'official-check.txt').write_text(raw)
        assert int(re.search(r'Total Tasks\s*:\s*(\d+)',raw)[1])==20
        for k,pat,mult in [('sr',r'\(SR\): ([\d.]+)',100),('osr',r'\(OSR\): ([\d.]+)',100),('dts',r'All\s+: ([\d.]+)',1),('spl',r'Failure\): ([\d.]+)',100)]:
            assert abs(float(re.search(pat,raw)[1])-summary['all'][k]*mult)<.0051,(k,summary)
        print('SCORED',a.policy,a.mode,summary['all'],flush=True)
    for i,j in [(0,1),(2,3),(0,2),(1,3)]:
        c=compare(configs[i][1],configs[j][1],out/('pair%d%d'%(i,j)))
        assert c['paired']==20
    print('VERIFIED 80',time.strftime('%F %T'),flush=True)

def run():
    tasks,configs=setup()
    if sys.argv[1]=='check':return check(tasks,configs)
    assert sys.argv[1]=='run'
    if not os.environ.get('VLM_API_KEY'): raise RuntimeError('Set VLM_API_KEY before running')
    count=0
    frozen_manifest=runner.manifest
    runner.manifest=lambda a,subset:frozen_manifest(a,tasks)
    failures=[]
    for task in tasks:
        for a,root in configs:
            key=str(task['episode_id'])
            p.current=root/'episodes'/key
            if not (p.current/'result.json').exists():
                print('START',time.strftime('%F %T'),a.policy,a.mode,key,flush=True)
                try:
                    runner.batch(a,[task],p.LoggedClient,p.send)
                except Exception as ex:
                    traceback.print_exc()
                    if any(reason in str(ex) for reason in ('spawn collision','start mismatch','takeoff failed before episode','arm failed')):
                        print('UNSCORED START',key,a.policy,a.mode,flush=True)
                        failures.append([key,a.policy,a.mode])
                        if len(failures)>5:raise
                        continue
                    raise
                print('DONE',time.strftime('%F %T'),a.policy,a.mode,key,flush=True)
            r=normalize(a,task,root)
            count+=1
            print('PROGRESS',count,key,a.policy,a.mode,r['reason'],r['sr'],r['osr'],r['dts'],flush=True)
    runner.manifest=frozen_manifest
    if failures:raise RuntimeError('pending starts: '+str(failures))
    check(tasks,configs)
if __name__=='__main__':
    if len(sys.argv)!=2 or sys.argv[1] not in ('check','run'): raise SystemExit('choose check or run')
    run()
