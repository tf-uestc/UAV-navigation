from pathlib import Path
import json, re, sys, csv, subprocess, statistics, math
from collections import Counter
import numpy as np
import cv2
def read(p):return json.loads(p.read_bytes())
def lines(p):return [json.loads(l) for l in p.read_bytes().splitlines()] if p.exists() else []
base=Path('twenty/CabinLake')
out=Path('report20')
out.mkdir(exist_ok=True, parents=True)
data=[]
paths={}
prompts=[]
def savecsv(n,rows):
    if not rows:return
    with (out/n).open('w',encoding='utf-8-sig',newline='') as f:
        wr=csv.DictWriter(f,fieldnames=list(rows[0]))
        wr.writeheader()
        wr.writerows(rows)
def sheet(a,group,ep):
    steps=a/'step-000'
    ims=[]
    for i,p in enumerate(sorted(steps.glob('view*.jpg'))):
        img=cv2.imread(str(p))
        label=['FRONT','LEFT','RIGHT','DOWN'][i] if group.endswith('4') else ('LEFT %d deg'%(45*i) if i else 'FRONT')
        hdr=np.zeros((42,512,3),np.uint8)+30
        cv2.putText(hdr,group+'   '+ep+'   /   '+label,(14,28),0,.68,(250,250,250),1,cv2.LINE_AA)
        ims.append(np.vstack((hdr,img)))
    if len(ims) in [4,8]:
        k=len(ims)//2
        cv2.imwrite(str(out/(group+'-'+ep+'.jpg')),np.vstack([np.hstack(ims[:k]),np.hstack(ims[k:])]),[1,94])
for group in ['A4','A8','D4','D8']:
    g=base/group[0]/('rot8' if group[1]=='8' else 'official4')
    if not (g/'manifest.json').is_file():continue
    m=read(g/'manifest.json')
    assert len(set(m['episodes']))==20 and m['episodes'][:3]==['25','23','19']
    for ep in m['episodes']:
        d=g/'episodes'/ep
        if not (d/'result.json').exists():continue
        row=read(d/'result.json');a=d/row['attempt']
        actions=read(a/'actions.json')
        phys=lines(d/'physical.jsonl')[-len(actions):]
        task=next(t for t in read(Path(__file__).resolve().parents[3]/'outside/UAV-ON-data/valset/CabinLake.json') if str(t['episode_id'])==ep)
        assert [p['action'] for p in phys][1:]==[x['action'] for x in actions][1:]
        assert len(actions)==1+row['steps'] and row['steps']<=150 and row['vlm_calls']<=32
        target=task['pose'][0]
        paths[group,ep]=(actions,phys,target)
        dist=[math.dist(x['ned'],target) for x in actions]
        assert abs(row['dts']-dist[-1])<=.0051
        bill=lines(d/'billing.jsonl')
        tokens=[b['usage'] or {} for b in bill]
        it=sum(t.get('prompt_tokens',0) for t in tokens)
        ot=sum(t.get('completion_tokens',0) for t in tokens)
        cache=sum((t.get('prompt_tokens_details') or {}).get('cached_tokens',0) for t in tokens)
        dec=[read(p) for p in sorted(a.glob('*/decision.json'))]
        prev=''
        for p in sorted(a.glob('*/recognition.json'), key=lambda p:p.parent.name):
            q=read(p)['response'].get('next_prompt','')
            ctx=p.parent/'context.json'
            recv=read(ctx).get('received_next_prompt','') if ctx.exists() else ''
            if recv:
                assert recv==prev and any(recv in read(r)['prompt'] for r in ctx.parent.glob('verify-*.json'))
            if q or recv:prompts.append(dict(group=group,id=ep,step=p.parent.name,received=recv,generated=q))
            prev=q
        row=dict(group=group,name=task['true_name'],**row,closest=round(min(dist),2),final_physical=round(math.dist(phys[-1]['ned'],target),2),
            max_error=round(max(x['error'] for x in phys),2),max_yaw_error=round(max(abs(x['yaw_error']) for x in phys),2),
            n_decisions=len(dec),sightings=sum(bool(x['decision'].get('target')) for x in dec),confirmed=sum(bool(x['target']) for x in dec),
            all_http=len(bill),input_tokens=it,output_tokens=ot,cached=cache,estimated_cny=round((it*.8-cache*.7+ot*2.7)/1e6,7))
        data.append(row)
        if group.startswith('A'):sheet(a,group,ep)
        print(group,ep,row['reason'],row['dts'],row['steps'],row['turns'],row['vlm_calls'],row['max_error'],row['sightings'],row['confirmed'])
    if (g/'summary.json').exists() and read(g/'summary.json')['pending']==0:
        cmd=[sys.executable,str(Path(__file__).resolve().parents[3]/'outside/UAV_ON/utils/classify_metric.py'),'--base_root',str(g/'official')]
        output=subprocess.check_output(cmd,encoding='utf-8')
        (out/(group+'-official.txt')).write_text(output,encoding='utf-8')
        s=read(g/'summary.json')['all']
        assert s['count']==20
        for k,pat,mult in [('sr',r'\(SR\): ([\d.]+)',100),('osr',r'\(OSR\): ([\d.]+)',100),('dts',r'All\s+: ([\d.]+)',1),('spl',r'Failure\): ([\d.]+)',100)]:
            assert abs(float(re.search(pat,output)[1])-s[k]*mult)<.0051,(group,k,s,output)
savecsv('episodes.csv',data)
savecsv('prompts.csv',prompts)
print('totals',len(data),sum(r['estimated_cny'] for r in data),sum(bool(r['received']) for r in prompts))
