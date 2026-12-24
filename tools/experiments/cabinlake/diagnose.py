import csv, json, math, statistics
from pathlib import Path
from collections import Counter,defaultdict
out=Path('report20')
rows=list(csv.DictReader(open(out/'episodes.csv',encoding='utf-8-sig')))
def read(path):return json.loads(path.read_bytes())
allrows=[]
def analyze(row):
    g,k=row['group'],row['episode_id']
    base=Path('twenty/CabinLake',g[0],'rot8' if g[1]=='8' else 'official4')
    d=base/'episodes'/k/row['attempt']
    task=read(next((base/'official').glob('CabinLake/*/task_'+k+'/object_description.json')))
    target=task['pose'][0]
    actions=read(d/'actions.json')
    idx=next((i for i,a in enumerate(actions) if math.dist(a['ned'],target)<20),None)
    stay=sum(math.dist(a['ned'],target)<20 for a in actions)
    decisions=sorted(d.glob('step-*/decision.json'))
    num_obs=len(list(d.glob('step-*/views.json')))
    idents=[read(p) for p in sorted(d.glob('step-*/identity.json'))]
    last=idents[-1].get('subject') if idents else None
    candidate_err=round(math.dist([last['y'],last['x'],-last['z']],target),2) if last else ''
    code=row['reason']
    if code=='schema_failure':
        lastfolder=sorted(d.glob('step-*'))[-1]
        errors=[read(p).get('invalid','') for p in sorted(lastfolder.glob('cloud-*.json'))]
        code='invalid_site' if errors==['unknown site']*2 else 'invalid_reply'
    elif code=='no_site':
        choices=read(decisions[-1].parent/'choices.json')
        code='no_choices' if not choices else 'no_move'
    elif code=='stop':code='success' if row['sr']=='1' else 'wrong_stop'
    return dict(group=g,episode=k,target=task['true_name'],size=task['size'],first_inside=idx,inside_steps=stay,
        observations=num_obs,decisions=len(decisions),verified=sum(r.get('verdict')=='matched' for r in idents),final_box_view=last['view'] if last else '',final_projection_err=candidate_err,
        cause=code,osr=int(row['osr']),steps=int(row['steps']),turns=int(row['turns']),distance=float(row['dts']))
for r in rows:allrows.append(analyze(r))
with open(out/'diagnostics.csv','w',newline='',encoding='utf-8-sig') as f:
    w=csv.DictWriter(f,fieldnames=list(allrows[0]));w.writeheader();w.writerows(allrows)
for g in ['A4','A8','D4','D8']:
    sub=[r for r in allrows if r['group']==g]
    print(g,len(sub),Counter(r['cause'] for r in sub),'missed',Counter(r['cause'] for r in sub if r['osr'] and r['cause']!='success'))
    print('stops',[(r['episode'],r['cause'],r['final_box_view'],r['final_projection_err']) for r in sub if r['cause'] in ('success','wrong_stop')])
    print('avg decisions,obs,totalturnfrac',round(statistics.mean(r['decisions'] for r in sub),2),round(statistics.mean(r['observations'] for r in sub),2),round(sum(r['turns'] for r in sub)/sum(r['steps'] for r in sub),3))
print('overall',Counter(r['cause'] for r in allrows))
