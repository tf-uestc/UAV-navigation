import csv, cv2,numpy as np
from pathlib import Path
from collections import Counter
out=Path('report20')
rows=list(csv.DictReader(open(out/'episodes.csv',encoding='utf-8-sig')))
groups=['A4','A8','D4','D8']
eps=[(r['episode_id'],r['name']) for r in rows if r['group']=='A4']
rows={(r['group'],r['episode_id']):r for r in rows}
img=np.full((1070,1510,3),249,np.uint8)
dark=(60,40,18);teal=(115,120,4);gold=(94,187,248);grey=(235,232,229);white=(255,255,255)
def txt(x,y,s,size=.58,c=dark,w=1):
    cv2.putText(img,s,(x,y),cv2.FONT_HERSHEY_SIMPLEX,size,c,w,cv2.LINE_AA)
def rect(x,y,w,h,c):
    cv2.rectangle(img,(x,y),(x+w,y+h),c,-1)
txt(36,57,'CabinLake    /    UAV-ON',1.25,dark,2)
txt(38,95,'20 matched tasks     /     4 configurations     /     80 trials',.66)
txt(38,149,'EPISODE',.62,teal,2)
for i,(ep,name) in enumerate(eps):
    y=174+40*i
    txt(36,y+22,'#'+ep,.54)
    txt(90,y+22,name,.54)
    for j,g in enumerate(groups):
        x=306+j*109
        if i==0: txt(x+29,149,g,.68,dark,2)
        r=rows.get((g,ep))
        if not r:continue
        c=teal if int(r['sr']) else gold if int(r['osr']) else grey
        rect(x,y,99,34,c)
        val='%.1f'%float(r['dts'])
        txt(x+50-cv2.getTextSize(val,0,.54,1)[0][0]//2,y+23,val,.54,white if c==teal else dark)
rect(306,287,427,3,dark)
txt(36,1010,'Cells show final distance (m). First three rows: pilot.',.58)
txt(36,1042,'Remaining rows: selected for size and starting distance.',.58)
txt(815,150,'Success and oracle reach',.81,dark,2)
for idx,(name,col) in enumerate([('Success',teal),('Reached only',gold),('Neither',grey)]):
    x=820+212*idx;rect(x,183,22,22,col);txt(x+32,201,name,.56)
for j,g in enumerate(groups):
    rs=[r for (key,e),r in rows.items() if key==g]
    sr=sum(int(r['sr']) for r in rs);osr=sum(int(r['osr']) for r in rs)
    y=253+94*j
    txt(820,y+11,g,.73,dark,2)
    rect(894,y-12,440,29,grey)
    if osr:rect(894,y-12,22*osr,29,gold)
    if sr:rect(894,y-12,22*sr,29,teal)
    txt(1344,y+10,'%d / %d'%(sr,osr),.59,dark,2)
    txt(894,y+46,'SR %d%%     OSR %d%%'%(sr*5,osr*5),.53)
txt(815,662,'How the action budget was spent',.79,dark,2)
txt(818,701,'Mean turns within mean total action count',.58)
for j,g in enumerate(groups):
    rs=[r for (key,e),r in rows.items() if key==g]
    if not rs:continue
    tr=sum(int(r['turns']) for r in rs)/len(rs);allsteps=sum(int(r['steps']) for r in rs)/len(rs)
    y=740+68*j
    txt(820,y+19,g,.67,dark,2)
    rect(894,y,round(allsteps*2.7),24,(218,194,170))
    rect(894,y,round(tr*2.7),24,(147,86,37))
    txt(1305,y+19,'%.1f / %.1f'%(tr,allsteps),.57)
txt(820,1032,'4 = four cameras      8 = active yaw sweep',.62)
cv2.imwrite(str(out/'overview.png'),img)
cv2.imwrite('overview-preview.jpg',cv2.resize(img,(906,642)))
