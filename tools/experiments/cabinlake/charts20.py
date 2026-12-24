from audit20 import *
import html,base64,datetime
def plot(batch,i):
    canvas=np.full((1130,1660,3),248,np.uint8)
    navy=(61,41,22);red=(50,56,216);teal=(126,122,0);blue=(190,77,25)
    def txt(pt,s,col=navy,scale=.53,w=1):
        cv2.putText(canvas,s,pt,cv2.FONT_HERSHEY_SIMPLEX,scale,col,w,cv2.LINE_AA)
    txt((32,52),'CabinLake   /   Navigation tracks',scale=1.07,w=2)
    txt((34,89),'Top view, north up    |    blue: commanded    gray: measured    green: start    red: end    +: target    ring: 20 m horizontal radius',scale=.62)
    for row,(ep,name) in enumerate(batch):
        gg=['A4','A8','D4','D8']
        xyz=[p['ned'] for g in gg if (g,ep) in paths for p in paths[g,ep][0]]
        if not xyz:continue
        goal=next(paths[g,ep][2] for g in gg if (g,ep) in paths)
        xy=np.array(xyz+[np.array(goal)+[20,20,0],np.array(goal)-[20,20,0]])[:,:2]
        center=(xy.min(0)+xy.max(0))/2;scale=min(230/max(np.ptp(xy[:,0]),1.),330/max(np.ptp(xy[:,1]),1.))
        for col,g in enumerate(gg):
            x,y=25+col*408,118+row*333
            cv2.rectangle(canvas,(x,y),(x+389,y+316),(255,255,255),-1)
            txt((x+14,y+27),g+'   /   '+ep+'  '+name,scale=.59,w=2)
            if (g,ep) not in paths:continue
            a,b,t=paths[g,ep]
            def pix(ned):
                return (int(x+195+scale*(ned[1]-center[1])),int(y+157-scale*(ned[0]-center[0])))
            cv2.circle(canvas,pix(t),int(scale*20),(217,232,249),-1,cv2.LINE_AA)
            cv2.drawMarker(canvas,pix(t),navy,cv2.MARKER_CROSS,16,2)
            for trace,c,w in [(b,(185,185,185),5),(a,blue,2)]:
                pts=np.array([pix(p['ned']) for p in trace])
                cv2.polylines(canvas,[pts],False,c,w,cv2.LINE_AA)
            cv2.circle(canvas,tuple(pts[0]),8,teal,-1,cv2.LINE_AA)
            cv2.circle(canvas,tuple(pts[-1]),5,red,-1,cv2.LINE_AA)
            r=next(r for r in data if r['group']==g and r['episode_id']==ep)
            txt((x+13,y+302),'%s  /  %.2f m  /  %d steps'%(r['reason'],r['dts'],r['steps']),red if not r['sr'] else teal)
    cv2.imwrite(str(out/f'tracks-{i}.png'),canvas)
alltasks=[(r['episode_id'],r['name']) for r in data if r['group']=='A4']
for i in range(0,len(alltasks),3):plot(alltasks[i:i+3],i//3)
def stats():
    summary=[]
    for g in ('A4','A8','D4','D8'):
        rows=[r for r in data if r['group']==g]
        if not rows:continue
        s=dict(group=g,n=len(rows))
        for k in ['sr','osr','dts','spl','collision','steps','turns','path_m','elapsed_s','vlm_calls']:
            s[k]=round(statistics.mean(r[k] for r in rows),5)
        for k in ['input_tokens','output_tokens','cached','estimated_cny']:
            s[k]=sum(r[k] for r in rows)
        summary.append(s)
    savecsv('summary.csv',summary)
    return summary
summary=stats()
def draw_check():
    for row in data:
        g=row['group'];ep=row['episode_id']
        if row['reason']!='stop':continue
        root=base/g[0]/('official4' if g.endswith('4') else 'rot8')/'episodes'/ep/row['attempt']
        imgs=[]
        for p in sorted(root.glob('*/identity.json'))[-2:]:
            sub=read(p).get('subject')
            if not sub:continue
            im=cv2.imread(str(p.parent/('view%d.jpg'%sub['view'])))
            x,y,r,b=[round(v*.512) for v in sub['box']]
            cv2.rectangle(im,(x,y),(r,b),(40,62,255),2)
            imgs.append(im)
        if imgs:cv2.imwrite(str(out/(g+'-'+ep+'-match.jpg')),np.hstack(imgs))
draw_check()
print(summary)
