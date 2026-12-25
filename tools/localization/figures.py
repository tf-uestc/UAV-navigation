"""Render the actual registered returns and sampled trajectories, after landing."""
import json
import cv2
import numpy as np

BG=(249,247,244)
INK=(58,41,21)
GREY=(124,111,96)
SEA=(145,124,0)
ORANGE=(35,101,230)
PAPER=(255,255,255)
LINE=(226,221,215)
FONT=cv2.FONT_HERSHEY_SIMPLEX


def txt(a,x,y,s,size=.5,color=INK,weight=1):
    cv2.putText(a,str(s),(int(x),int(y)),FONT,size,color,weight,cv2.LINE_AA)


def save(path,a):
    path.write_bytes(cv2.imencode(".png",a)[1].tobytes())


def line(a,xy,c,w=2):
    cv2.polylines(a,[np.rint(xy).astype(np.int32)],False,c,w,cv2.LINE_AA)


def cloud(d,track):
    transform=d/"map_from_local.json"
    raw=d/"registered.xyzf"
    if not transform.is_file() or not raw.is_file():
        return None
    m=np.array(json.loads(transform.read_text()))
    p=np.fromfile(str(raw),dtype="<f4").reshape(-1,3)
    p=(p@m[:3,:3].T+m[:3,3])@track[5].T+track[6]
    return p[(p[:,2]>.20)&(p[:,2]<3.5)]


def projection(a,d,track,area,lims):
    x,y,w,h=area
    left,right,bottom,top=lims
    sx,sy=w/(right-left),h/(top-bottom)
    dx=min(sx,sy)
    def pixel(p):
        return (p[:,:2]-[(left+right)/2,(bottom+top)/2])*[dx,-dx]+[x+w/2,y+h/2]
    a[y:y+h,x:x+w]=PAPER
    for i in range(int(left),int(right)+1):
        for j in range(int(bottom),int(top)+1):
            u,v=pixel(np.array([[i,j]]))[0].astype(int)
            if x<u<x+w and y<v<y+h:
                cv2.circle(a,(u,v),1,LINE,2)
    p=cloud(d,track)
    if p is not None and len(p):
        uv=np.rint(pixel(p)).astype(int)
        u,v=uv.T
        ok=(u>=x)&(u<x+w)&(v>=y)&(v<y+h)
        count=np.zeros((h,w),np.uint16)
        np.add.at(count,(v[ok]-y,u[ok]-x),1)
        density=np.minimum(1,np.log1p(count)/np.log(6))
        density=cv2.GaussianBlur(density,(3,3),.48)
        a[y:y+h,x:x+w]=a[y:y+h,x:x+w]-density[:,:,None]*[97,114,137]
    def path(xyz,color,width):
        pts=pixel(xyz)
        cv2.polylines(a[y:y+h,x:x+w],[np.rint(pts-[x,y]).astype(np.int32)],False,color,width,cv2.LINE_AA)
    path(track[1],SEA,5)
    path(track[3],ORANGE,2)
    for xy,col in [(track[1][0],INK),(track[1][-1],SEA)]:
        u,v=pixel(xy[None,:])[0].astype(int)
        cv2.circle(a,(u,v),6,PAPER,-1,cv2.LINE_AA)
        cv2.circle(a,(u,v),4,col,-1,cv2.LINE_AA)
    u,v=x+14,y+h-13
    cv2.line(a,(u,v),(u+round(dx),v),INK,2)
    txt(a,u,v-6,'1 m',.40)


def route(d,track,out):
    a=np.full((920,1480,3),BG,np.uint8)
    t,g,_,e=track[:4]
    err=np.linalg.norm(e-g,axis=1)
    txt(a,42,53,"Localization  /  Two-room qualification",1.05,INK,2)
    txt(a,43,88,"Jetson    /    Gazebo Classic    /    MID-360 + IMU    /    FAST-LIVO2    /    PX4 SITL",.57,GREY)
    txt(a,1130,48,"Gazebo",.6,SEA,2)
    txt(a,1270,48,"Estimated",.6,ORANGE,2)
    txt(a,42,155,"01    Registered lidar returns",.68,INK,2)
    txt(a,42,184,"World XY   /   returns 0.2 to 3.5 m above ground",.5,GREY)
    projection(a,d,track,(42,208,690,605),(-2.6,8.5,-3.6,5.6))
    txt(a,42,854,"Start-aligned once   /   no fitted scale or end-point correction",.48,GREY)
    events=json.loads((d/"run/flight.json").read_text())["events"]
    for n,(label,truth,est,ylim) in enumerate([
            ("02    Altitude  (m)",g[:,2],e[:,2],max(2.5,1.1*g[:,2].max(),1.1*e[:,2].max())),
            ("03    3D position error  (m)",None,err,max(.1,1.15*err.max()))]):
        x,y,w,h=820,208+342*n,605,222
        txt(a,770,y-53,label,.68,INK,2)
        a[y:y+h,x:x+w]=PAPER
        for tick in np.linspace(0,ylim,5):
            v=int(y+h-tick*h/ylim)
            cv2.line(a,(x,v),(x+w,v),LINE,1)
            txt(a,x-47,v+4,"%.2f"%tick,.43,GREY)
        xx=x+w*(t-t[0])/(t[-1]-t[0])
        for name,stamp,_ in events[:-1]:
            # Older Jetson NumPy can return a float from round(np.float64).
            u=int(np.rint(np.interp(stamp,t,xx)))
            cv2.line(a,(u,y),(u,y+h),LINE,1)
            txt(a,u,y-9,name[:2] if "land" not in name else "L",.42,INK)
        for data,col,width in [(truth,SEA,4),(est,ORANGE,2)]:
            if data is not None:
                pts=np.column_stack((xx,np.clip(y+h-data*h/ylim,y,y+h)))
                line(a,pts,col,width)
        for sec in range(0,int(t[-1]-t[0])+1,30):
            u=np.interp(sec,t-t[0],xx)
            txt(a,u-5,y+h+24,str(sec),.43,GREY)
    txt(a,818,843,"Simulation time (s)    /    T1-T7 exercises    /    L landing",.48,GREY)
    txt(a,818,875,"3D RMSE  %.3f m         95th percentile  %.3f m"%(
        np.sqrt(np.mean(err**2)),np.percentile(err,95)),.54,INK,2)
    save(out,a)


def panorama(run,out):
    a=np.full((952,1544,3),BG,np.uint8)
    txt(a,34,47,"Through the doorway   /   8 synchronized RGB-D observations",.91,INK,2)
    txt(a,36,82,"Gazebo   /   D435i equivalent   /   optical depth (m)   /   black = no valid return",.53,GREY)
    scale=np.tile(np.linspace(0,255,300,dtype=np.uint8),(16,1))
    a[41:57,1196:1496]=cv2.applyColorMap(scale,cv2.COLORMAP_VIRIDIS)
    for k in range(6):
        txt(a,1192+59*k,79,str(2*k),.44,GREY)
    frames=json.loads((run/"views.json").read_text())["frames"]
    for i,frame in enumerate(frames):
        x,y=36+372*(i%4),112+412*(i//4)
        rgb=cv2.imdecode(np.frombuffer((run/(frame["id"]+".jpg")).read_bytes(),np.uint8),1)
        z=np.load(run/(frame["id"]+".npz"))["depth"]
        z[~np.isfinite(z)]=0.
        bad=z<=0
        z[bad]=0.
        depth=cv2.applyColorMap(np.uint8(np.clip(z*25.5,0,255)),cv2.COLORMAP_VIRIDIS)
        depth[bad]=0
        txt(a,x,y+12,"%02d   /   %+5.1f deg"%(i+1,np.degrees(frame["pose"][3])),.56,INK,1)
        txt(a,x+239,y+12,"t %.2f s"%frame["stamp"],.45,GREY)
        a[y+27:y+291,x:x+352]=cv2.resize(rgb,(352,264),interpolation=cv2.INTER_AREA)
        # A central horizontal strip is displayed at the same scale as the RGB.
        a[y+294:y+388,x:x+352]=cv2.resize(depth[155:326],(352,94),interpolation=cv2.INTER_NEAREST)
    txt(a,36,944,"Each depth strip shows rows 155-325 of the corresponding 640 x 480 image.",.44,GREY)
    out.write_bytes(cv2.imencode(".jpg",a,[cv2.IMWRITE_JPEG_QUALITY,92])[1].tobytes())


def descent(rows,out):
    """Compare three separate streams near the last descent in the same layout."""
    from tools.localization.metrics import read,track
    seed = max(r["seed"] for r,_,_ in rows)
    selected=[(r,tr,d) for r,tr,d in rows if tr is not None and
              r["scene"]=="two_room_backpacks" and r["seed"]==seed]
    if not selected:
        return
    a=np.full((185+246*len(selected),1410,3),BG,np.uint8)
    purple=(156,58,113)
    layout = "right" if seed == 242 else "left"
    txt(a,36,49,f"Landing altitude   /   Two rooms, {layout} layout, seed {seed}",.96,INK,2)
    txt(a,36,91,"Gazebo truth",.55,SEA,2)
    txt(a,218,91,"Navigation",.55,ORANGE,2)
    txt(a,385,91,"PX4 via MAVROS",.55,purple,2)
    txt(a,615,91,"Zero time: final descent through 0.4 m (sampled truth)",.51,GREY)
    for i,(r,tr,d) in enumerate(selected):
        ctrl=track(read(d/"samples.jsonl"),"px4")
        t,g,_,e=ctrl[:4]
        high=np.flatnonzero(g[:,2]>.4)
        if not len(high):
            raise ValueError("no airborne reference for descent plot")
        origin=t[high[-1]]
        x,y,w,h=202,124+i*246,1160,190
        a[y:y+h,x:x+w]=PAPER
        txt(a,36,y+43,r["group"],.9,INK,2)
        txt(a,36,y+87,"Peak |dz|",.46,GREY)
        txt(a,36,y+117,"%.2f m"%abs(r["px4_peak_dz_m"]),.58,purple,2)
        for sec in range(-12,13,4):
            u=x+int(round(w*(sec+12)/24))
            cv2.line(a,(u,y),(u,y+h),GREY if sec==0 else LINE,1)
            txt(a,u-12,y+h+23,"%+d"%sec,.43,GREY)
        for z in (2,0,-2,-4):
            v=y+int(round(h*(2.5-z)/7.5))
            cv2.line(a,(x,v),(x+w,v),LINE,1)
            txt(a,x-29,v+5,z,.45,GREY)
        for stamps,z,col,thick in [(t,g[:,2],SEA,6),(tr[0],tr[3][:,2],ORANGE,3),(t,e[:,2],purple,2)]:
            pts=np.column_stack(((stamps-origin+12)*w/24,(2.5-z)*h/7.5))
            line(a[y:y+h,x:x+w],pts,col,thick)
    txt(a,36,len(a)-22,"Altitude (m) vs time (s)   /   Start alignment only. Peak = largest absolute PX4 height error over the full run.",.48,GREY)
    save(out,a)


def grid(rows,out):
    left_only=all(r["seed"]==241 for r,_,_ in rows)
    if left_only:
        rows=rows[::2]+rows[1::2]
    columns = len(rows)//2 if left_only else 4
    a=np.full((169+338*(len(rows)//columns),max(1640,40+400*columns),3),BG,np.uint8)
    txt(a,34,46,"Strategy A    /    Paired flight trials",1.05,INK,2)
    txt(a,34,83,"Gazebo trajectory",.56,SEA,2)
    txt(a,236,83,"Navigation odometry",.56,ORANGE,2)
    txt(a,481,83,"Gray: registered returns above 0.2 m     |     Time includes cold boot and cleanup",.52,GREY)
    headers = ([r["group"]+"   /   left" for r,_,_ in rows[:columns]] if left_only else
               ["Warehouse   /   left","Warehouse   /   right","Two rooms   /   left","Two rooms   /   right"])
    for i,s in enumerate(headers):
        txt(a,38+400*i,136,s,.66,INK,2)
    for i,(row,track,d) in enumerate(rows):
        x,y=32+i%columns*400,153+i//columns*338
        a[y:y+318,x:x+378]=PAPER
        ok=row["success"]
        label = ("Warehouse" if row["scene"]=="warehouse" else "Two rooms") if left_only else row["group"]
        txt(a,x+14,y+27,label+"   "+("PASS" if ok else "FAIL"),.58,SEA if ok else ORANGE,2)
        txt(a,x+187,y+27,"%ds   /   %d calls"%(row["cold_wall_s"],row["calls"]),.49,GREY)
        if track is not None:
            projection(a,d,track,(x+5,y+42,368,225),(-3.5,8.5,-4.3,6.3))
            footer="ATE %.3f m    |    %.1f Hz"%(row["ate_m"],row["odom_hz"])
        else:
            asset=d/"run/map.png"
            if not asset.exists():
                asset=next(iter(sorted((d/"run").rglob("view0.jpg"))),None)
            if asset:
                src=cv2.imdecode(np.frombuffer(asset.read_bytes(),np.uint8),1)
                z=min(353/src.shape[1],211/src.shape[0])
                img=cv2.resize(src,None,fx=z,fy=z,interpolation=cv2.INTER_AREA)
                h,w=img.shape[:2]
                a[y+151-h//2:y+151-h//2+h,x+189-w//2:x+189-w//2+w]=img
            footer="Legacy evidence   /   ATE unavailable"
        txt(a,x+14,y+299,footer,.48,GREY)
    save(out,a)
