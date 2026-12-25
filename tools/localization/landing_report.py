"""Offline FAST-LIVO2 landing audit. Reads only the selected SITL trials."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
from tools.localization.evaluate import load,write
from tools.localization.metrics import evidence,quality,read,track,window_gap


def touchdown(t,z,begin):
    # Body origin rests around 55 mm over the floor or 75 mm over the pad.
    # Measure the first approach, not the last crossing after a rebound.
    mask=t>=begin
    if not np.any(mask) or t[-1]-begin<2 or z[mask][0]<.8:
        raise ValueError("no complete descent from hover")
    floor=float(np.median(z[t>=t[-1]-1]))
    if not .03 < floor < .10:
        raise ValueError("unexpected final body height")
    indices=np.flatnonzero(mask & (z<=floor+.025))
    if not len(indices) or t[-1]-t[indices[0]]<1.5:
        raise ValueError("missing post-touchdown samples")
    return t[indices[0]],floor


def evaluate(root):
    flights=list(root.glob("*/A/clear-left/seed-241/run/flight.json"))
    if len(flights)!=1:
        raise ValueError("one completed left-layout trial required in "+str(root))
    d=flights[0].parent.parent
    rig=load(d/"rig.json")
    flight=load(flights[0])
    if not flight.get("passed") or not flight.get("grounded"):
        raise ValueError("flight execution incomplete: "+str(d))
    if rig["imu"]!="internal" or load(d/"lio.json")["common"]["img_en"]!=0:
        raise ValueError("not internal-IMU LIO")
    if (d/"provider.jsonl").read_text().strip():
        raise ValueError("unexpected VLM activity")
    begin=next(x[1] for x in flight["events"] if x[0]=="T2-land")
    samples=read(d/"samples.jsonl")
    stats,nav=quality(samples)
    ctrl=track(samples,"px4")
    t,actual,_,pos=ctrl[:4]
    impact,floor=touchdown(t,actual[:,2],begin)
    # Independent event bounds also catch simultaneous recorder shutdown.
    end = max(flight["events"][-1][1], impact + 1.5)
    complete = evidence(samples, begin, end)
    accel=np.asarray(load(d/"run/impact.json"))
    around=accel[(accel[:,0]>=impact-.15)&(accel[:,0]<=impact+.15)]
    if len(around)<70 or window_gap(around, impact-.15, impact+.15)>.0081:
        raise ValueError("incomplete 250 Hz impact window")
    peak=float(np.abs(around[:,1]).max()/9.80665)
    z=pos[:,2]-actual[:,2]
    landing=t>=begin
    px4_peak=float(np.max(np.abs(z[landing])))
    bounce=(t>=impact)&(t<=impact+2.)
    rebound=float(actual[bounce,2].max()-floor)
    nt=nav[0]
    nav_peak=float(np.max(np.abs(nav[3][:,2]-nav[1][:,2])[nt>=begin]))
    contact=load(d/"physics-contacts.json")
    ground="landed and disarmed" in (d/"ground.txt").read_text()
    clear=contact["passed"] and not contact["iris_obstacle_contacts"]
    fused=stats["air_flags"]==stats["gps_off_flags"]==stats["ev_xyz_flags"]>0
    profile=rig.get("sitl_contact",{}).get("profile","stock")
    # Regression limits for this simulated rig only, not acceptance for real flight.
    passed=bool(ground and clear and fused and not stats["fault"] and peak<16
                and complete and stats["evidence_ok"]
                and px4_peak<=.20 and rebound<=.10 and stats["coverage"]>.98)
    row=dict(trial=root.name,profile=profile,scene=d.parents[2].name,
             surface="pad" if floor>.065 else "floor",camera=rig["camera"],
             peak_body_g=peak,px4_land_peak_m=px4_peak,lio_land_peak_m=nav_peak,
             px4_whole_peak_m=abs(stats["px4_peak_dz_m"]),lio_ate_m=stats["ate_m"],
             rebound_upper_m=rebound,final_z_m=floor,impact_s=impact,
             descent_to_end_s=flight["events"][-1][1]-begin,
             ev_count=stats["ev_xyz_flags"],fusion_ok=fused,contacts_ok=clear,
             disarmed=ground,passed=passed,revision=(d/"commit.txt").read_text().strip(),
             coverage=stats["coverage"],max_gap_ms=stats["max_gap_ms"],
             evidence_ok=stats["evidence_ok"],descent_complete=complete)
    return row,(t-impact,z,nt-impact,nav[3][:,2]-nav[1][:,2],accel[:,0]-impact,accel[:,1]/9.80665)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("root",type=Path)
    p.add_argument("out",type=Path)
    p.add_argument("trials",nargs="+")
    args=p.parse_args()
    args.out.mkdir(parents=True,exist_ok=True)
    results=[evaluate(args.root/name) for name in args.trials]
    write(args.out/"touchdown.csv",[row for row,trace in results])
    for r,_ in results:
        print(r["trial"],r["profile"],r["scene"],r["surface"],
              "%.2f g  PX4 %.3f m  LIO %.3f m"%(r["peak_body_g"],r["px4_land_peak_m"],r["lio_land_peak_m"]),r["passed"])
    comparison(results,args.out/"touchdown.png")
    candidates = [r for r,_ in results if r["profile"] != "stock"]
    return int(any(not r["passed"] for r in (candidates or [r for r,_ in results])))


def comparison(results,path):
    """One fixed-site pair. Other trials remain visible in the CSV."""
    import cv2
    from tools.localization.figures import txt,line,save,BG,PAPER,INK,LINE,ORANGE,SEA,GREY
    def paired(a,b):
        return (a["profile"]=="stock" and b["profile"]=="compliant"
                and all(a[k]==b[k] for k in ("surface","scene","camera")))
    pairs=[(a,b) for a in results for b in results if paired(a[0],b[0])]
    if not pairs:
        return
    pair=next((p for p in pairs if p[0][0]["surface"]=="pad"),pairs[0])
    canvas=np.full((815,1420,3),BG,np.uint8)
    txt(canvas,48,58,"FAST-LIVO2   /   Landing on the "+pair[0][0]["surface"],1.02,INK,2)
    txt(canvas,49,97,"Gazebo Classic   /   PX4 SITL   /   Same waypoint and AUTO.LAND settings   /   t = 0 at first approach within 25 mm",.53,GREY)
    for i,((row,(t,z,nt,nz,at,az)),color) in enumerate(zip(pair,[ORANGE,SEA])):
        x=54+i*660
        txt(canvas,x,151,row["trial"]+"   /   "+row["profile"].upper()+" CONTACT",.67,color,2)
        txt(canvas,x,186,"%.1f g peak     |     %.3f m peak PX4 height error"%(row["peak_body_g"],row["px4_land_peak_m"]),.54,INK)
        for j,(label,xs,ys,lo,hi,low,high,yticks) in enumerate([
            ("Body-up specific force (g)   /   MID-360 IMU",at*1000,az,-35,65,-2,21,[0,8,16]),
            ("PX4 height minus truth (m)",t,z,-1,7,-1.9,.45,[-1.5,-1,-.5,0])]):
            left,top,w,h=x+63,247+j*270,530,173
            txt(canvas,x,top-20,label,.53,INK)
            canvas[top:top+h,left:left+w]=PAPER
            for ytick in yticks:
                y=top+round((high-ytick)*h/(high-low))
                cv2.line(canvas,(left,y),(left+w,y),GREY if ytick in (0,16) else LINE,1)
                txt(canvas,x+10,y+5,"%g"%ytick,.43,GREY)
            for xtick in ([-30,-10,10,30,50] if j==0 else [-1,1,3,5,7]):
                u=left+round((xtick-lo)*w/(hi-lo))
                cv2.line(canvas,(u,top),(u,top+h),LINE,1)
                txt(canvas,u-10,top+h+21,"%g"%xtick,.42,GREY)
            pts=np.column_stack([(xs-lo)*w/(hi-lo),(high-ys)*h/(high-low)])
            line(canvas[top:top+h,left:left+w],pts,color,2)
            txt(canvas,left+238,top+h+42,"ms" if j==0 else "s",.46,GREY)
    txt(canvas,52,784,"16 g line: simulated PX4 accelerometer range. The independent lidar IMU samples a different mounting point.",.51,GREY)
    save(path,canvas)


if __name__=="__main__":
    sys.exit(main())
