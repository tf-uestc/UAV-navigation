"""Post-flight SE(3) errors. No simulator or ROS dependency."""
import json
from collections import defaultdict
import math
import re

import numpy as np


def read(path):
    data=defaultdict(list)
    with path.open(encoding="utf-8") as f:
        for line in f:
            name, stamp, recv, wall, value=json.loads(line)
            data[name].append((stamp,recv,wall,value))
    return data


def poses(rows):
    rows=sorted(rows,key=lambda r:r[0])
    raw=np.array([r[3] for r in rows])
    stamps, ids=np.unique([r[0] for r in rows],return_index=True)
    q=raw[ids,3:7]
    q[1:]*=np.cumprod(np.where((q[1:]*q[:-1]).sum(1)<0,-1.,1.))[:,None]
    return stamps,raw[ids,:3],q


def rotations(q):
    x,y,z,w=(q/np.linalg.norm(q,axis=1)[:,None]).T
    return np.stack([1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w),
                     2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w),
                     2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)],axis=1).reshape(-1,3,3)


def angle(r):
    return np.unwrap(np.arctan2(r[:,1,0],r[:,0,0]))


def interp(t, source, values):
    return np.column_stack([np.interp(t,source,v) for v in values.T])


def track(data,key="estimate"):
    truth,g,qg=poses(data["truth"])
    stamp,e,qe=poses(data[key])
    take=np.searchsorted(truth,stamp)
    idx=np.clip(take,1,len(truth)-1)
    mask=(stamp>=truth[0]) & (stamp<=truth[-1]) & (truth[idx]-truth[idx-1]<=.15)
    t=stamp[mask]
    if len(t)<10:
        raise ValueError("insufficient timestamp overlap")
    gt=interp(t,truth,g)
    rg=rotations(interp(t,truth,qg))
    re_=rotations(qe[mask])
    # One start alignment, with no scale, pitch, roll or trajectory fitting.
    rest=t<t[0]+1
    delta=np.median((angle(rg)-angle(re_))[rest])
    c,s=math.cos(delta),math.sin(delta)
    rot=np.array([[c,-s,0],[s,c,0],[0,0,1]])
    offset=np.median((gt-e[mask]@rot.T)[rest],axis=0)
    return t,gt,rg,e[mask]@rot.T+offset,rot@re_,rot,offset


def rms(x):
    return float(np.sqrt(np.mean(np.square(x))))


def errors(t,gt,rg,e,re_):
    # Each 1 s displacement is expressed in that pose's own body frame.
    j=np.searchsorted(t,t+1)
    valid=(j<len(t)) & (t[np.minimum(j,len(t)-1)]-t<1.08)
    j=j[valid]
    def step(x,r):
        return np.einsum("nji,nj->ni",r[valid],x[j]-x[valid])
    diff=np.linalg.norm(e-gt,axis=1)
    yaw=angle(re_)-angle(rg)
    return dict(ate_m=rms(diff),p95_m=float(np.percentile(diff,95)),max_m=float(diff.max()),
                vertical_rmse_m=rms(e[:,2]-gt[:,2]),
                yaw_deg=rms(np.degrees(np.arctan2(np.sin(yaw),np.cos(yaw)))),
                rpe_1s_m=rms(np.linalg.norm(step(e,re_)-step(gt,rg),axis=1)) if len(j) else None,
                tracked_s=float(t[-1]-t[0]),matched=len(t))


def window_gap(rows, start, end):
    """Largest unobserved interval, including missing leading and trailing samples."""
    if not np.isfinite([start, end]).all() or end <= start:
        raise ValueError("invalid observation window")
    stamps = np.asarray([row[0] for row in rows], dtype=float)
    if not np.isfinite(stamps).all() or np.any(np.diff(stamps) < 0):
        raise ValueError("invalid or reversed timestamps")
    inside = stamps[(stamps >= start) & (stamps <= end)]
    return float(np.diff(np.r_[start, inside, end]).max()) if len(inside) else float("inf")


def evidence(data, start, end):
    """Check independent logs against the requested event window in simulation time."""
    gaps = {key: window_gap(data.get(key, []), start, end)
            for key in ("truth", "estimate", "px4", "health")}
    healthy = all(r[3].get("valid") is True and not r[3].get("fault")
                  for r in data.get("health", []) if start <= r[0] <= end)
    return healthy and all(gap <= (.35 if key == "health" else .15)
                           for key, gap in gaps.items())


def quality(data):
    est=track(data)
    t,gt,rg,e,re_,_,_=est
    stats=errors(*est[:5])
    air=gt[:,2]>.40
    if air.any():
        stats["air_ate_m"]=rms(np.linalg.norm(e[air]-gt[air],axis=1))
    stats["horizontal_rmse_m"]=rms(np.linalg.norm(e[:,:2]-gt[:,:2],axis=1))
    series=np.array([r[:3] for r in data["estimate"]])
    # Fraction of truth time bracketed by consecutive matched samples <=150 ms apart.
    # Keep the old sample match ratio separately for comparisons with archived reports.
    start, end = data["truth"][0][0], data["truth"][-1][0]
    if end <= start:
        raise ValueError("invalid truth interval")
    dt = np.diff(t)
    coverage = float(dt[dt <= .15].sum() / (end-start))
    stats.update(odom_hz=(len(series)-1)/(series[-1,0]-series[0,0]),
                 max_gap_ms=np.diff(series[:,0]).max()*1000,
                 age_p95_ms=np.percentile(series[:,1]-series[:,0],95)*1000,
                 sim_wall_ratio=(series[-1,0]-series[0,0])/(series[-1,2]-series[0,2]),
                 matched_fraction=stats["matched"]/len(series), coverage=coverage,
                 evidence_ok=evidence(data, start, end),
                 fault=next((r[3]["fault"] for r in data["health"] if r[3]["fault"]),None))
    if data.get("px4"):
        controller=track(data,"px4")
        stats["px4_ate_m"]=errors(*controller[:5])["ate_m"]
        times,actual,_,feedback=controller[:4]
        z_error=feedback[:,2]-actual[:,2]
        peak=int(np.argmax(np.abs(z_error)))
        stats.update(px4_peak_dz_m=float(z_error[peak]),
                     px4_peak_truth_z_m=float(actual[peak,2]),
                     px4_peak_before_end_s=float(times[-1]-times[peak]))
        airborne=actual[:,2]>.4
        if airborne.any():
            stats["px4_air_ate_m"]=rms(np.linalg.norm(feedback[airborne]-actual[airborne],axis=1))
            end=np.flatnonzero(airborne)[-1]
            stats["px4_post_air_max_abs_dz_m"]=float(np.abs(z_error[end:]).max())
    if data.get("scan"):
        scan=data["scan"]
        stats["scan_hz"]=(len(scan)-1)/(scan[-1][0]-scan[0][0]) if len(scan)>1 else None
        stats["external_count"]=len(data["external"])
        flags=[entry for r in data["estimator_status_flags"] for entry in r[3].split("Instance ")[1:]
               if "cs_in_air: True" in entry]
        stats["air_flags"]=len(flags)
        stats["gps_flags"]=sum("cs_gps: True" in f for f in flags)
        stats["gps_off_flags"]=sum("cs_gps: False" in f for f in flags)
        stats["ev_xyz_flags"]=sum("cs_ev_pos: True" in f and "cs_ev_hgt: True" in f for f in flags)
        stats["ev_stream"]=sum("position:" in r[3] for r in data["vehicle_visual_odometry"])
    return stats,est


def resources(path):
    if not path.is_file():
        return {}
    cpu,gpu,ram=[],[],[]
    for line in path.read_text(encoding="utf-8").splitlines():
        mem=re.search(r"RAM (\d+)/",line)
        gr=re.search(r"GR3D_FREQ (\d+)%",line)
        cores=re.search(r"CPU \[(.*?)\]",line)
        if mem:
            ram.append(int(mem[1]))
        if gr:
            gpu.append(int(gr[1]))
        if cores:
            loads=[int(n) for n in re.findall(r"(\d+)%",cores[1])]
            if loads:
                cpu.append(np.mean(loads))
    return dict(cpu_mean_pct=np.mean(cpu) if cpu else None,gpu_mean_pct=np.mean(gpu) if gpu else None,
                ram_peak_mb=max(ram) if ram else None)
