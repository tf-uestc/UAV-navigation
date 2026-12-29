"""Retrospective checks for a position/heading mismatch. Never used by a vehicle."""
import math

import numpy as np


def collision_window(events,trace):
    """Spatial consistency only, in the estimator frame. Do not align clocks.

    Compare the local odometry to straight segments connecting the logged EGO
    samples. This does not estimate obstacle clearance, or error relative to a
    time-synchronized control reference. The last spline may be unavailable.
    """
    if not trace[-1]["collision"]:
        return {}
    tail=trace[-1]["s"]
    out=dict(usable=False,sample_s=tail)
    i=next((j for j in reversed(range(len(events))) if events[j]["event"]=="spline"),None)
    if i is None:
        return out
    last=events[i]
    start=next((v for v in reversed(events[:i]) if v["event"]=="map_reset"),None)
    end=next(v["s"] for v in events if v["event"]=="finished")
    age=end-last["s"]
    out.update(spline_age_s=age)
    if (not start or age<3.25 or any(v["event"] in ("map_reset","decision","local_goal","survey")
                                    for v in events[i+1:])):
        return out
    q=np.asarray(last["samples"],dtype=float)
    require_points=q.ndim==2 and q.shape[1]==4 and len(q)>1 and np.isfinite(q).all()
    if not require_points:
        raise ValueError("invalid logged spline")
    path=q[:,1:]+np.array(start["local_origin"])
    window=[r for r in trace if r["s"]>=tail-3.]
    if len(window)<2 or window[-1]["s"]-window[0]["s"]<2.5:
        return out
    local=np.array([r["local_enu"] for r in window])
    v=path[1:]-path[:-1]
    delta=local[:,None,:]-path[:-1]
    u=np.clip((delta*v).sum(axis=2)/np.maximum((v*v).sum(axis=1),1.e-14),0,1)
    distance=np.linalg.norm(delta-u[:,:,None]*v,axis=2).min(axis=1)
    out.update(usable=True,samples=len(window),last_m=float(distance[-1]),
        max_m=float(distance.max()),median_m=float(np.median(distance)),
        last_three_s=[[r["s"]-tail,float(d)] for r,d in zip(window,distance)])
    return out


def _fit(a,b):
    """Fit yaw from moving XY positions, anchored at sample 0. No target labels."""
    da=(a[:,0]-a[0,0])+1j*(a[:,1]-a[0,1])
    db=(b[:,0]-b[0,0])+1j*(b[:,1]-b[0,1])
    info=float(np.vdot(da,da).real)
    if info<1e-12:
        return None,None,None
    ratio=np.vdot(da,db)/info
    if abs(ratio)<1e-10:
        return None,None,None
    return float(np.angle(ratio,deg=True)),float(abs(ratio)),float(np.sqrt(np.mean(abs(da*ratio/abs(ratio)-db)**2)))


def measure(events,trace,targets):
    """Compare the registered map with simulator positions. Do not replace official scores.

    A constant local-to-map rotation derived from one initial heading is actually
    used on board. A position-only calculation anchored at the given start is
    a diagnostic comparison, not a second task run or a corrected trajectory.
    """
    reg,=[e for e in events if e["event"]=="registered"]
    rotation=np.asarray(reg["transform"])
    translation=np.asarray(reg["translation"])
    if rotation.shape!=(3,3) or not np.allclose(rotation.T@rotation,np.eye(3),atol=1e-6):
        raise ValueError("unexpected rigid transform")
    local=np.asarray([e["local_enu"] for e in trace])
    world=np.asarray([e["ned"] for e in trace])[:,[1,0,2]]*[1.,1.,-1.]
    mapped=local@rotation.T+translation
    err=np.linalg.norm(mapped-world,axis=1)
    xy=np.linalg.norm((mapped-world)[:,:2],axis=1)
    raw=local-local[0]+world[0]
    planar=np.linalg.norm((raw-world)[:,:2],axis=1)
    displacement=np.linalg.norm((world-world[0])[:,:2],axis=1)
    radius=float(displacement.max())
    extent=float(np.sqrt(np.mean(displacement**2)))
    yaw=float(np.degrees(np.arctan2(rotation[1,0],rotation[0,0])))
    ok=radius>=5.
    corr,scale,rms=_fit(mapped,world) if ok else (None,None,None)
    length=float(np.linalg.norm(np.diff(local,axis=0),axis=1).sum())
    gap=np.min(np.linalg.norm(mapped[-1]-np.asarray(targets),axis=1))
    diagnosis=dict(registration_deg=yaw,end_error_m=float(err[-1]),max_error_m=float(err.max()),
                rms_xy_m=float(np.sqrt(np.mean(xy**2))),raw_delta_rms_xy_m=float(np.sqrt(np.mean(planar**2))),
                height_rms_m=float(np.sqrt(np.mean((mapped[:,2]-world[:,2])**2))),
                horizontal_extent_m=radius,rms_displacement_m=extent,fit_ok=int(ok and corr is not None),
                fit_rotation_deg=corr,fit_scale=scale,fit_rms_xy_m=rms,odometry_path_m=length,
                fit_residual_deg=math.remainder(yaw+corr,360) if corr is not None else None,
                estimated_final_gap_m=float(gap))
    return diagnosis,mapped


def stamp_marks(steps,info):
    # Subtract only the observer's translation in this calculation. This does
    # not correct camera orientation, the projected range or object identity.
    for step in steps:
        if not step["verified"]:
            continue
        p=step["predicted"]
        pos=[step[k] for k in ("x","y","z")]
        shift=np.subtract(step["telemetry"],pos)
        apparent=p+shift
        step["offset_only_error_m"]=min(math.dist(apparent,q) for q in info)
        step["predicted_range_m"]=math.dist(p,pos)
        step["edge_box"]=int(bool(step["box"] and (min(step["box"][:2])<=5 or max(step["box"][2:])>=995)))
