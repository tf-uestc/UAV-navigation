"""Retrospective checks for a position/heading mismatch. Never used by a vehicle."""
import math

import numpy as np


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
