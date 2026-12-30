"""Select a prospective alternative viewpoint from the sensor packet only.

This proposes a viewpoint for the static camera experiment, not a motion command.
A flight must independently validate a reachable path in its live planner.
"""
import math
import numpy as np


def _xy(vec,default):
    v=np.array(vec,float)
    v[2]=0.
    r=np.linalg.norm(v)
    return v/r if r>.05 else np.array(default,float)


def propose(body,rotation,cam,scans,first):
    """One bounded reobservation. No input labels, detector truth or scene metadata."""
    p=np.array(body,float)
    box=first["box"]
    down=cam.optical_to_enu[2,2]<-.7
    if not box:
        ask="empty_detection"
        ray=cam.rays([cam.K[0,2],cam.K[1,2] if down else .69*cam.height])
        extent=0.
    else:
        rect=np.array(box).reshape(2,2)*[cam.width/1000.,cam.height/1000.]
        extent=float(max(rect[1]-rect[0]))
        ray=cam.rays(rect.mean(0))
        if first["surface_enu"] is None:
            ask="range_rejected"
        elif down:
            ask="laser_blind_cone"
        elif (first["support"]<10 or first["confidence"]<.69 or extent<32
              or first["range_m"]*extent/cam.K[0,0]>5.0 or
              np.min(rect[0])<3. or np.min([cam.width,cam.height]-rect[1])<3.):
            ask="weak_or_ambiguous"
        else:
            return dict(review=False,why="supported")
    forward=_xy(ray,rotation[:,0])
    right=np.array([forward[1],-forward[0],0.])
    # A bounded working distance for framing the *next image* only. It never
    # becomes an output estimate or counts as independent measurement.
    guess=float(np.clip(cam.K[0,0]*1.4/max(extent,16.),2.2,16.)) if box else 8.
    if first["range_m"] and first["range_m"]<guess*2.:
        guess=float(np.clip(first["range_m"],1.5,18.))
    aim=cam.origin+ray*guess
    depression=math.degrees(math.asin(np.clip(-ray[2],-1.,1.)))
    if down or depression>39:
        travel=-float(np.clip(1.3*guess*max(.15,-ray[2])+1.-np.linalg.norm((aim-p)[:2]),1.8,9.))
        lateral=.40
        dz=-min(.8,.09*guess)
    else:
        travel=float(np.clip(.28*guess,1.,3.2)) if extent<90 else -.95
        lateral=min(.95,.12*guess+.2)
        dz=-min(.7,travel*max(0.,-ray[2])) if travel>0 else .2
    points=scans[-1].points_enu if scans else np.empty((0,3))
    for sign,amount in [(1,1.),(-1,1.),(1,.55),(-1,.55)]:
        step=(travel*forward+sign*lateral*right+np.array([0.,0.,dz]))*amount
        new=p+step
        bearing=aim-new
        if math.hypot(*bearing[:2])<1.25:
            continue
        # Do not prescribe a fixture position through a measured obstacle.
        if len(points):
            diff=points-p
            u=np.clip((diff@step)/np.dot(step,step),0.,1.)
            if np.min(np.linalg.norm(diff-u[:,None]*step,axis=1))<.38:
                continue
        yaw=float(math.atan2(bearing[1],bearing[0]))
        return dict(review=True,why=ask,body_enu=new.tolist(),yaw_enu=yaw,channel=0,
                    shift_m=float(np.linalg.norm(step)),bearing=ray.tolist())
    return dict(review=False,why="measured_obstacle_or_close",trigger=ask)


def select(first,second,cam):
    """Choose on image and measurement evidence only. Never choose using scoring."""
    if not second or second.get("surface_enu") is None:
        return False,"no_new_measurement"
    if first.get("surface_enu") is None:
        return True,"recovered"
    uv,z=cam.project(np.array(second["surface_enu"]))
    a,b=np.array(first["box"]).reshape(2,2)*[cam.width/1000.,cam.height/1000.]
    margin=np.maximum((b-a)*.3,6.)
    if z<=0 or not np.all((uv>=a-margin)&(uv<=b+margin)):
        return False,"inconsistent_bearing"
    def utility(row):
        rect=np.array(row["box"]).reshape(2,2)
        extent=max(rect[1]-rect[0])*.512
        penalty=.50 if row["range_m"]*extent/cam.K[0,0]>5 else 0.
        return (row["confidence"]+.12*math.log1p(min(50,row["support"]))-penalty)
    use=utility(second)>utility(first)+.03
    return use,"stronger_support" if use else "keep_initial"
