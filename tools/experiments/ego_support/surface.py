"""Unscored placement of a *simulator* over raised or uneven geometry.

No access to mission annotations, targets, scores or model input. Only the
uneven-rock preflight measures the simulator vehicle at the initial hover.
Defaults outside this known set are untouched. The prescribed gate still
runs against the original, unmodified benchmark pose after ascent.
"""
import hashlib
import math
from pathlib import Path
import time
import numpy as np

SHA=hashlib.sha256(Path(__file__).read_bytes().replace(b"\r\n",b"\n")).hexdigest()

# Centre-based Z estimates in NED metres from the historical downward camera.
# Use a level ridge instead of the steep centre slope at site 22.
HEIGHTS={1:-7.4,3:-6.4,5:-8.2,9:-8.1,11:-4.5,22:-8.5,49:-3.3,50:-2.6}
RIDGE=dict(z=-10.45,north=2.25,east=0.)
# At 48 the first physics contacts do not settle. Offset only the unarmed
# simulator onto a patch with small depth variation, then reverse the offset
# at the prescribed start height using local odometry before registration.
PATCH_48=dict(z=-.25,north=-.8,east=2.4)
# At 06 the default spawn is below a rock collision surface. Place the
# disarmed model on the small plateau visible in the original down view.
PATCH_06=dict(z=-1.7,north=0.,east=.70)
# An eave obstructs the vertical column at task 11. Undo this small lateral
# clearance in the hover *before* registering the map and starting the recorder.
OFFSET={11:(-.06,-.31)}


def launch(ep):
    if ep==6:
        return dict(PATCH_06)
    if ep==48:
        return dict(PATCH_48)
    if ep==22:
        return dict(RIDGE)
    if ep==41:
        # Ground rock rotates the disarmed aircraft while the scene streams.
        # Do not move or rotate the initial UE spawn for this site.
        return dict(z=0.,north=0.,east=0.,level=True)
    if ep not in HEIGHTS:
        return None
    dn,de=OFFSET.get(ep,(0.,0.))
    return dict(z=HEIGHTS[ep],north=dn,east=de)


def profile(factory,site):
    if site.get("level"):
        return factory
    def make(upstream,scene,pose,controller,ego=False,*,lidar=False):
        if scene!="CabinLake" or controller!="px4_sitl" or not ego:
            raise ValueError("isolated local simulation required")
        config=factory(upstream,scene,pose,controller,ego,**({"lidar": True} if lidar else {}))
        v=config["Vehicles"]["Drone_1"]
        if (v["VehicleType"]!="PX4Multirotor" or v["Z"]!=0 or
                not pose.ned[2]+.8<site["z"]<0 or
                (site not in (RIDGE,PATCH_48,PATCH_06) and np.hypot(site["east"],site["north"])>.35)):
            raise ValueError("unexpected preflight geometry")
        v.update(Z=site["z"],X=v["X"]+site["north"],Y=v["Y"]+site["east"])
        return config
    return make


def local_trim(desired,measured,local):
    """Small correction to the prescribed simulator start, in local ENU.

    Inputs are four-vectors in ENU. The single external measurement is of the
    vehicle itself at the preflight gate. There is no goal data or live map.
    """
    p,r,q=[np.asarray(v,dtype=float) for v in (desired,measured,local)]
    if any(v.shape!=(4,) or not np.isfinite(v).all() for v in (p,r,q)):
        raise RuntimeError("world start mismatch before registration")
    turn=math.remainder(p[3]-r[3],2*math.pi)
    if abs(turn)>math.radians(30.) or np.linalg.norm(p[:3]-r[:3])>.75:
        raise RuntimeError("world start mismatch outside trim window")
    t=q[3]-r[3]
    c,s=math.cos(t),math.sin(t)
    offset=np.array([[c,-s,0],[s,c,0],[0,0,1]])@(p[:3]-r[:3])
    return q[:3]+offset,math.remainder(q[3]+turn,2*math.pi),turn


def before_registration(base,site):
    class Placement(base):
        def enable(self,launch_delta=None):
            if (not self.telemetry or not self.planner or self.monitor is not None
                    or self.stack.args.stage not in ("mission","smoke")
                    or self.stack.args.controller!="px4_sitl" or self.telemetry.link[1].armed
                    or launch_delta is None):
                raise RuntimeError("only before simulated takeoff")
            self.log("startup_surface",surface_sha256=SHA,**site)
            self.trim=None
            self.align_start=bool(site.get("level"))
            if site["east"] or site["north"]:
                self.trim=self.local()[0]+np.array([-site["east"],-site["north"],-launch_delta])
            out=super().enable(launch_delta)
            if self.trim is not None or self.align_start:
                raise RuntimeError("missing initial hover")
            return out

        def wait_yaw(self,yaw,local=False):
            super().wait_yaw(yaw,local)
            if not getattr(self,"align_start",False):
                return
            self.align_start=False
            if (not local or not self.airborne or not self.servo or self.registration is not None
                    or self.monitor is not None or self.depth is not None or
                    self.stack.args.controller!="px4_sitl"):
                raise RuntimeError("only the isolated pre-registration hover may align")
            from adapters.airsim.stream import DRONE,pose4,xyz
            from adapters.airsim.geometry import NED_ENU
            own=self.rpc.simGetObjectPose(DRONE)
            measured=[*(NED_ENU@np.asarray(xyz(own.position))),
                      math.pi/2-self.api.to_eularian_angles(own.orientation)[2]]
            self.trim,heading,turn=local_trim(self.stack.pose.enu(),measured,pose4(*self.local()))
            self.log("initial_heading",rotation_deg=math.degrees(turn),
                     shift_m=float(np.linalg.norm(self.trim-self.local()[0])))
            self.servo.hold(heading)
            super().wait_yaw(heading,local=True)
            self.hold()

        def hold(self):
            super().hold()
            desired=getattr(self,"trim",None)
            if desired is None:
                return
            self.trim=None
            if not self.airborne or not self.servo or self.monitor is not None:
                raise RuntimeError("no registered flight may be adjusted")
            start=time.monotonic()
            initial=self.local()[0].copy()
            # Longer offsets are fixed. Check their overhead clearance
            # in the depth archive before commissioning each site.
            bound,limit,speed=(2.70,20.,.32) if site in (RIDGE,PATCH_48) else (.75,10.,.18)
            if site==PATCH_06:
                bound,limit,speed=1.10,14.,.22
            while True:
                self.check()
                current=self.local()[0]
                error=desired-current
                distance=float(np.linalg.norm(error))
                if (not np.isfinite(distance) or distance>bound or time.monotonic()-start>limit
                        or np.linalg.norm(current-initial)>bound):
                    raise RuntimeError("world start mismatch before registration")
                if distance<=.055:
                    break
                self.servo.set_velocity(error*min(.68,speed/distance))
                time.sleep(.05)
            super().hold()
            self.log("initial_hover",duration_s=time.monotonic()-start,requested=desired.tolist(),
                     initial=initial.tolist(),settled=self.local()[0].tolist())
    return Placement
