"""Simulation sensor geometry. All quaternions are xyzw, all timestamps integer ns."""
from collections import deque
from bisect import bisect_left
from threading import Condition
import math
import time

import numpy as np

from .sim import CAMERAS, NED_ENU, OPTICAL_FRD, rotation
from tools.experiments.airsim_sitl.bridge import K, RAY_NORM, planar, ego_depth

FRD_FLU = np.diag([1., -1., -1.])
NS = 10**9
V, U = np.indices(RAY_NORM.shape)
RAYS = np.stack([(U-K[2])/K[0], (V-K[5])/K[4], np.ones_like(U)], axis=-1)


class Reject(ValueError):
    """Discard a sensor packet. The caller must bound consecutive losses."""


def vector(seq, length=3):
    data = np.asarray(seq, float)
    if data.shape != (length,) or not np.isfinite(data).all():
        raise Reject("nonfinite or malformed pose")
    return data


def unit(q):
    q = vector(q, 4)
    scale = np.linalg.norm(q)
    if abs(scale-1.) > .01:
        raise Reject("unnormalized quaternion")
    return q/scale


def matrix(q):
    x, y, z, w = unit(q)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def slerp(a, b, t):
    if not 0 <= t <= 1:
        raise Reject("no extrapolation")
    a, b = unit(a), unit(b)
    dot = np.dot(a, b)
    if dot < 0.:
        b, dot = -b, -dot
    if dot > .9995:
        return unit(a+t*(b-a))
    theta = math.acos(dot)
    return (a*math.sin((1.-t)*theta)+b*math.sin(t*theta))/math.sin(theta)


def enu_flu(ned, frd_quaternion):
    return NED_ENU @ vector(ned), NED_ENU @ matrix(frd_quaternion) @ FRD_FLU


def optical(p, r, index):
    """Position and basis of the optical camera, relative to the supplied FLU body in ENU."""
    if index not in range(4):
        raise Reject("unsupported optical channel")
    _, offset, yaw, pitch = CAMERAS[index]
    frd = r @ FRD_FLU
    return (vector(p) + frd @ offset,
            frd @ rotation(math.radians(yaw), math.radians(pitch)) @ OPTICAL_FRD)


def cloud(z, step=4):
    if z.shape != (256, 256) or step < 1:
        raise Reject("bad cloud dimensions")
    depth = z[::step, ::step]
    valid = np.isfinite(depth) & (depth >= .2)
    return (RAYS[::step, ::step][valid] * depth[valid, None]).astype('<f4')


def depth_packet(ranges, *, native=False):
    # Official / replay views saturate at 100 m. Only the dedicated simulator
    # sensor receives native, unquantized DepthPerspective. CabinLake returns
    # finite terrain and sky geometry out to ~2.5 km. Reject clipped, missing
    # or out-of-envelope returns. An actual return beyond 65 m can only serve
    # as a lower bound for the 4.5 m ray caster, never as a nearby obstacle.
    if native:
        z = planar(np.where(np.asarray(ranges) == 100., np.nan, ranges), limit=4096.)
        mm = ego_depth(np.minimum(z, 65.))
    else:
        z = planar(ranges)
        mm = ego_depth(z)
    if np.count_nonzero(mm > 1) < 256:
        raise Reject("insufficient usable depth")
    return z, mm


class ExposureClock:
    """Map simulator ns onto MAVROS stamp domain using bracketing low-RTT state reads.

    Do not infer the offset from image arrival. Lockstep can run slower than wall time.
    """
    def __init__(self):
        self.last = None
        self.frame = 0

    def anchor(self, sim, before, after):
        if min(sim, before) <= 0 or not 0 <= after-before <= 40_000_000:
            raise Reject("clock RTT")
        mid = (before+after)//2
        if self.last and (sim <= self.last[0] or mid <= self.last[1]):
            raise Reject("clock reset or stall")
        previous, self.last = self.last, (sim, mid)
        return previous

    def map(self, stamp, left, now):
        if not left or stamp <= self.frame:
            raise Reject("duplicate/out-of-order image")
        a, b = left
        c, d = self.last
        if not a <= stamp <= c or c <= a or not 0 < d-b <= 300_000_000:
            raise Reject("unbracketed exposure")
        mapped = b + (stamp-a)*(d-b)//(c-a)
        if not 0 <= now-mapped <= 200_000_000:
            raise Reject("expired exposure")
        self.frame = stamp
        return mapped


class History:
    def __init__(self, gap=.16):
        self.data = deque(maxlen=256)
        self.cv = Condition()
        self.gap = int(gap*NS)
        self.dropped = 0

    def push(self, stamp, xyz, xyzw):
        with self.cv:
            if stamp <= 0 or (self.data and stamp <= self.data[-1][0]):
                self.dropped += 1
                return False
            self.data.append((stamp, vector(xyz), unit(xyzw)))
            self.cv.notify_all()
            return True

    def at(self, stamp, wait=0.):
        end = time.monotonic()+wait
        with self.cv:
            while not self.data or self.data[-1][0] < stamp:
                remaining = end-time.monotonic()
                if remaining <= 0:
                    raise Reject("no newer odometry")
                self.cv.wait(remaining)
            i = bisect_left([o[0] for o in self.data], stamp)
            b, pb, qb = self.data[i]
            if b == stamp:
                return pb.copy(), matrix(qb)
            if not i:
                raise Reject("odometry expired")
            a, pa, qa = self.data[i-1]
            if b-a > self.gap:
                raise Reject("odometry gap")
            t = (stamp-a)/(b-a)
            return pa+t*(pb-pa), matrix(slerp(qa, qb, t))


class Registration:
    """Stationary, measured alignment of MAVROS map to benchmark ENU at episode start."""
    def __init__(self, local, local_yaw, world, world_yaw):
        self.R = rotation(world_yaw-local_yaw)
        self.t = vector(world) - self.R @ vector(local)
        vector(self.t)

    @classmethod
    def sitl_enu(cls, local, local_yaw, world, world_yaw):
        """GPS and benchmark displacements are already ENU. Validate yaw
        independently after the SITL magnetic model has been configured.
        Never rotate all future positions by an instantaneous heading error.
        """
        residual = math.remainder(world_yaw-local_yaw, 2.*math.pi)
        if not math.isfinite(residual) or abs(residual) > math.radians(3.):
            raise Reject("SITL heading disagrees with start, check magnetic settings")
        return cls(local, 0., world, 0.)

    def world(self, p):
        return self.R @ vector(p)+self.t

    def local(self, p):
        return self.R.T @ (vector(p)-self.t)
