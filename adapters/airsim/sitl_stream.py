"""SITL only. Keep one AirSim velocity/yaw stream alive while waiting for vision."""
import math
import threading
import time

import numpy as np

from navigation_core.continuous import MOTION
from .geometry import NED_ENU, vector
from .stream import connect, DRONE


class Setpoints:
    def __init__(self, stack, api, telemetry, heading, journal):
        from .stack import Stack
        if (type(stack) is not Stack or not stack.px4 or not stack.running or
                not {"px4","ue","mavros"} <= set(stack.procs) or not telemetry.link[1].armed):
            raise RuntimeError("owned airborne simulation required")
        self.api, self.telemetry, self.log = api, telemetry, journal
        self.mutex, self.closed = threading.Lock(), threading.Event()
        self.heading = heading
        self.anchor = telemetry.current()[0].copy()
        self.velocity = np.zeros(3)
        self.due = 0.
        self.error = None
        self.sent, self.max_gap = 0, 0.
        self.last = time.monotonic()
        self.thread = threading.Thread(target=self.stream,daemon=True)
        self.thread.start()

    def hold(self, heading=None):
        with self.mutex:
            # Never retain the start of a completed leg as a new setpoint.
            if self.anchor is None:
                self.anchor = self.telemetry.current()[0].copy()
            if heading is not None:
                self.heading = heading
            self.due = 0.

    def set_velocity(self, v):
        v = vector(v)
        if np.linalg.norm(v)>MOTION["speed_mps"]+.001:
            raise ValueError("setpoint velocity limit")
        with self.mutex:
            self.velocity, self.due, self.anchor = v, time.monotonic()+.22, None

    def stream(self):
        try:
            c=connect()
            before = None
            drift = np.zeros(3)
            while not self.closed.is_set():
                when=time.monotonic()
                p=self.telemetry.current()[0]
                if before is not None and .025 < when-before[0] < .25:
                    drift=.62*drift+.38*(p-before[1])/(when-before[0])
                before=when,p.copy()
                with self.mutex:
                    v=self.velocity
                    if when>self.due:
                        if self.anchor is None:
                            self.anchor=p.copy()
                        feedback=.55*(self.anchor-p)-.65*drift
                        v=feedback/max(1., np.linalg.norm(feedback)/.24)
                    yaw=math.degrees(math.remainder(math.pi/2-self.heading,2*math.pi))
                u=NED_ENU @ v
                c.moveByVelocityAsync(*u.tolist(),duration=.068,
                                      yaw_mode=self.api.YawMode(False,yaw),vehicle_name=DRONE).join()
                t=time.monotonic()
                self.max_gap=max(self.max_gap,t-self.last)
                self.last=t
                self.sent+=1
        except BaseException as err:
            self.error=err

    def check(self):
        if self.error:
            raise RuntimeError("SITL command stream failed") from self.error
        if time.monotonic()-self.last > .65:
            raise RuntimeError("SITL command stream stale")
        if self.sent>20 and self.telemetry.link[1].mode!="OFFBOARD":
            raise RuntimeError("SITL lost offboard control")

    def close(self):
        self.closed.set()
        self.thread.join(6.)
        self.log("stream_summary", sent=self.sent, max_gap_s=self.max_gap)
        if self.thread.is_alive():
            raise RuntimeError("SITL stream timeout")
