"""Fail closed on gaps, discontinuities and estimator resets."""
import math
import numpy as np


class Guard:
    def __init__(self):
        self.last = None
        self.fault = None

    def accept(self, stamp, now, body, linear, omega):
        if self.fault:
            return False
        if not (0 < stamp and -.05 <= now - stamp <= .30):
            self.fault = "timestamp"
        elif not all(np.isfinite(a).all() for a in (body, linear, omega)):
            self.fault = "nonfinite"
        elif np.linalg.norm(linear) > 5 or np.linalg.norm(omega) > 8:
            self.fault = "implausible_velocity"
        elif self.last is not None:
            prior, previous = self.last
            dt = stamp - prior
            trace = np.trace(previous[:3,:3].T @ body[:3,:3])
            angle = math.acos(np.clip((trace - 1) / 2, -1., 1.))
            if dt < 0 or dt > .35:
                self.fault = "clock_or_gap"
            elif dt == 0:
                return False
            elif np.linalg.norm(body[:3,3] - previous[:3,3]) > .20 + 3*dt or angle > .25 + 5*dt:
                self.fault = "jump"
        if self.fault:
            return False
        self.last = stamp, body.copy()
        return True
