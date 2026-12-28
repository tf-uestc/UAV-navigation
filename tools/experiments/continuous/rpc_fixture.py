"""Exercise the live stationary and waypoint entrypoints with a fully in-memory AirSim double."""
import json
import math
from pathlib import Path
import sys
import tempfile
import time
from types import SimpleNamespace as Obj
from unittest.mock import patch

import cv2
import numpy as np

from adapters.airsim.motion import Motion
from adapters.airsim.sim import Pose
from adapters.airsim.stack import Stack
from benchmarks.uav_on.session import execute
from navigation_core.continuous import Journal

PIXELS = cv2.imencode(".png", np.full((512, 512, 3), 90, np.uint8))[1].tobytes()
DEPTH = np.full((256, 256), 3., np.float32)


def point(p):
    return Obj(x_val=p[0], y_val=p[1], z_val=p[2])


class SimulatedRPC:
    def __init__(self):
        self.position = np.zeros(3)
        self.attitude = Obj(x_val=0., y_val=0., z_val=0., w_val=1.)
        self.enabled, self.flying, self.steps = False, False, 0

    def getMultirotorState(self, **_):
        return Obj(timestamp=time.time_ns(), landed_state=int(self.flying),
                   kinematics_estimated=self.simGetObjectPose("Drone_1"))

    def simGetObjectPose(self, name):
        return Obj(position=point(self.position.copy()), orientation=self.attitude)

    def simGetCollisionInfo(self, **_):
        return Obj(has_collided=False)

    def simGetImages(self, requests, **_):
        time.sleep(.012)
        stamp = time.time_ns()
        time.sleep(.012)
        return [Obj(time_stamp=stamp, width=256, height=256, image_data_float=DEPTH,
                    image_data_uint8=PIXELS) for req in requests]

    def isApiControlEnabled(self, **_):
        return self.enabled

    def enableApiControl(self, active, **_):
        self.enabled = active

    def armDisarm(self, active, **_):
        assert self.enabled
        return active

    def takeoffAsync(self, **_):
        self.flying = True
        self.position[2] = -1.5

    def moveToZAsync(self, z, *args, **_):
        self.position[2] = z

    def rotateToYawAsync(self, angle, **_):
        self.attitude.w_val = math.cos(math.radians(angle)/2)
        self.attitude.z_val = math.sin(math.radians(angle)/2)

    def moveByVelocityAsync(self, x, y, z, duration, **_):
        assert math.hypot(x, y, z) <= .651 and duration <= .1
        self.position += np.array([x, y, z])*duration
        self.steps += 1
        return Obj(join=lambda: time.sleep(duration))

    def hoverAsync(self, **_):
        assert self.flying


def fixture(stage):
    api = Obj(ImageType=Obj(Scene=0, DepthPerspective=2), ImageRequest=lambda *x: x,
              LandedState=Obj(Flying=1), to_eularian_angles=lambda q: (0.,0.,2*math.atan2(q.z_val, q.w_val)))
    double = SimulatedRPC()
    with tempfile.TemporaryDirectory() as tmp, patch.dict(sys.modules, {"airsim": api}), \
            patch("adapters.airsim.motion.connect", return_value=double), \
            patch("adapters.airsim.stream.connect", return_value=double), \
            patch("benchmarks.uav_on.session.connect", return_value=double):
        path = Path(tmp)
        args = Obj(controller="simpleflight", motion="waypoint", stage=stage)
        stack = Stack(args, Pose((0.,0.,-10.), 0.), path)
        stack.running = True
        stack.procs["ue"] = Obj(poll=lambda: None)
        log = Journal(path/"events.jsonl")
        motion = Motion(stack, log)
        try:
            status = execute(args, motion, "fixture", path, log)
        finally:
            motion.close()
        if stage == "stationary":
            assert not double.enabled and not double.flying
        else:
            assert status["model_calls"] == 0 and double.steps > 5
            assert abs(double.position[0]-1.2) <= .18 and abs(double.position[1]) < 1e-6
        return dict(stage=stage, ok=True, velocity_steps=double.steps, final=double.position.tolist(),
                    result=status, rendered=False)


if __name__ == "__main__":
    print(json.dumps([fixture(stage) for stage in ("stationary", "smoke")]))
