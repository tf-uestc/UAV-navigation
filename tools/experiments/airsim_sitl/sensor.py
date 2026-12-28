"""Read-only checks for the later renderer run. No SimClient.reset or control commands."""
import json
from pathlib import Path
import numpy as np

from bridge import planar, ego_depth
from sitl_settings import validate


class Front:
    def __init__(self, profile, api):
        validate(json.loads(Path(profile).read_bytes()))
        self.rpc = api.MultirotorClient(ip="127.0.0.1", port=41451, timeout_value=3)
        if not self.rpc.ping() or self.rpc.listVehicles() != ["Drone_1"]:
            raise RuntimeError("expected a single local vehicle")
        self.req = api.ImageRequest("0", api.ImageType.DepthPerspective, True, False)
        self.last = 0

    def sample(self):
        frames = self.rpc.simGetImages([self.req], vehicle_name="Drone_1")
        if len(frames)!=1:
            raise RuntimeError("missing front depth")
        item = frames[0]
        if (item.height,item.width)!=(256,256) or item.time_stamp<self.last:
            raise RuntimeError("resolution or clock changed")
        if item.time_stamp==self.last:
            return None
        self.last = item.time_stamp
        z = planar(np.asarray(item.image_data_float).reshape(256,256))
        pixels = ego_depth(z)
        if not np.any(pixels>1):
            raise RuntimeError("no usable depth")
        return pixels
