"""AirSim rendering of an inverted MID-360 angular envelope, not a Livox scan emulator."""
import numpy as np

from .geometry import FRD_FLU, Reject, enu_flu, optical, matrix
from .lidar_profile import NAME
from .stream import xyz, quaternion

# The simulator produces a repeating spinning grid. Preserve angular coverage
# and requested ray rate, measure actual rate; no claims of non-repeating pattern.
OFFSET_FRD = np.array([0., 0., .08])
MAX_SCAN = 65536


def mount_z(height=None):
    if height is None:
        return -float(OFFSET_FRD[2])
    if type(height) not in (float,int) or not -.20<=height<=.40:
        raise ValueError("expected measured FLU mount height in metres")
    return float(height)


def profile(height=None):
    return dict(SensorType=6, Enabled=True, ExternalController=False, DataFrame="SensorLocalFrame",
                NumberOfChannels=40, RotationsPerSecond=10, PointsPerSecond=200000,
                Range=70, HorizontalFOVStart=0., HorizontalFOVEnd=359.999,
                VerticalFOVUpper=7., VerticalFOVLower=-52., DrawDebugPoints=False,
                X=0., Y=0., Z=-mount_z(height), Roll=0., Pitch=0., Yaw=0.)


def configure(cfg, fixture=False, height=None):
    vehicle = cfg["Vehicles"]["Drone_1"]
    vehicle["Sensors"][NAME] = profile(height)
    vehicle["Cameras"].pop("ego_depth", None)
    if fixture:
        if vehicle["VehicleType"] != "SimpleFlight":
            raise ValueError("reference cameras are isolated from flight processes")
        cfg["PhysicsEngineName"] = "ExternalPhysicsEngine"
        for c in vehicle["Cameras"].values():
            # Evaluator-only planar depth and stencil rasters are never detector inputs.
            c["CaptureSettings"].extend(
                [dict(ImageType=t, Width=512, Height=512, FOV_Degrees=90) for t in (1, 5)])
    return cfg


def points_flu(raw):
    a = np.asarray(raw)
    if (a.ndim != 1 or a.size % 3 or not 3 <= a.size <= MAX_SCAN*3 or
            a.dtype.kind not in "fiu" or not np.isfinite(a).all()):
        raise Reject("outdoor cloud layout")
    pts = a.reshape(-1, 3).astype(np.float64)
    d = np.linalg.norm(pts, axis=1)
    if np.any(d > 70.05):
        raise Reject("outdoor cloud range")
    # Reject hits inside the vehicle envelope, not unknown sectors.
    pts = pts[d >= .15] @ FRD_FLU
    if not len(pts):
        raise Reject("no external returns")
    elev = np.degrees(np.arctan2(pts[:,2], np.linalg.norm(pts[:,:2], axis=1)))
    if np.any((elev < -53.) | (elev > 8.)):
        raise Reject("outdoor cloud vertical field")
    return np.ascontiguousarray(pts, dtype="<f4")
