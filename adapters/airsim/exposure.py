"""Optional read-only adapter for a decoded AirSim exposure at an estimated body pose."""
import numpy as np

from navigation_core.localization.transforms import transform
from navigation_core.outdoor.contracts import CameraModel
from navigation_core.outdoor.exposure import CaptureClock, Exposure, RangeImage, Sweep


def exposure(camera: CameraModel, body_enu, flu_to_enu, bgr, *, clock: CaptureClock,
             scans=(), native_camera=None, slant_m=None, depth_registered=False) -> Exposure:
    """Input clouds must have a single measured pose, as in the AirSim static rig."""
    if np.shape(body_enu) != (3,) or np.shape(flu_to_enu) != (3, 3):
        raise ValueError("missing body pose")
    pose = transform(body_enu, flu_to_enu)
    if (not isinstance(bgr, np.ndarray) or bgr.dtype != np.uint8
            or bgr.shape != (camera.height, camera.width, 3)):
        raise ValueError("expected full-resolution BGR8")
    native, issue = None, None
    if native_camera is not None or slant_m is not None:
        if depth_registered is not True or not isinstance(native_camera, CameraModel):
            issue = "unconfirmed depth registration"
        elif native_camera.stamp_ns > clock.now_ns:
            issue = "future depth"
        else:
            try:
                values = np.asarray(slant_m)
                if values.dtype.kind != "f":
                    raise ValueError("expected native slant metres")
                native = RangeImage(native_camera, values)
            except (ValueError, TypeError, OverflowError):
                issue = "invalid native range image"
    return Exposure(camera, pose, clock, tuple(Sweep.simultaneous(c) for c in scans),
                    "bgr8", camera.width*3, np.ascontiguousarray(bgr), "airsim", native, issue)
