"""Read-only F1 measurement and a proposed observation point in local ENU."""
from dataclasses import dataclass
from typing import Optional, Sequence, Tuple

import numpy as np

from .contracts import Estimate, TargetView
from .foreground import estimate


def observation(cam,body,measurement):
    """Hold altitude and stop 4 m (horizontal) from a measured surface."""
    if (measurement.source!="lidar" or measurement.surface_enu is None or
            measurement.confidence<.42 or measurement.support<3):
        raise ValueError("no supported LiDAR foreground")
    surface=np.asarray(measurement.surface_enu)
    x=np.asarray(body,float)
    uv,z=cam.project(surface)
    if (x.shape!=(3,) or not np.isfinite(x).all() or z<=0 or
            not (0<=uv[0]<cam.width and 0<=uv[1]<cam.height) or
            not 0<measurement.range_m(cam)<=20.):
        raise ValueError("outside demonstration envelope")
    heading=surface[:2]-x[:2]
    distance=float(np.linalg.norm(heading))
    if not 6.<=distance<=21.:
        raise ValueError("no useful approach at the safe standoff")
    goal=x.copy()
    goal[:2]+=(distance-4.)*heading/distance
    return goal.tolist()


@dataclass(frozen=True)
class Advice:
    """No motion authority. A valid range need not imply an admissible viewpoint."""
    measurement: Estimate
    range_m: Optional[float]
    observation_enu: Optional[Tuple[float, float, float]]
    reason: str


def suggest(view: TargetView, body: Sequence[float]) -> Advice:
    """Use the estimated body origin at this exposure, never the camera or LiDAR origin."""
    result = estimate(view)
    slant = result.range_m(view.camera)
    if result.surface_enu is None:
        return Advice(result, None, None, result.reason)
    try:
        point = observation(view.camera, body, result)
    except ValueError as exc:
        return Advice(result, slant, None, str(exc))
    return Advice(result, slant, (point[0], point[1], point[2]), "")
