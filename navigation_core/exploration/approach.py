"""Fixed-step approach and independent re-observation in ENU."""

import math

from navigation_core.interfaces import Action, Camera, EndEpisode, Motion
from navigation_core.exploration.grid import SCALE

STANDOFF = 2.4 * SCALE
RECHECK = 0.65 * SCALE


def navigate(flight: Motion, camera: Camera, policy, root):
    anchor = None
    for index in range(flight.limit):
        folder = root / ("step-%03d" % index)
        folder.mkdir()
        camera.out = folder
        camera.survey()
        target, site = policy.decide(folder)
        if target:
            point = [target[k] for k in "xyz"]
            x, y, z, _ = flight.position().values()
            dist = math.dist([x, y, z], point)
            if dist <= STANDOFF and anchor is not None and math.dist(anchor, point) <= RECHECK:
                flight.execute(Action("stop"))
                raise EndEpisode("stop")
            anchor = point
            horizontal = math.dist([x, y], point[:2])
            if dist > STANDOFF and abs(z - point[2]) > horizontal:
                flight.execute(Action("ascend" if point[2] > z else "descend"))
            else:
                if horizontal >= 0.1:
                    flight.execute(Action("turn", yaw=math.atan2(point[1] - y, point[0] - x)))
                if dist > STANDOFF:
                    flight.execute(Action("forward"))
            continue
        anchor = None
        moved = False
        if site:
            for point in site.get("route") or [[site["x"], site["y"]]]:
                moved |= flight.execute(Action("visit", xy=tuple(point)))
        if not moved:
            raise EndEpisode("no_site")
    raise RuntimeError("episode did not consume its action budget")
