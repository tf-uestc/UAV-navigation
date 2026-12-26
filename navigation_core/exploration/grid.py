"""Platform-independent phase-2 search, over calibrated on-disk RGB-D observations.

World axes are east, north, up. Optical axes are right, down, forward.
Only the adapter owns a simulator client. Scoring data never enters this module.
"""

import json
import cv2
import numpy as np

from navigation_core.exploration.frontiers import select_sites
from navigation_core.geometry.projection import unproject

# One old 0.10 m map cell becomes 0.50 m at the 5 m action scale.
SCALE = 5.0
RES = SCALE * 0.1


def rasterize(folders, center, allow_saturated=True, *, mark_origin=True):
    """Ray carve at flight height. A downward image alone never clears a horizontal path."""
    free = np.zeros((201, 201), np.uint8)
    wall = np.zeros_like(free)
    xy = np.array(center[:2])

    def cell(p):
        return np.rint(100 + (p[..., :2] - xy) * [1 / RES, -1 / RES]).astype(int)

    for folder in folders:
        views = json.loads((folder / "views.json").read_bytes())
        for fr in views["frames"]:
            with np.load(str(folder / (fr["id"] + ".npz"))) as d:
                dep = d["depth"]
            y, x = np.mgrid[: dep.shape[0] : 2, : dep.shape[1] : 2]
            z = dep[::2, ::2]
            pts = unproject(fr, views["K"], x, y, z)
            usable = (z > 0.22) & np.isfinite(z) & (np.abs(pts[..., 2] - center[2]) < 1.0)
            # AirSim's saturated sky is not a depth-supported object or obstacle.
            hit = usable & (z < views["max_depth"])
            if not allow_saturated:
                usable = hit
            local = cell(pts[hit])
            inside = local[((local >= 0) & (local < 201)).all(axis=1)]
            wall[inside[:, 1], inside[:, 0]] = 1
            if abs(fr["optical_to_world"][2][2]) > 0.7 or abs(fr["pose"][2] - center[2]) > 1:
                continue
            origin = tuple(map(int, cell(np.asarray(fr["pose"]))))
            # Stop each column at the nearest return in the horizontal band.
            valid = usable.any(axis=0)
            rows = np.argmin(np.where(usable, z, np.inf), axis=0)
            for point in pts[rows[valid], np.flatnonzero(valid)]:
                # Bound the sensor horizon so that open ground retains frontiers.
                delta = point[:2] - fr["pose"][:2]
                end = fr["pose"][:2] + delta * min(1.0, 40.0 / max(0.01, np.linalg.norm(delta)))
                cv2.line(free, origin, tuple(map(int, cell(end))), 1, 2)
    # The original candidate generator assumes room around the body. That prior
    # is not a sensor measurement and must not authorize a new movement.
    if mark_origin:
        cv2.circle(free, (100, 100), 3, 1, -1)
    return free, wall


def scaled_candidates(folder, history, visited):
    """Retain the SITL reachability, gain, cost, diversity and coverage fallback."""
    center = json.loads((folder / "views.json").read_bytes())["origin"]
    free, wall = rasterize([*history, folder], center)
    x, y = center[0] / SCALE, center[1] / SCALE
    fence = dict(x_min=x - 10, x_max=x + 10, y_min=y - 10, y_max=y + 10)
    sites, canvas = select_sites(
        folder, x, y, free, wall, [(a / SCALE, b / SCALE) for a, b in visited], fence, []
    )
    grid = folder / "navigation-grid.npz"
    with np.load(str(grid)) as data:
        actual = {k: data[k] * SCALE if k in ("origin", "resolution", "clear") else data[k] for k in data}
    np.savez_compressed(str(grid), **actual)
    for site in sites:
        for k in ("x", "y", "path_m"):
            site[k] = round(site[k] * SCALE, 3)
        site["route"] = [[round(a * SCALE, 3), round(b * SCALE, 3)] for a, b in site["route"]]
    return sites, canvas
