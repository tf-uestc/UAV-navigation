"""Platform-independent phase-2 search, over calibrated on-disk RGB-D observations.

World axes are east, north, up. Optical axes are right, down, forward.
Only the adapter owns a simulator client. Scoring data never enters this module.
"""
import json
import math

import cv2
import numpy as np

from frontiers import select_sites
from room_policy import merge, observe, write_json
from room_routes import KnownRoutes
from visual_policy import ObservationPolicy

# One old 0.10 m map cell becomes 0.50 m at the 5 m action scale.
SCALE = 5.
RES = SCALE * .1


def unproject(frame, intrinsic, u, v, depth):
    """Optical pixels -> ENU points, including side and downward cameras."""
    a, b = (u-intrinsic[2])/intrinsic[0], (v-intrinsic[5])/intrinsic[4]
    ray = np.stack([a, b, np.ones_like(a)], axis=-1)
    if frame['depth_type'] == 'range':
        ray = ray / np.linalg.norm(ray, axis=-1, keepdims=True)
    elif frame['depth_type'] != 'planar':
        raise ValueError('unknown depth convention')
    return frame['pose'][:3] + (ray * np.asarray(depth)[..., None]) @ np.array(frame['optical_to_world']).T


def rasterize(folders, center):
    """Ray carve at flight height. A downward image alone never clears a horizontal path."""
    free = np.zeros((201, 201), np.uint8)
    wall = np.zeros_like(free)
    xy = np.array(center[:2])

    def cell(p):
        return np.rint(100 + (p[..., :2]-xy)*[1/RES, -1/RES]).astype(int)

    for folder in folders:
        views = json.loads((folder/'views.json').read_bytes())
        for fr in views['frames']:
            with np.load(str(folder/(fr['id']+'.npz'))) as d:
                dep = d['depth']
            y, x = np.mgrid[:dep.shape[0]:2, :dep.shape[1]:2]
            z = dep[::2, ::2]
            pts = unproject(fr, views['K'], x, y, z)
            usable = (z > .22) & np.isfinite(z) & (np.abs(pts[..., 2]-center[2]) < 1.)
            # AirSim's saturated sky is not a depth-supported object or obstacle.
            hit = usable & (z < views['max_depth'])
            local = cell(pts[hit])
            inside = local[((local >= 0) & (local < 201)).all(axis=1)]
            wall[inside[:, 1], inside[:, 0]] = 1
            if abs(fr['optical_to_world'][2][2]) > .7 or abs(fr['pose'][2]-center[2]) > 1:
                continue
            origin = tuple(map(int, cell(np.asarray(fr['pose']))))
            # Stop each column at the nearest return in the horizontal band.
            valid = usable.any(axis=0)
            rows = np.argmin(np.where(usable, z, np.inf), axis=0)
            for point in pts[rows[valid], np.flatnonzero(valid)]:
                # Bound the sensor horizon so that open ground retains frontiers.
                delta = point[:2]-fr['pose'][:2]
                end = fr['pose'][:2] + delta * min(1., 40./max(.01, np.linalg.norm(delta)))
                cv2.line(free, origin, tuple(map(int, cell(end))), 1, 2)
    cv2.circle(free, (100,100), 3, 1, -1)
    return free, wall


def scaled_candidates(folder, history, visited):
    """Retain the SITL reachability, gain, cost, diversity and coverage fallback."""
    center = json.loads((folder/'views.json').read_bytes())['origin']
    free, wall = rasterize([*history, folder], center)
    x, y = center[0]/SCALE, center[1]/SCALE
    fence = dict(x_min=x-10, x_max=x+10, y_min=y-10, y_max=y+10)
    sites, canvas = select_sites(folder, x, y, free, wall,
                                 [(a/SCALE,b/SCALE) for a,b in visited], fence, [])
    grid = folder/'navigation-grid.npz'
    with np.load(str(grid)) as data:
        actual = {k: data[k]*SCALE if k in ('origin','resolution','clear') else data[k] for k in data}
    np.savez_compressed(str(grid), **actual)
    for site in sites:
        for k in ('x','y','path_m'):
            site[k] = round(site[k]*SCALE, 3)
        site['route'] = [[round(a*SCALE,3),round(b*SCALE,3)] for a,b in site['route']]
    return sites, canvas


class SearchPolicy:
    """Use the original proposal, independent verifier, A–G state and site selection."""

    def __init__(self, arm, camera, instruction, post=None):
        self.verifier = ObservationPolicy(arm, camera, post=post)
        self.instruction = instruction
        self.history, self.memory, self.visited, self.branches = [], [], [], []

    def decide(self, folder):
        views = json.loads((folder/'views.json').read_bytes())
        origin = views['origin']
        self.visited.append(origin[:2])
        sites, canvas = scaled_candidates(folder, self.history, self.visited)
        if not sites and self.branches:
            routes = KnownRoutes(folder, origin)
            for old in self.branches:
                xy = [old['x'],old['y']]
                if any(math.dist(xy,p) < SCALE for p in self.visited):
                    continue
                path = routes.route(xy)
                if not path or any(math.dist(xy,[s['x'],s['y']]) < .9*SCALE for s in sites):
                    continue
                bearing = math.degrees(math.atan2(xy[1]-origin[1],xy[0]-origin[0]))
                label = chr(65+len(sites))
                sites.append(dict(old, id=label, bearing=bearing, route=path,
                                  path_m=round(routes.lengths[routes.cell(xy)],2)))
                u,v = routes.cell(xy)
                cv2.putText(canvas,label,(4*u,4*v),cv2.FONT_HERSHEY_SIMPLEX,.7,(0,0,180),2)
                if len(sites) == 4:
                    break
        cv2.imwrite(str(folder/'map.png'),canvas)
        write_json(folder/'choices.json',sites)
        decision, target, marks = observe(folder, self.instruction, sites, self.memory, 'A', self.verifier)
        merge(self.memory, marks, len(self.history))
        self.history.append(folder)
        write_json(folder/'memory.json',self.memory)
        write_json(folder/'decision.json',dict(decision=decision, target=target, landmarks=marks))
        selected = next((s for s in sites if s['id']==decision.get('site')),None)
        self.branches.extend(s for s in sites if s is not selected)
        return target, selected
