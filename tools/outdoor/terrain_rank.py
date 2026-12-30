"""Rank forest survey rectangles on pre-existing coarse terrain, with no flight data.

Use python -m tools.outdoor.terrain_rank <static-survey-root>.  The input
tree holds terrain02/atlas.npz and the route-D and route-D2 designs.
Peak pairs prioritize which patches to capture. They never witness a gate.
"""
import argparse
import json
import math
from pathlib import Path

import cv2
import numpy as np


def separated(a, b):
    return max(a[0]-b[2], a[1]-b[3], b[0]-a[2], b[1]-a[3]) >= 2


def rank(root):
    config = Path(__file__).resolve().parents[2]/"docs/outdoor/geometry-h.json"
    cfg = json.loads(config.read_bytes())
    prior = [list(map(float, x[0].split())) for x in cfg['bounds_h_z_canopy'].values()]
    for key in ['route-D', 'route-D2']:
        prior.extend(s["bounds"] for s in json.loads((root/key/'design.json').read_bytes())['sources'])
    prior.append([146., -169., 187., -130.])  # development video survey
    with np.load(root/'terrain02/atlas.npz', allow_pickle=False) as coarse:
        origin = coarse['origin_xy']
        if abs(float(coarse['resolution']) - .5) > 1.e-7:
            raise ValueError("unexpected coarse survey grid")
        ground_z, z = coarse['lower_z'], coarse['surface_z']
    smooth = cv2.GaussianBlur(np.nan_to_num(z, nan=-4).astype('float32'), (3,3), .65)
    peaks = (smooth >= cv2.dilate(smooth, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (11,11))))
    y, x = np.nonzero(peaks & (smooth > 7.) & (smooth < 26) & (ground_z > -1.8) & (ground_z < .3))
    tops = np.c_[x,y]*.5 + origin + .25
    ground = (z < .2) & (z > -1.8) & (ground_z >= -1.8) & (z-ground_z < .3)
    valid = (ground_z > -1.8) & (ground_z < .22)
    free = cv2.erode(ground.astype('uint8'), np.ones((4,4), 'uint8')) > 0

    def score(bounds):
        x, y, right, bottom = ((np.array(bounds)-np.tile(origin, 2))*2).astype(int)
        region = np.s_[y:bottom, x:right]
        pts = tops[((tops >= np.array(bounds[:2])+1.2) & (tops < np.array(bounds[2:])-1.2)).all(axis=1)]
        if len(pts) < 4:
            return
        near = np.linalg.norm(pts[:,None]-pts, axis=-1)
        gates = np.argwhere(np.triu((near <= 7.05) & (near > 2.35), 1))
        if len(gates) < 2:
            return
        w = pts[gates[:,1]] - pts[gates[:,0]]
        centers = pts[gates].mean(axis=1)
        axis = w / np.linalg.norm(w, axis=1)[:,None]
        lateral = centers[None,:,:] - centers[:,None,:]
        lengths = np.linalg.norm(lateral, axis=-1)
        u = lateral / np.maximum(lengths[...,None], 1.e-10)
        normal = np.abs((u*axis[:,None,:]).sum(axis=-1))
        plausible = np.argwhere(np.triu((lengths > 2.65) & (lengths < 13.) &
                                         (normal < .35) & (normal.T < .35), 1))
        distinct = set()
        choices = 0
        for i, j in plausible:
            ids = set(gates[[i,j]].flatten().tolist())
            if len(ids) == 4:
                distinct.update(ids)
                choices += 1
        known, clear = valid[region].mean(), free[region].mean()
        value = math.sqrt(choices) * len(distinct) * min(clear/.18, 1.) * min(known/.85, 1.)
        return dict(bounds=bounds, score=round(float(value), 2), maxima=len(pts), pairs=len(gates),
                    double=choices, stems=len(distinct), valid=round(float(known), 2), clear=round(float(clear), 2))

    blocks = []
    for x in range(-78, 275, 4):
        for y in range(-258, 21, 4):
            bounds = [x, y, x+42, y+38]
            if all(separated(bounds, p) for p in prior):
                block = score(bounds)
                if block and block['clear'] > .04 and block['valid'] > .55 and block['double']:
                    blocks.append(block)
    result = []
    for block in sorted(blocks, key=lambda r: (-r['score'],r['bounds'])):
        if all(separated(block['bounds'], r['bounds']) for r in result):
            result.append(block)
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    print(json.dumps(rank(parser.parse_args().root), sort_keys=True))
