"""Compact colour regions from a single calibrated BGR frame. No range fitting."""
from dataclasses import dataclass

import cv2
import numpy as np

from ._ranging_geometry import box_pixels


def _compact(lab, step):
    """Two local Lab + position assignments, followed by connected-region splitting.

    Inspired by SLIC, but each pixel searches the four closest initial grid
    positions and colour-similar adjacent cells can be merged afterwards.
    """
    h, w = lab.shape[:2]
    v, u = np.indices((h, w)).reshape(2, -1)
    rows, cols = (h+step-1)//step, (w+step-1)//step
    centers = ((v//step)*cols+(u//step)).astype(int)
    features = np.column_stack([lab.reshape(-1, 3), u*12./step, v*12./step]).astype(np.float32)
    x, y = np.floor((u+.5)/step-.5).astype(int), np.floor((v+.5)/step-.5).astype(int)
    for _ in range(2):
        n = np.bincount(centers, minlength=rows*cols)
        means = np.column_stack([np.bincount(centers, f, minlength=len(n)) for f in features.T])
        means = (means/np.maximum(1, n[:, None])).astype(np.float32)
        cost = np.full(len(u), np.inf)
        for dx, dy in ((0, 0), (1, 0), (0, 1), (1, 1)):
            idx = np.clip(y+dy, 0, rows-1)*cols+np.clip(x+dx, 0, cols-1)
            err = features-means[idx]
            d = np.einsum("ij,ij->i", err, err)
            keep = (n[idx] > 0) & (d < cost)
            cost[keep], centers[keep] = d[keep], idx[keep]
    labels = centers.reshape(h, w)
    avg = means[labels, :3]
    graph = np.zeros((2*h-1, 2*w-1), np.uint8)
    graph[::2, ::2] = 1
    # A small local gradient by itself must not turn a smooth ramp into
    # a closed contour. Similar mean colours also join across grid cells.
    for a, b, slot in ((np.s_[:-1, :], np.s_[1:, :], graph[1::2, ::2]),
                       (np.s_[:, :-1], np.s_[:, 1:], graph[::2, 1::2])):
        similar = np.linalg.norm(avg[a]-avg[b], axis=2) <= 19.
        smooth = np.linalg.norm(lab[a]-lab[b], axis=2) <= 16.
        slot[:] = (labels[a] == labels[b]) | similar | smooth
    return cv2.connectedComponents(graph, connectivity=4)[1][::2, ::2]


@dataclass(frozen=True)
class Regions:
    lo: np.ndarray
    lab: np.ndarray
    labels: np.ndarray
    inside: np.ndarray

    def sample(self, uv):
        x, y = np.floor(uv-self.lo).astype(int).T
        ok = (x >= 0) & (y >= 0) & (x < self.labels.shape[1]) & (y < self.labels.shape[0])
        result = np.zeros(len(uv), int)
        result[ok] = self.labels[y[ok], x[ok]]
        return result

    def assess(self, uv, rear, proof):
        """Positive appearance evidence requires a localized two-dimensional region.

        Darkening alone, a few bright pixels, a repeated stripe and an open
        edge of the crop cannot count as a coloured foreground.
        """
        index = self.sample(uv)
        count = np.bincount(index)
        if len(count) <= 1:
            return False
        label = int(1+np.argmax(count[1:]))
        n = int(count[label])
        proof.update(same_region=n, support=int(len(index)))
        if n < max(3, .32*len(index)):
            return False
        same = self.labels == label
        area = int(same.sum())
        inside = int((same & self.inside).sum())
        proof.update(area=area, inside=inside)
        if (inside < max(25., .025*self.inside.sum()) or inside < .82*area
                or np.any(same[[0, -1]]) or np.any(same[:, [0, -1]])):
            return False
        y, x = np.nonzero(same)
        if min(np.ptp(x), np.ptp(y)) < 5 or area < .24*(np.ptp(x)+1)*(np.ptp(y)+1):
            return False
        kernel = np.ones((3, 3), np.uint8)
        border = same & ~cv2.erode(same.astype(np.uint8), kernel).astype(bool)
        outside = cv2.dilate(same.astype(np.uint8), kernel).astype(bool) & ~same
        inner = np.median(self.lab[border], axis=0)
        outer = np.median(self.lab[outside], axis=0)
        chroma = float(np.linalg.norm((inner-outer)[1:]))
        contrast = float(np.linalg.norm(inner-outer))
        background = self.sample(rear)
        separate = int(((background > 0) & (background != label)).sum())
        proof.update(chroma=chroma, contrast=contrast, separate=separate)
        if chroma < 9. or contrast < 22. or separate < 2:
            return False
        # Multiple equally coloured objects or repeated bands provide no
        # independent local identity. Count again using the raw crop only.
        similar = np.linalg.norm(self.lab-inner, axis=2) < .4*contrast
        coherent = int((similar & same).sum())
        repeated = int((similar & ~same).sum())
        proof.update(coherent=coherent, repeated=repeated)
        return coherent >= .55*area and repeated <= .45*coherent


def regions(view, bgr):
    cam = view.camera
    if not isinstance(bgr, np.ndarray) or bgr.dtype != np.uint8 or bgr.shape != (cam.height, cam.width, 3):
        return None
    center, half = box_pixels(view)
    span = half+np.maximum(.55*half, 12.)
    lo = np.maximum(0, np.floor(center-span).astype(int))
    hi = np.minimum([cam.width, cam.height], np.ceil(center+span).astype(int))
    roi = bgr[lo[1]:hi[1], lo[0]:hi[0]]
    if min(roi.shape[:2]) < 6:
        return None
    lab = cv2.cvtColor(roi, cv2.COLOR_BGR2LAB).astype(np.float32)
    step = int(np.clip(round(min(half)/6.), 3, 12))
    labels = _compact(lab, step)
    v, u = np.indices(roi.shape[:2])
    xy = np.stack((u, v), axis=2)+lo
    inside = np.all((xy >= center-half) & (xy < center+half), axis=2)
    return Regions(lo, lab, labels, inside)
