"""Reproducible RGB support for F17C. No laser, depth, labels or other views."""
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from hashlib import sha256
from threading import Lock

import cv2
import numpy as np


_LOCK = Lock()
_SEED = 21
_ROUNDS = 3


class Abstain(Exception):
    pass


def require(condition, message):
    if not condition:
        raise Abstain(message)


@dataclass(frozen=True)
class Outline:
    # Image-aligned maps. A missing or cropped pixel is neither front nor rear.
    core: np.ndarray
    front: np.ndarray
    rear: np.ndarray
    masks: tuple
    colour: np.ndarray

    def crossing(self, a, b):
        """One transition on both segmentations, supported by actual colour."""
        gap = np.linalg.norm(b-a)
        if gap < 2. or gap > 40.:
            return None
        uv = np.linspace(a, b, int(np.ceil(gap*2))+1)
        x, y = np.floor(uv+.5).astype(int).T
        boundaries = []
        for mask in self.masks:
            values = mask[y, x]
            changes = np.flatnonzero(values[1:] != values[:-1])
            if len(changes) != 1 or not values[0]:
                return None
            k = changes[0]
            boundaries.append(.5*(uv[k]+uv[k+1]))
        if np.linalg.norm(boundaries[0]-boundaries[1]) > 2.:
            return None
        point = .5*(boundaries[0]+boundaries[1])
        step = 1.5*(b-a)/gap
        x, y = np.floor(np.stack((point-step, point+step))+.5).astype(int).T
        h, w = self.front.shape
        # The image border cannot certify a jump. Both 3x3 sample windows
        # must be present in the original, uncropped RGB exposure.
        if min(x) < 1 or max(x) >= w-1 or min(y) < 1 or max(y) >= h-1:
            return None
        before, after = self.colour[y, x]
        delta = float(np.linalg.norm(before-after))
        if delta < 4.:
            return None
        return point, delta


def _segment(image, q, slack):
    mask = np.zeros(q.shape, np.uint8)
    mask[q <= 1.+slack] = cv2.GC_PR_BGD
    mask[q <= 1.] = cv2.GC_PR_FGD
    require(np.count_nonzero(mask == cv2.GC_BGD) >= 16, "no_background_training")
    # Foreground colours are learned from probable samples only. Hard
    # foreground seeds at detector or optical centres are forbidden.
    cv2.setRNGSeed(_SEED)
    cv2.grabCut(image, mask, None, np.zeros((1, 65)), np.zeros((1, 65)),
                _ROUNDS, cv2.GC_INIT_WITH_MASK)
    return (mask == cv2.GC_FGD) | (mask == cv2.GC_PR_FGD)


def _erode(region, width):
    kernel = np.ones((width, width), np.uint8)
    return cv2.erode(region.astype(np.uint8), kernel, borderType=cv2.BORDER_CONSTANT,
                     borderValue=0).astype(bool)


def _cuts(image, q, proof):
    masks = []
    with _LOCK:
        previous = cv2.getNumThreads()
        try:
            cv2.setNumThreads(1)
            for slack in (.12, .36):
                fg = _segment(image, q, slack)
                masks.append(fg)
                packed = np.packbits(fg, bitorder="little").tobytes()
                proof["masks"].append(dict(extension=slack/2., fg=int(fg.sum()),
                                           packed_sha=sha256(packed).hexdigest()))
        finally:
            cv2.setNumThreads(previous)
    return masks


def segment(bgr, center, half, proof):
    h, w = bgr.shape[:2]
    require(min(half) >= 3., "unresolved_box")
    margin = np.maximum(.8*half, 18.)
    lo = np.maximum(np.floor(center-half-margin).astype(int), 0)
    hi = np.minimum(np.ceil(center+half+margin).astype(int), [w, h])
    x0, y0 = lo
    x1, y1 = hi
    region = np.s_[y0:y1, x0:x1]
    image = np.ascontiguousarray(bgr[region])
    proof.update(roi=[int(i) for i in (*lo, *hi)], rounds=_ROUNDS, seed=_SEED,
                 threads=1, opencv=cv2.__version__, masks=[])
    require(float(image.reshape(-1, 3).std(axis=0).max()) > 1., "flat_rgb")
    # Relative detector coordinates, independent of the image centre.
    q = np.maximum(abs((np.arange(x0, x1)-center[0])/half[0])[None, :],
                   abs((np.arange(y0, y1)-center[1])/half[1])[:, None])
    # OpenCV's random sequence is thread-local. Keep the fixed seed from
    # changing a caller's image-processing sequence on this same thread.
    with ThreadPoolExecutor(max_workers=1) as worker:
        masks = worker.submit(_cuts, image, q, proof).result()
    shared = masks[0] & masks[1]
    union = masks[0] | masks[1]
    iou = float(shared.sum()/max(1, union.sum()))
    proof["iou"] = iou
    require(iou >= .72, "unstable_outline")
    count, labels, stats, _ = cv2.connectedComponentsWithStats(shared.astype(np.uint8), connectivity=8)
    areas = stats[1:, cv2.CC_STAT_AREA]
    primary = int(areas.argmax())+1
    body = labels == primary
    overlap = int((body & (q <= 1.)).sum())
    proof.update(inside=overlap, component_areas=sorted(areas.tolist(), reverse=True))
    require(count < 3 or proof["component_areas"][1] < .4*body.sum(), "two_outlines")
    require(overlap >= .06*(q <= 1.).sum() and overlap >= .60*body.sum(), "unlocalized_outline")
    # Internal holes provide no exterior evidence. In a clipped box the
    # background must still have a path to genuinely sampled pixels beyond
    # the box, without entering either proposed foreground.
    _, outside = cv2.connectedComponents((~union).astype(np.uint8), connectivity=4)
    open_ids = np.unique(outside[(q > 1.36) & ~union])
    external = np.isin(outside, open_ids)

    def expand(mask):
        result = np.zeros((h, w), bool)
        result[region] = mask
        return result

    front = expand(body)
    colour = cv2.blur(bgr.astype(np.float32), (3, 3))
    return Outline(_erode(front, 5), _erode(front, 3), _erode(expand(external), 3),
                   tuple(map(expand, masks)), colour)
