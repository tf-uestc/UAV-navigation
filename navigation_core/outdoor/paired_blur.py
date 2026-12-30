"""Q13. Preserve original, unmodified model boxes. Test dependence on local detail."""
from dataclasses import dataclass

import cv2
import numpy as np

from . import focus
from .relook import FULL, Window, distinct, overlap

VERSION = "paired-blur-1"


def opacity(box):
    """An eight pixel outer margin with a six pixel feather. No resizing of the ROI."""
    x, y, r, b = np.asarray(box, dtype=np.float64) * (512./1000.)
    axis = np.arange(512, dtype=np.float64) + .5
    dx = np.maximum(x-axis, axis-r)
    dy = np.maximum(y-axis, axis-b)
    ramp = (8.-np.maximum(dx[None, :], dy[:, None]))/6.
    return np.floor(256*np.clip(ramp, 0., 1.)+.5).astype(np.int32)


@dataclass(frozen=True)
class Probe(Window):
    region: tuple = ()
    clear: bool = True

    def describe(self):
        return dict(super().describe(), region=list(self.region), detail_inside=self.clear)

    def pixels(self, bgr):
        if (self.rect != FULL or self.mirror or self.enhance or self.size != 1024 or
                len(self.region) != 4 or self.project(list(self.region))[1]):
            raise ValueError("unexpected probe transform")
        if not isinstance(bgr, np.ndarray) or bgr.shape != (512,512,3) or bgr.dtype != np.uint8:
            raise ValueError("expected native BGR")
        alpha = opacity(self.region)[:, :, None]
        if not self.clear:
            alpha = 256-alpha
        smooth = cv2.GaussianBlur(bgr, (49,49), 8., borderType=cv2.BORDER_REFLECT_101)
        mixed = ((alpha*bgr + (256-alpha)*smooth + 128)//256).astype(np.uint8)
        return cv2.resize(mixed, (1024,1024), interpolation=cv2.INTER_CUBIC)


def _layout(q2, original):
    def skip(reason):
        return dict(reason=reason, targets=[]), []
    why = focus._locked(q2, original)
    if why:
        return skip(why)
    if len(distinct(original)) != len(original):
        return skip("duplicate")
    if any(v["status"] not in ("ok", "not_found") for v in original):
        return skip("malformed")
    pool = focus._all(original)
    if q2["box"] is not None and not any(v["name"] == q2["selected"] for v in pool):
        return skip("partial")
    # Only an original-window detection can become a candidate.
    ranked = []
    for n, v in enumerate(pool):
        peers = focus._members(v["box"], pool)
        rank = (v["name"] == q2["selected"], *focus._strength(peers),
                sum(overlap(v["box"], e["box"]) for e in peers), -n)
        ranked.append((rank, v))
    targets = []
    for _, v in sorted(ranked, reverse=True):
        x,y,r,b = v["box"]
        if any(overlap(v["box"],t["box"]) >= .2 for t in targets):
            continue
        if min(r-x,b-y)*.512 < 4. or max(r-x,b-y)*.512 > 352.:
            return skip("scale")
        targets.append(dict(source=v["name"], box=v["box"],
                            support=[o["name"] for o in focus._members(v["box"],pool)]))
    if len(targets) > 2 or not targets:
        return skip("too_many" if targets else "none")
    windows = [Probe("probe%d%s"%(i, "in" if clear else "out"), "pair%d"%i, FULL, 1024,
                     region=tuple(t["box"]), clear=clear)
               for i,t in enumerate(targets) for clear in (True,False)]
    return dict(reason="inspect", targets=targets), windows


def plan(q2, original, bgr):
    if not isinstance(bgr, np.ndarray) or bgr.shape != (512,512,3) or bgr.dtype != np.uint8:
        raise ValueError("expected native BGR")
    return _layout(q2, original)


def decide(q2, original, probes, design):
    def keep(why):
        return dict(box=q2["box"], selected=q2["selected"], status=q2["status"],
                    support=q2["support"], change=why)
    expected, windows = _layout(q2, original)
    if (expected != design or [v["window"] for v in probes] != windows or
            any(v["name"] != w.name or v["cut"] for v,w in zip(probes, windows))):
        raise ValueError("changed candidates or probe order")
    if not probes:
        return keep(design["reason"])
    if len(distinct(original+probes)) != len(original+probes):
        return keep("duplicate")
    if any(v["status"] not in ("ok","not_found") for v in probes):
        return keep("malformed")
    targets = design["targets"]
    good = []
    for i, t in enumerate(targets):
        p, n = probes[2*i:2*i+2]
        threshold = .65 if q2["box"] is None else .45
        if not p["box"] or not focus._agree(t["box"],p["box"],threshold):
            continue
        if n["status"] == "not_found" or (overlap(t["box"],n["box"]) < .1 and
                any(u != t and focus._agree(u["box"],n["box"]) for u in targets)):
            good.append(t)
    old = q2["box"]
    denial = all(v["status"] == "not_found" for v in probes[:2])
    if not good:
        if old and len(targets) == 1 and len(targets[0]["support"]) == 1 and denial:
            return dict(box=None, selected=None, status="no_consensus", support=[], change="withdrawn")
        return keep("unresolved")
    if len(good) > 1:
        return keep("conflict")
    candidate = good[0]
    if old:
        if candidate == targets[0]:
            return keep("confirmed")
        redirects = all(v["box"] and overlap(v["box"],old) < .1 and
                        focus._agree(candidate["box"], v["box"]) for v in probes[:2])
        if len(targets[0]["support"]) != 1 or not (denial or redirects):
            return keep("protected")
    return dict(box=candidate["box"], selected=candidate["source"], status="ok",
                support=candidate["support"], change="replaced" if old else "recovered")
