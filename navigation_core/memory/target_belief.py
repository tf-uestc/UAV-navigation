"""Finite, instance-separated tracklets from independently accepted *current* observations."""
import math

import numpy as np


def point(target):
    return [float(target[k]) for k in "xyz"]


def valid(target):
    try:
        return bool(target and all(math.isfinite(x) for x in point(target)) and
                    math.isfinite(target.get("support", 0)) and target["support"] >= 8)
    except (KeyError, ValueError, TypeError, OverflowError):
        return False


def robust_center(hits, now, decay, gate):
    values = np.asarray([h["xyz"] for h in hits], dtype=float)
    w = np.asarray([min(1., math.sqrt(h["support"]/80)) * decay**(now-h["i"]) for h in hits])
    # Soft Huber influence around coordinate-wise medians. No label-based weights.
    w /= np.maximum(1., np.linalg.norm(values - np.median(values, axis=0), axis=1)/(gate*.5))
    return np.average(values, weights=w, axis=0).tolist()


class TargetBelief:
    def __init__(self, settings, cfg):
        self.opt = settings
        self.gate = cfg["belief_gate"]
        self.parallax = cfg["parallax"]
        self.tracks = []
        self.serial = 0

    def update(self, target, origin, index):
        cfg = self.opt
        self.tracks = [t for t in self.tracks if index-t["hits"][-1]["i"] <= cfg["ttl"]]
        if not valid(target) or target["support"] < cfg["min_support"]:
            for t in self.tracks:
                t["misses"] += 1
            return None
        p = point(target)
        match = min(self.tracks, key=lambda t: math.dist(t["mean"], p), default=None)
        if match is None or math.dist(match["mean"], p) > self.gate:
            match = dict(id=self.serial, mean=p, hits=[], misses=0)
            self.serial += 1
            self.tracks.append(match)
        match["misses"] = 0
        # A new stamp at the same body position is not independent geometric evidence.
        h = dict(xyz=p, i=index, origin=list(origin[:3]), support=target["support"])
        hits = [z for z in match["hits"] if index-z["i"] <= cfg["ttl"]
                and math.dist(z["origin"], h["origin"]) >= self.parallax]
        hits = (hits+[h])[-cfg["max_hits"]:]
        center = robust_center(hits, index, cfg["decay"], self.gate)
        match.update(hits=hits, mean=center)
        self.tracks = sorted(self.tracks, key=lambda t: -t["hits"][-1]["i"])[:cfg["max_tracks"]]
        residuals = [math.dist(a["xyz"],center) for a in hits]
        return dict(track=match["id"], views=len(hits), raw=p, fused=center,
                    spread=max(residuals), innovation=math.dist(p,center),
                    confidence=float(min(1.,len(hits)/3) * math.exp(-max(residuals)/self.gate)))

    def support(self, xy, index, radius):
        # Absence is weak negative evidence. Never revive a stop from memory alone.
        return max([0.] + [self.opt["decay"] ** (index-t["hits"][-1]["i"]+t["misses"]) *
                           math.exp(-math.dist(xy, t["mean"][:2])/radius) for t in self.tracks])
