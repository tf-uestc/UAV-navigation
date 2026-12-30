"""Multi-scale reinspection of a weak single-exposure grounding. No scene priors."""
import math

import numpy as np

from .relook import ORIGINAL, Window, distinct, overlap

VERSION = "focus-context-1"
SIDE = 512
SCALE = SIDE / 1000.


def _pixels(box):
    return tuple(x*SCALE for x in box)


def _area(b):
    return (b[2]-b[0]) * (b[3]-b[1])


def _agree(a, b, threshold=.35):
    """Direct reciprocal support. Overlap with a neighbour's neighbour is not support."""
    x = overlap(a, b)
    if x < threshold:
        return False
    intersection = x*(_area(a)+_area(b))/(1+x)
    return intersection >= .45*max(_area(a), _area(b))


def _all(votes):
    return [v for v in distinct(votes) if v["box"] is not None and not v["cut"]]


def _members(box, votes):
    return [v for v in votes if _agree(box, v["box"])] if box else []


def _strength(items):
    return len(items), len({x["window"].rect for x in items})


def _protected(box, votes):
    count, crops = _strength(_members(box, votes))
    return count >= 3 and crops >= 2


def _rivals(votes):
    for i, a in enumerate(votes):
        first = _members(a["box"], votes)
        if len(first) < 2:
            continue
        for b in votes[i+1:]:
            if overlap(a["box"], b["box"]) >= .2:
                continue
            other = _members(b["box"], votes)
            if len(other) >= 2 and not any(x in first for x in other):
                return True
    return False


def _locked(q2, original):
    if [o["window"] for o in original] != list(ORIGINAL):
        raise ValueError("incomplete native votes")
    origins = [o for o in original if o["name"] == q2["selected"]]
    if (q2["box"] is None and (q2["selected"] is not None or q2["status"] != "no_consensus")
            or q2["box"] is not None and (len(origins) != 1 or origins[0]["box"] != q2["box"]
                                          or q2["status"] != "ok")):
        raise ValueError("unknown consensus box")
    pool = _all(original)
    if _protected(q2["box"], pool):
        return "protected"
    if _rivals(pool):
        return "multiple"
    return None


def _square(cx, cy, size):
    size = int(size)
    def start(x):
        return max(0, min(SIDE-size, math.floor(x-size/2)))
    l, t = start(cx), start(cy)
    return l, t, l+size, t+size


def _contrast(bgr):
    """16x16-pixel cells. Integer arithmetic for reproducible local colour differences."""
    if not isinstance(bgr, np.ndarray) or bgr.dtype != np.uint8 or bgr.shape != (512, 512, 3):
        raise ValueError("native BGR required")
    image = bgr.astype(np.int32)
    mean = image.reshape(32, 16, 32, 16, 3).sum(axis=(1,3), dtype=np.int32)//256
    pad = np.pad(mean, ((2,2),(2,2),(0,0)), mode="reflect")
    surround = sum(pad[y:y+32,x:x+32] for y in range(5) for x in range(5))
    diff = np.abs(mean*25-surround).sum(axis=2)//25
    detail = np.abs(image.reshape(32,16,32,16,3)-mean[:,None,:,None,:])
    residual = detail.sum(axis=(1,3,4), dtype=np.int32)//256
    # Suppress raw noise, individual outliers, and uniformly busy texture.
    return np.minimum(160, diff) + np.minimum(80, residual)


def _search(bgr, taken):
    scores = _contrast(bgr)
    # Each nominated site has a 96px core, a 160px surrounding test and
    # an actual image boundary. Never create pixels outside the exposure.
    for _ in range(2-len(taken)):
        candidates = []
        outer = np.pad(scores, 2, mode="reflect")
        for j in range(0,27,2):
            for i in range(0,27,2):
                l, t = 16*i, 16*j
                region = (l, t, l+96, t+96)
                if any(overlap(region, r) > 0. for _, r in taken):
                    continue
                core = int(scores[j:j+6,i:i+6].sum())
                ring = int(outer[j:j+10,i:i+10].sum())-core
                energy = 64*core-36*ring
                if energy > 0:
                    candidates.append((energy, region))
        if not candidates:
            break
        best = max(q[0] for q in candidates)
        regions = [r for value, r in candidates if value == best]
        if len(regions) != 1:
            break
        taken.append(("explore", regions[0]))


def plan(q2, original, bgr):
    """Return two unannotated square crops per hypothesis, at most four requests."""
    why = _locked(q2, original)
    if why:
        return {"reason":why,"targets":[]}, []
    pool = _all(original)
    taken = []
    ordered = []
    for i, v in enumerate(pool):
        box = v["box"]
        group = _members(box, pool)
        central = q2["box"] == box
        rank = (int(central), *_strength(group), sum(overlap(box,t["box"]) for t in group),
                int(v["window"] in ORIGINAL[:2]))
        ordered.append((rank, -i, v))
    for _, _, v in sorted(ordered, reverse=True):
        roi = _pixels(v["box"])
        if any(overlap(roi, b) >= .2 for _, b in taken):
            continue
        taken.append((v["name"],roi))
        if len(taken) == 2:
            break
    _search(bgr, taken)
    targets, windows = [], []
    for origin, b in taken:
        x, y = (b[0]+b[2])/2, (b[1]+b[3])/2
        span = max(b[2]-b[0],b[3]-b[1])
        # A global box nearly filling the frame has no faithful zoom pair.
        if span > 342:
            continue
        small, large = ((144, 288) if origin == "explore" else
                        (min(384,max(96,math.ceil(2.25*span))), min(496,max(184,math.ceil(4*span)))))
        family = "probe"+str(len(targets))
        pair = [Window(family+str(i), family, _square(x,y,extent), 1024, mirror=bool(i))
                for i, extent in enumerate((small,large))]
        if any(w.rect in {prior.rect for prior in windows} for w in pair):
            continue
        targets.append(dict(source=origin, region_px=list(b)))
        windows.extend(pair)
    return {"reason":"inspect" if targets else "no_window","targets":targets}, windows


def _inside(region, box):
    a, b, c, d = _pixels(box)
    x, y, u, v = region
    return x <= .5*(a+c) <= u and y <= .5*(b+d) <= v


def _medoid(group):
    # Every selected receipt must agree directly with each of its supporters.
    eligible = [a for a in group if all(_agree(a["box"], b["box"]) for b in group)]
    if not eligible:
        return None
    scores = [(sum(overlap(a["box"], b["box"]) for b in group), a) for a in eligible]
    maximum = max(s for s, _ in scores)
    ties = [a for s, a in scores if maximum-s < 1e-12]
    if any(t["box"] != ties[0]["box"] for t in ties[1:]):
        return None
    return ties[0]


def decide(q2, original, probes, design):
    """Only directly corroborated true detections can supply new coordinates."""
    saved = dict(box=q2["box"], status=q2["status"], selected=q2["selected"], support=[])
    def keep(reason):
        return dict(saved, change=reason)
    locked = _locked(q2, original)
    if locked:
        if probes:
            raise ValueError("extra search for untriggered exposure")
        return keep(locked)
    if design["reason"] == "no_window" and not probes:
        return keep("no_window")
    if len(probes) != 2*len(design["targets"]) or not 0 < len(probes) <= 4:
        raise ValueError("incomplete follow-up")
    raw = list(original)+list(probes)
    if len(distinct(raw)) != len(raw):
        return keep("duplicate")
    pool = _all(original)
    existing = _members(q2["box"], pool)
    ideas, confirmed, consistent = [], False, []
    for index, target in enumerate(design["targets"]):
        first, second = probes[2*index:2*index+2]
        family = "probe"+str(index)
        pair = (first, second)
        if (any(w["name"] != family+str(j) or w["window"].family != family or
                w["name"] != w["window"].name for j,w in enumerate(pair))
                or first["window"].rect == second["window"].rect):
            raise ValueError("changed focus pair")
        if (any(x["box"] is None or x["cut"] or
                not _inside(target["region_px"], x["box"]) for x in pair)
                or not _agree(first["box"],second["box"],.5)):
            continue
        # A competing strong pair is evidence against a unique instance,
        # even when its two medoids subsequently tie. Keep it in the veto.
        if any(not all(_agree(x["box"],y["box"]) for x in pair for y in other)
               for other in consistent):
            return keep("incompatible_pairs")
        consistent.append(pair)
        if q2["box"] and all(_agree(q2["box"],p["box"]) for p in pair):
            confirmed = True
            continue
        previous = [v for v in pool if all(_agree(v["box"], p["box"]) for p in pair)]
        if not previous and (q2["box"] or overlap(first["box"], second["box"]) < .65):
            continue
        if q2["box"] and len(previous) <= len(existing) and len(existing) >= 2:
            continue
        if q2["box"] and len(previous) < len(existing):
            continue
        evidence = previous + list(pair)
        best = _medoid(evidence)
        if best is None:
            continue
        ideas.append((best, evidence))
    if confirmed:
        return keep("confirmed")
    if len(ideas) != 1:
        return keep("ambiguous" if ideas else "unsupported")
    best, evidence = ideas[0]
    if best["box"] == q2["box"]:
        return keep("unchanged")
    return dict(box=best["box"], selected=best["name"], status="ok",
                support=[o["name"] for o in evidence], change="recheck" if q2["box"] else "new")
