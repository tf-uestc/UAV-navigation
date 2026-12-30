"""One correlated full-image pair. No image locations, labels, or scores as priors."""
from itertools import combinations

from .relook import FULL, ORIGINAL, Window, distinct, overlap

VERSION = "contrast-medoid-1"
PAIR = (Window("clahe", "contrast", FULL, 1024, enhance=True),
        Window("reflected", "contrast", FULL, 1024, mirror=True, enhance=True))


def _agree(a, b, iou=.35, each=.45):
    if overlap(a, b) < iou:
        return False
    intersection = (min(a[2], b[2])-max(a[0], b[0]))*(min(a[3], b[3])-max(a[1], b[1]))
    return all(intersection >= each*(x[2]-x[0])*(x[3]-x[1]) for x in (a, b))


def _edge(box):
    return min(box[0], box[1], 1000-box[2], 1000-box[3]) <= 12


def decide(q2, original, pair):
    """Pick a model medoid across families, conditional on direct pair agreement."""
    if tuple(t["window"] for t in original) != ORIGINAL or len(pair) > 2 or any(
            t is not None and t["window"] != w for t, w in zip(pair, PAIR)):
        raise ValueError("different viewports or order")
    saved = q2["box"]

    def keep(reason):
        return dict(box=saved, selected=q2["selected"], support=q2["support"],
                    status=q2["status"], change=reason)

    if len(pair) != 2 or any(t is None for t in pair):
        return keep("incomplete")
    if len(distinct([*original, *pair])) != len(original)+2:
        return keep("shared_request")
    a, b = (t["box"] for t in pair)
    if not a or not b:
        return keep("negative")
    if _edge(a) or _edge(b):
        return keep("image_edge")
    if not _agree(a, b, .50, .62):
        return keep("disagree")
    usable = [t for t in original if t["box"] and not t["cut"]]

    def supports(box):
        return _agree(box, a) and _agree(box, b)

    backing = [t for t in usable if supports(t["box"])]
    if saved is None:
        if not backing and overlap(a, b) < .65:
            return keep("weak_pair")
    elif not supports(saved):
        if not backing or sum(_agree(t["box"], saved) for t in usable) >= 2:
            return keep("competing_instance")
    disjoint = [t["box"] for t in usable if not overlap(t["box"], a) and not overlap(t["box"], b)]
    if any(_agree(x, y) for x, y in combinations(disjoint, 2)):
        return keep("separate_cluster")
    candidates = backing + list(pair)
    groups = {}
    for v in candidates:
        groups.setdefault(v["window"].family, []).append(v["box"])

    def score(t):
        return sum(sum(overlap(t["box"], v) for v in boxes)/len(boxes) for boxes in groups.values())

    scores = list(map(score, candidates))
    winners = [v for v, s in zip(candidates, scores) if max(scores)-s <= 1.e-12]
    if any(w["box"] == saved for w in winners):
        return keep("preserved")
    choice = winners[0]
    return dict(box=choice["box"], selected=choice["name"], status="ok",
                support=[t["name"] for t in candidates], change="added" if saved is None else "changed")
