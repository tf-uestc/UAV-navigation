"""Q6. Same-exposure visual search and candidate checks. No I/O or scene priors."""
from dataclasses import dataclass
from itertools import combinations
import math

import cv2
import numpy as np


VERSION = "single-exposure-relook-1"
FULL = (0, 0, 512, 512)


@dataclass(frozen=True)
class Window:
    name: str
    family: str
    rect: tuple
    size: int
    mirror: bool = False
    enhance: bool = False

    def describe(self):
        x, y, r, b = self.rect
        scale = (r-x)/512.
        # Box coordinates denote image edges, not optical pixel centres.
        transform = [[-scale if self.mirror else scale, 0., (r if self.mirror else x)*1000/512],
                     [0., (b-y)/512., y*1000/512], [0., 0., 1.]]
        return dict(name=self.name, family=self.family, rect=list(self.rect), size=self.size,
                    mirror=self.mirror, enhance=self.enhance, to_original=transform)

    def pixels(self, bgr):
        if not isinstance(bgr, np.ndarray) or bgr.dtype != np.uint8 or bgr.shape != (512, 512, 3):
            raise ValueError("expected one native 512 BGR exposure")
        x, y, r, b = self.rect
        crop = bgr[y:b, x:r]
        if self.enhance:
            lab = cv2.cvtColor(crop, cv2.COLOR_BGR2LAB)
            lab[:, :, 0] = cv2.createCLAHE(clipLimit=2., tileGridSize=(8, 8)).apply(lab[:, :, 0])
            crop = cv2.cvtColor(lab, cv2.COLOR_LAB2BGR)
        if crop.shape[:2] != (self.size, self.size):
            crop = cv2.resize(crop, (self.size, self.size), interpolation=cv2.INTER_CUBIC)
        return cv2.flip(crop, 1) if self.mirror else crop

    def contains(self, box):
        l, t, r, b = (a*1000./512. for a in self.rect)
        return l <= box[0] and t <= box[1] and r >= box[2] and b >= box[3]

    def project(self, box):
        if box is None:
            return None, False
        if (not isinstance(box, list) or len(box) != 4 or
                any(type(x) not in (int, float) or not math.isfinite(x) for x in box) or
                not (0 <= box[0] < box[2] <= 1000 and 0 <= box[1] < box[3] <= 1000)):
            raise ValueError("invalid model box")
        a, t, c, b = box
        if self.mirror:
            a, c = 1000-c, 1000-a
        unflipped = [a, t, c, b]
        cut = any(abs(edge-bound) <= 20 and px not in (0, 512)
                  for edge, bound, px in zip(unflipped, (0, 0, 1000, 1000), self.rect))
        x, y, r, _ = self.rect
        if self.rect == FULL:
            return unflipped, cut
        return [(v*(r-x)+1000*origin)/512
                for v, origin in zip(unflipped, (x, y, x, y))], cut


ORIGINAL = (Window("detector.json", "full", FULL, 512),
            Window("scale2.json", "full", FULL, 1024)) + tuple(
    Window("tile%d.json" % i, "large", (x, y, x+336, y+336), 1024)
    for i, (x, y) in enumerate((x, y) for y in (0, 176) for x in (0, 176)))
SEARCH = tuple(Window("search%d" % i, "small", (x, y, x+192, y+192), 512)
               for i, (x, y) in enumerate((x, y) for y in (0, 160, 320) for x in (0, 160, 320))) + (
    Window("contrast", "contrast", FULL, 512, mirror=True, enhance=True),)


def overlap(a, b):
    if a is None or b is None:
        return 0.
    w = max(0., min(a[2], b[2])-max(a[0], b[0]))
    h = max(0., min(a[3], b[3])-max(a[1], b[1]))
    area = (a[2]-a[0])*(a[3]-a[1]) + (b[2]-b[0])*(b[3]-b[1])
    return w*h/(area-w*h)


def observe(window, receipt):
    """Capture the exact receipt's original box and its audited inverse transform."""
    box, cut = window.project(receipt["box"])
    if (box is not None) != (receipt["status"] == "ok"):
        raise ValueError("inconsistent model result")
    return dict(window=window, name=window.name, digest=receipt["digest"],
                ledger_id=receipt["ledger_id"], status=receipt["status"], box=box, cut=cut)


def distinct(items):
    # Deduplicate before counting opportunities, proposals and positive votes.
    ledgers, digests = {}, {}
    unique = []
    for item in items:
        digest, ledger = item["digest"], item["ledger_id"]
        if ledger in ledgers or digest in digests:
            if digests.get(digest) != ledger or ledgers.get(ledger) != digest:
                raise ValueError("inconsistent ledger reuse")
            continue
        ledgers[ledger], digests[digest] = digest, ledger
        unique.append(item)
    return unique


def _proposals(items):
    return [item for item in items if item["box"] and not item["cut"]]


def _agree(a, b):
    return overlap(a["box"], b["box"]) >= .35


def trigger(q2, baseline):
    if [row["window"] for row in baseline] != list(ORIGINAL):
        raise ValueError("missing input window")
    original = distinct(baseline)
    reasons = []
    if q2["box"] is None:
        reasons.append("empty")
    else:
        box = q2["box"]
        if len(distinct([r for r in baseline if r["name"] in q2["support"]])) < 3:
            reasons.append("few_supporters")
        if min(box[2]-box[0], box[3]-box[1])*.512 < 16.:
            reasons.append("short_edge")
        if min(overlap(box, r["box"]) for r in baseline[:2]) < .50:
            reasons.append("full_disagreement")
    candidates = _proposals(original)
    for a, b in combinations(candidates, 2):
        if overlap(a["box"], b["box"]) >= .25:
            continue
        ga, gb = ({r["digest"] for r in candidates if _agree(r, seed)} for seed in (a, b))
        if min(len(ga), len(gb)) >= 2 and not ga.intersection(gb):
            reasons.append("competing_groups")
            break
    return reasons


def _rank(seed, items):
    votes, support = {}, []
    for family in ("full", "large", "small", "contrast"):
        windows = [r for r in items if r["window"].family == family
                   and r["window"].contains(seed["box"])]
        good = [r for r in _proposals(windows) if _agree(seed, r)]
        support.extend(r["name"] for r in good)
        votes[family] = dict(eligible=len(windows), matched=len(good))
    score = sum(v["matched"]/max(1, v["eligible"]) for v in votes.values())
    return dict(name=seed["name"], box=seed["box"], families=votes,
                score=score, support=support)


def nominate(q2, observations):
    """Q2 has the first review slot. Preserve the strongest disjoint hypothesis."""
    if [r["window"] for r in observations] != list(ORIGINAL + SEARCH):
        raise ValueError("incomplete search")
    items = distinct(observations)
    ranks = [_rank(r, items) for r in _proposals(items)]
    ranks.sort(key=lambda r: (-r["score"], -len(r["support"])))
    nominees = []
    if q2["box"] is not None:
        nominees.append(_rank(dict(name=q2["selected"], box=q2["box"]), items))
    for rank in ranks:
        if not nominees or overlap(nominees[0]["box"], rank["box"]) < .25:
            nominees.append(rank)
        if len(nominees) == 2:
            break
    return nominees


def contexts(index, nominee):
    """Only actual source rectangles. Never pad, warp or generate a new viewpoint."""
    box = nominee["box"]
    x, y, r, b = (p*.512 for p in box)
    extent = max(r-x, b-y)
    checks = []
    for j, (factor, low, high, size) in enumerate(((3., 96, 384, 1024), (5., 128, 512, 512))):
        width = min(high, max(low, math.ceil(extent*factor)))
        u = min(512-width, max(0, math.floor((x+r-width)/2)))
        v = min(512-width, max(0, math.floor((y+b-width)/2)))
        window = Window("check%d_%d" % (index, j), "check", (u, v, u+width, v+width),
                        size, mirror=bool(j))
        if window.contains(box) and all(window.rect != other.rect for other in checks):
            checks.append(window)
    return checks


def _review(index, nominee, items, prior):
    expected = contexts(index, nominee)
    if [r["window"] for r in items] != expected:
        raise ValueError("incorrect verification contexts")
    result = dict(nominee, final_score=nominee["score"], review="unverified")
    if (len(items) != 2 or len(distinct(prior + items)) != len(distinct(prior))+2 or
            any(r["cut"] or r["status"] not in ("ok", "not_found") for r in items)):
        return result
    if all(r["status"] == "not_found" for r in items):
        result["review"] = "both_null"
    elif (all(_agree(r, nominee) for r in items) and
          overlap(items[0]["box"], items[1]["box"]) >= .5):
        result.update(review="confirmed", final_score=nominee["score"]+2.)
    else:
        result["review"] = "inconsistent"
    return result


def choose(q2, observations, checks):
    nominees = nominate(q2, observations)
    if len(checks) != len(nominees):
        raise ValueError("missing candidate review")
    evidence = []
    seen = list(observations)
    for i, (candidate, items) in enumerate(zip(nominees, checks)):
        evidence.append(_review(i, candidate, items, seen))
        seen.extend(items)
    keep = dict(box=q2["box"], selected=q2["selected"], evidence=evidence)
    if not evidence:
        return dict(keep, change="no_nomination")
    first = evidence[0]
    if all(e["review"] == "confirmed" for e in evidence) and len(evidence) == 2:
        return dict(keep, change="conflicting_confirmations")
    # A verified alternative must beat every other nominee. Verification
    # never contributes to the four independent search-family counts.
    winner = max(range(len(evidence)), key=lambda i: evidence[i]["final_score"])
    strong = len(distinct([r for r in observations[:6] if r["name"] in q2["support"]])) >= 2
    best = evidence[winner]
    prior = sum(bool(v["matched"]) for v in best["families"].values())
    fresh = best["families"]["small"]["matched"] or best["families"]["contrast"]["matched"]
    rival = max([0.] + [r["final_score"] for i, r in enumerate(evidence) if i != winner])
    if (best["review"] == "confirmed" and best["final_score"] >= rival+.75
            and (prior >= 2 or (not strong and fresh))):
        if winner == 0 and q2["box"] is not None:
            return dict(keep, change="confirmed_original")
        candidates = [best] + list(checks[winner])
        # Use a real medoid, with the initial nomination winning a tie.
        chosen = max(candidates, key=lambda r: sum(overlap(r["box"], s["box"]) for s in candidates))
        return dict(box=chosen["box"], selected=chosen["name"], evidence=evidence,
                    change="replaced" if q2["box"] else "recovered")
    if (q2["box"] is not None and not strong and first["review"] == "both_null"
            and first["support"] == [q2["selected"]]):
        return dict(box=None, selected=None, change="withdrawn", evidence=evidence)
    return dict(keep, change="retained")
