"""Conservative within-cluster selection from six existing camera receipts."""
from itertools import combinations
import math

from .relook import ORIGINAL


VERSION = "bounded-view-support-1"


def _area(box):
    return (box[2]-box[0])*(box[3]-box[1])


def _iou(a,b):
    if a is None or b is None or _area(a) <= 0 or _area(b) <= 0:
        return 0.
    x = max(0.,min(a[2],b[2])-max(a[0],b[0]))
    y = max(0.,min(a[3],b[3])-max(a[1],b[1]))
    i = x*y
    u, v = _area(a), _area(b)
    if i < .45*max(u,v) or max(u,v) > 2.2*min(u,v):
        return 0.
    agreement = i/(u+v-i)
    return agreement if agreement >= .35 else 0.


def _clip(box,window):
    x,y,r,b = [v*1000/512 for v in window.rect]
    l = max(box[0],x)
    t = max(box[1],y)
    return [l,t,max(l,min(box[2],r)),max(t,min(box[3],b))]


def rerank(original, selected, observations):
    """Inputs are Q2's global box, its source window and six actual local boxes.

    Multiple renders of one model request are not independent evidence.
    A lead box must be an actual complete response. A cut-off response
    contributes only weak support in the intersection with its own viewport.
    """
    if len(observations) != len(ORIGINAL):
        raise ValueError("six requests expected")
    data = {}
    hashes, bills = {}, {}
    for w, rec in zip(ORIGINAL,observations):
        key, bill = rec["digest"], rec["ledger_id"]
        if (type(bill) != int or bill <= 0 or not isinstance(key,str) or len(key) != 64 or
                any(c not in "0123456789abcdef" for c in key) or
                (rec["box"] is not None) != (rec["status"] == "ok")):
            raise ValueError("invalid source receipt")
        if hashes.setdefault(key,(bill,rec["box"])) != (bill,rec["box"]) or bills.setdefault(bill,key) != key:
            raise ValueError("different votes for one request")
        box, cut = w.project(rec["box"])
        if box is not None:
            data[w.name] = (box,cut,w)
    if ((selected is None) != (original is None) or
            (selected is not None and (selected not in data or original != data[selected][0]))):
        raise ValueError("Q2 lead is not a real request")
    evidence = {}
    def keep(reason):
        return dict(change=reason, selected=selected, box=original, evidence=evidence)
    if len(bills) < 6:
        return keep("reused_receipt")

    for name, (box,cut,_) in data.items():
        if cut:
            continue
        strong, weak, votes, partial = [], [], [], []
        for source,(other, clipped, win) in data.items():
            value = _iou(_clip(box,win) if clipped else box,other)
            if value > 0:
                (weak if clipped else strong).append(source)
                (partial if clipped else votes).append((.25 if clipped else 1.) * (.5+.5*value))
        # A large rectangle bridging disjoint instances is not a consensus.
        separated = any(not _iou(data[i][0],data[j][0]) for i,j in combinations(strong,2))
        limited = min(.25, math.fsum(partial))
        mass = math.fsum(votes) + limited
        score = _area(box)**.3 * (-math.expm1(-mass/1.75))
        evidence[name] = dict(strong=strong,weak=weak,partial=limited,split=separated,score=score,
                              eligible=len(strong)>=2 and len(strong)+len(weak)>=3 and not separated)
    choices = [name for name,row in evidence.items() if row["eligible"]]
    if not choices:
        return keep("insufficient_support")
    if any(not _iou(data[i][0],data[j][0]) for i,j in combinations(choices,2)):
        return keep("competing_groups")
    leaders = {name for name,r in evidence.items() if len(r["strong"]) >= 2}
    if any(not _iou(data[i][0],data[j][0]) for i in choices for j in leaders):
        return keep("conflicting_support")
    ranked = sorted(choices,key=lambda name:evidence[name]["score"],reverse=True)
    best = ranked[0]
    value = evidence[best]["score"]
    if any(math.isclose(value,evidence[other]["score"],rel_tol=1e-12)
           and data[best][0] != data[other][0] for other in ranked[1:]):
        return keep("ambiguous")
    if original is not None:
        if selected not in evidence:
            return keep("uncertain_boundary")
        if data[best][0] == original or value < 1.1*evidence[selected]["score"]:
            return keep("retained")
    return dict(change="replaced" if original is not None else "recovered",
                selected=best,box=data[best][0],evidence=evidence)
