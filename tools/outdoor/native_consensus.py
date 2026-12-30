"""Q5 joins verified later native detection and Q2 without changing the prompt.

A native-only guess may never replace an existing Q2 detection. A complete
abstention is preserved unless two independent full/crop detections support
one of the measured boxes. The original sensor frame remains the reference.
"""
import argparse
from hashlib import sha256
import json
import math
from pathlib import Path

from navigation_core.storage import write_json
from .consensus import ORDER, aggregate, choose, overlap
from .tile_detect import WINDOWS, global_box

NATIVE = "q4.json"
VERSION = "native-confirmed-medoid-1"


def select(boxes, native):
    original = choose(boxes)
    if native is None:
        return dict(original, change="no_native")
    if (len(native) != 4 or any(type(x) not in (int, float) or not math.isfinite(x) for x in native)
            or not (0 <= native[0] < native[2] <= 1000 and 0 <= native[1] < native[3] <= 1000)):
        raise ValueError("invalid native detection")
    candidates = []
    for i, box in enumerate(boxes):
        if box is None:
            continue
        tile = i >= 2
        cut = tile and any(abs(x-y) <= 12 and p not in (0, 512)
                           for x,y,p in zip(box, (0,0,1000,1000), WINDOWS[i-2]))
        reg = global_box(box, i-2) if tile else box
        w = (.28 if cut else 1.) if tile else (.85, 1.25)[i]
        candidates.append((ORDER[i], reg, w, cut))
    candidates.append((NATIVE, native, 1.25, False))
    ranks = []
    for idx, (name, box, weight, cut) in enumerate(candidates):
        if cut:
            continue
        hits = [(k, overlap(box, b), w, partial) for k,b,w,partial in candidates
                if overlap(box,b) >= .35]
        if NATIVE not in {h[0] for h in hits} or sum(not h[3] for h in hits) < 2:
            continue
        # Preserving a real central-frame box when there is a supported tie
        # avoids replacing its accurately registered extent by the later one.
        vote = sum(w * (.5 + .5 * iou) for _,iou,w,_ in hits)
        ranks.append((vote, len(hits), weight, -idx, name, box, [h[0] for h in hits]))
    if not ranks:
        return dict(original, change="unconfirmed")
    vote, _, _, _, name, box, support = max(ranks)
    if vote <= original["vote"] and box != original["box"]:
        return dict(original, change="retain_stronger")
    return dict(box=box, status="ok", selected=name, vote=vote, support=support,
                change="confirmed" if box == original["box"] else "updated")


def checked_inputs(root, secondary, audit, *, audit_sha, consensus_sha):
    """Bind both pre-reviewed streams, then reconstruct the actual detector requests."""
    from .highres_fixture import rig_plan, _plan
    raw = audit.read_bytes()
    review = json.loads(raw)
    detect = review["detector"]
    eligibility = (secondary/"eligibility.json").read_bytes()
    reg = json.loads(eligibility)
    if (sha256(raw).hexdigest() != audit_sha or not review["full_pixels"] or review["pilot"] != 0
            or detect["ledger_verified"] is not True or detect["outcomes"] != review["assigned"]
            or detect["registered"] != detect["pixel_replays"]
            or review["eligibility_sha"] != sha256(eligibility).hexdigest()
            or review["capture_sha"] != reg["capture_sha"] or reg["schema"] != "native-registration-v1"):
        raise ValueError("independent exposure and ledger audit required")
    rows = rig_plan(root)
    keys = [r["sensor_id"] for r in rows]
    if (len(keys) != review["assigned"] or keys != sorted(reg["aligned"] + reg["rejected"])
            or len(reg["aligned"]) != detect["registered"]
            or sha256(_plan(rows)).hexdigest() != reg["plan_sha"] or reg["plan_sha"] != review["plan_sha"]):
        raise ValueError("station roster changed")
    q2, q4 = sha256(), sha256()
    for key in keys:
        digest = sha256((root/key/"consensus.json").read_bytes()).hexdigest()
        q2.update((digest+"  sensor/"+key+"/consensus.json\n").encode())
        q4.update((root/key/NATIVE).read_bytes())
    if q2.hexdigest()!=consensus_sha or q4.hexdigest()!=detect["q4_stream_sha"]:
        raise ValueError("detection stream changed")
    return rows, set(reg["rejected"]), review["eligibility_sha"]


def checked_receipts(folder, aux, row, missing, eligibility):
    import cv2
    from .grounding import API, LOG, StudyWallet, payload_for, envelope
    from .highres_detect import read
    from .tile_detect import model_input
    ledger=StudyWallet(LOG)
    key=folder.name
    raw=(folder/"sensor.json").read_bytes()
    if (key!=row["sensor_id"] or sha256(raw).hexdigest()!=row["central_sha"] or
            sha256((folder/"image.png").read_bytes()).hexdigest()!=row["exposure_sha"]):
        raise ValueError("station changed after audit")
    query=json.loads(raw)["query"]
    bgr=cv2.imread(str(folder/"image.png"))
    for i, path in enumerate(ORDER):
        rec=json.loads((folder/path).read_bytes())
        if i == 0:
            pixels=cv2.imread(str(folder/"rgb.jpg"))
        elif i == 1:
            pixels=cv2.resize(bgr,(1024,1024),interpolation=cv2.INTER_CUBIC)
        else:
            pixels=model_input(bgr,i-2)
        ledger.verify(rec,envelope(API,payload_for(pixels,query)))
    q4=json.loads((folder/NATIVE).read_bytes())
    if key in missing:
        if q4 != dict(status="no_registered_view",query=query,box=None,digest=eligibility,
                      elapsed_s=0.,cost_cny=0.,ledger_id=None):
            raise ValueError("unverified rejection")
    else:
        actual,pixels,reg=read(folder.parent,aux,row)
        if actual!=query or q4.get("registration")!=reg:
            raise ValueError("invalid native registration")
        ledger.verify(q4,envelope(API,payload_for(pixels,query)))


def combine(folder, aux, row, missing, eligibility):
    checked_receipts(folder,aux,row,missing,eligibility)
    q2 = aggregate(folder)
    if q2 != json.loads((folder/"consensus.json").read_bytes()):
        raise ValueError("Q2 changed")
    raw = (folder/NATIVE).read_bytes()
    q4 = json.loads(raw)
    if q4["query"] != q2["query"]:
        raise ValueError("different query")
    ledger, amount, elapsed = list(q2["ledger_id"]), q2["cost_cny"], q2["elapsed_s"]
    if q4["status"] == "no_registered_view":
        if (q4["ledger_id"] is not None or q4["box"] is not None or q4["elapsed_s"] != 0
                or q4["cost_cny"] != 0 or (folder/"native1024.json").exists()):
            raise ValueError("unregistered image billed or used")
    else:
        reg = q4["registration"]
        if (q4 != json.loads((folder/"native1024.json").read_bytes())
                or reg["central_sha"] != sha256((folder/"sensor.json").read_bytes()).hexdigest()
                or reg["exposure_sha"] != sha256((folder/"image.png").read_bytes()).hexdigest()
                or type(q4["ledger_id"]) is not int or q4["ledger_id"] <= 0
                or q4["model"] != q2["model"] or q4["prompt_sha256"] != q2["prompt_sha256"]
                or (q4["box"] is not None) != (q4["status"] == "ok")
                or not 0 <= q4["cost_cny"] < math.inf or not 0 <= q4["elapsed_s"] < math.inf):
            raise ValueError("unbound native detection")
        if q4["ledger_id"] in ledger:
            raise ValueError("unexpected repeated native exposure")
        ledger.append(q4["ledger_id"])
        amount = (round(amount*1e7)+round(q4["cost_cny"]*1e7))/1e7
        elapsed += q4["elapsed_s"]
    d = select([json.loads((folder/f).read_bytes())["box"] for f in ORDER], q4["box"])
    components = q2["components"] + [dict(path=NATIVE, status=q4["status"], ledger_id=q4["ledger_id"],
                                         sha256=sha256(raw).hexdigest(), digest=q4["digest"])]
    body = json.dumps([VERSION, components], sort_keys=True,separators=(",",":")).encode()
    return dict(d,kind=VERSION,query=q2["query"],model=q2["model"],prompt_sha256=q2["prompt_sha256"],
                ledger_id=ledger,cost_cny=amount,elapsed_s=elapsed,components=components,
                calls=len(ledger),digest=sha256(body).hexdigest())


def run(root,secondary,audit,*,audit_sha,consensus_sha):
    from collections import Counter
    import cv2
    cv2.setNumThreads(1)
    rows,missing,eligibility=checked_inputs(root,secondary,audit,audit_sha=audit_sha,
                                          consensus_sha=consensus_sha)
    counts=Counter()
    for row in rows:
        folder=root/row["sensor_id"]
        rec=combine(folder,secondary/"sensor",row,missing,eligibility)
        path=folder/"q5.json"
        if path.is_file():
            if json.loads(path.read_bytes()) != rec:
                raise ValueError("changed consensus")
        else:
            write_json(path, rec)
        counts[rec["change"]] += 1
    if not counts:
        raise ValueError("no records")
    print("native consensus",dict(counts))


if __name__=="__main__":
    arg=argparse.ArgumentParser()
    arg.add_argument("root", type=Path)
    arg.add_argument("secondary",type=Path)
    arg.add_argument("audit",type=Path)
    arg.add_argument("--audit-sha",required=True)
    arg.add_argument("--consensus-sha",required=True)
    run(**vars(arg.parse_args()))
