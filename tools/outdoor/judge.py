"""Post-hoc evaluation only. Never import in a detector, estimator, controller or view selector."""
import argparse
from collections import Counter
from hashlib import sha256
import json
import math
from pathlib import Path
import statistics

import cv2
import numpy as np

from navigation_core.storage import write_json

FROZEN={
    "D":"eebc7e2bf7a70161bbc912a05d5e3ba02dca69aecb744381428e428ab1c64685",
    "H":"724879a2acd4169d5cb00e96baeb38cbf57bb017343a5d93e5d876f3b9b256e3",
    "J":"738865becaa90d9d2d2e331da433c048ca00949c1c3656a1fb3114fbb90ab799",
}


def read(path):
    return json.loads(path.read_bytes())


def classification(gt):
    if not gt or not gt.get("reference_verified"):
        return "unverified"
    count=gt["mask_repeat_pixels"]
    if count==0:
        return "absent"
    left,top,right,bottom=gt["tight_px"]
    if count<64 or min(right-left,bottom-top)<4:
        return "weak"
    if not gt.get("measurable_surface") or not gt.get("surface_m",0)>0:
        return "unverified"
    return "observable" if gt["surface_m"]<=20 else "far"


def associate(box,gt,mask):
    if box is None or not gt or not gt.get("mask_repeat_pixels"):
        return 0.,0.
    a,b,c,d=np.array(box,float)*.512
    x,y,w,h=gt["tight_px"]
    intersect=max(0.,min(w,c)-max(x,a))*max(0.,min(h,d)-max(y,b))
    iou=intersect/((c-a)*(d-b)+(w-x)*(h-y)-intersect)
    # Half-open integer frame-edge coordinates; test pixel centres.
    v,u=np.nonzero(mask)
    coverage=np.mean((u+.5>=a)&(u+.5<c)&(v+.5>=b)&(v+.5<d))
    return float(iou),float(coverage)


def target(gt):
    origin=np.asarray(gt["camera_enu"])
    ray=(np.array(gt["ref_uv"])-255.5)/256.
    ray=np.asarray(gt["axes_enu"])@np.r_[ray,1.]
    ray=ray/np.linalg.norm(ray)
    return origin,ray,origin+gt["ref_slant_m"]*ray


def score(row,gt,mask,measurement,original=None):
    """The initial opportunity fixes the denominator even for a real second view."""
    category=classification(gt) if original is None else original["class"]
    idx=row["id"]
    result=dict(id=idx,group=row["group"],object=row["object"],condition=row["condition"],
                intended_range=row["intended_range"],channel=row["channel"],planned_negative=row["planned_negative"],
                final_channel=measurement.get("camera"),mode=measurement["mode"],
                final_class=classification(gt),reference_m=gt.get("surface_m"),mask_px=gt.get("mask_repeat_pixels"),
                initial_m=gt.get("surface_m") if original is None else original.get("reference_m"))
    result["class"]=category
    result.update({k:measurement.get(k) for k in (
        "box","detector","digest","ledger_id","model_s","model_cny","age_ms","nscans","confidence",
        "support","source","reason","range_m","surface_enu","center_enu","ms","load_ms","base",
        "second_look","shift_m","decision_ms","second_s","controls","initial_detector","initial_ledger_id")})
    box=measurement.get("box")
    iou,cover=associate(box,gt,mask)
    matched=bool(iou>=.25 and cover>=.35 and gt.get("reference_verified") and
                 gt.get("measurable_surface") and gt.get("surface_m",0)>0)
    reported=measurement.get("range_m")
    estimate=measurement.get("surface_enu")
    # Reporting a wrong target is not an abstention. Preserve it for false-positive accounting.
    returned=bool(estimate is not None and all(math.isfinite(x) for x in estimate)
                  and reported is not None and math.isfinite(reported) and reported>0)
    valid=matched and returned
    result.update(iou=iou,coverage=cover,detected=box is not None,matched=matched,
                  returned=returned,valid=valid,hit05=False)
    if not valid:
        result["failure"]=("no_ground_truth" if classification(gt)=="unverified" else
                           "no_box" if box is None else "wrong_box" if not matched else "no_range")
        return result
    origin,ray,ref_pt=target(gt)
    offset=np.array(estimate)-origin
    bearing=math.degrees(math.acos(np.clip(np.dot(offset,ray)/np.linalg.norm(offset),-1.,1.)))
    anchor=np.array(gt["anchor"])[[1,0,2]]*[1,1,-1]
    signed=reported-gt["surface_m"]
    result.update(signed_m=signed,ae_m=abs(signed),hit05=abs(signed)<=.5,
                  direction_deg=bearing,visible_xyz_m=math.dist(estimate,ref_pt),
                  surface_to_anchor_m=math.dist(estimate,anchor),
                  center_to_anchor_m=math.dist(measurement["center_enu"],anchor)
                     if measurement.get("center_enu") is not None else None,
                  failure="large_error" if abs(signed)>.5 else None)
    return result


def stat(rows,key,quantile=None):
    data=[r[key] for r in rows if r.get(key) is not None]
    if not data:
        return None
    return statistics.mean(data) if quantile is None else float(np.quantile(data,quantile))


def metrics(public):
    pop=[r for r in public if r["class"]=="observable"]
    m=[r for r in pop if r["valid"]]
    n=len(pop)
    d=sum(r["matched"] for r in pop)
    neg=[r for r in public if r["class"]=="absent"]
    return dict(N=n,detected=sum(r["detected"] for r in pop),matched=d,M=len(m),
                rate=len(m)/n if n else None,conditional=len(m)/d if d else None,
                hit05=sum(r["hit05"] for r in pop),mae=stat(m,"ae_m"),p95=stat(m,"ae_m",.95),
                median=stat(m,"ae_m",.5),bias=stat(m,"signed_m"),angle=stat(m,"direction_deg"),
                angle_p95=stat(m,"direction_deg",.95),visible_xyz=stat(m,"visible_xyz_m"),
                anchor_surface=stat(m,"surface_to_anchor_m"),anchor_center=stat(m,"center_to_anchor_m"),
                ms=stat(pop,"ms"),p95_ms=stat(pop,"ms",.95),load_ms=stat(pop,"load_ms"),
                wrong_outputs=sum(r["returned"] and not r["matched"] for r in pop),
                absent=len(neg),absent_boxes=sum(r["detected"] for r in neg),
                absent_returns=sum(r["returned"] for r in neg),
                review=sum(bool(r.get("second_look")) for r in public),
                fallback=sum(r["source"]=="near_depth" for r in pop),
                failures=Counter(r["failure"] for r in pop if r["failure"]))


def best_laser(rows):
    """Pre-registered D selector. It cannot be called on a holdout."""
    if {r["group"] for r in rows}!={"D"}:
        raise ValueError("selection on development only")
    modes=["R1","R2","R3","R4","R5"]
    ids={r["id"] for r in rows}
    def key(m):
        subset=[r for r in rows if r["mode"]==m]
        if {r["id"] for r in subset}!=ids or len(subset)!=len(ids):
            raise ValueError("unpaired modes")
        info=metrics(subset)
        if not info["N"]:
            raise ValueError("no observable opportunities")
        return (-info["hit05"],-info["M"],info["mae"] if info["M"] else math.inf,m)
    return min(modes,key=key)


def reference(path):
    if not (path/"reference.json").is_file():
        return {},None
    gt=read(path/"reference.json")
    mask=cv2.imread(str(path/"mask.png"),cv2.IMREAD_GRAYSCALE)
    if mask is None or mask.shape!=(512,512) or np.count_nonzero(mask)!=gt["mask_repeat_pixels"]:
        raise ValueError("invalid reference mask")
    return gt,mask


def evaluate(root,pred,out,select=False):
    plan=read(root/"plan.json")
    if len({item["id"] for item in plan})!=len(plan):
        raise ValueError("duplicate IDs")
    settings=read(pred/"settings.json")
    modes=settings["modes"]
    rows=[]
    for item in plan:
        i=item["id"]
        gt,mask=reference(root/"evaluation"/i)
        f=pred/(i+".json")
        records={}
        if f.is_file():
            doc=read(f)
            entries=doc["estimates"]
            records={r["mode"]: r for r in entries}
            if len(entries)!=len(modes) or set(records)!=set(modes) or any(r["id"]!=i for r in entries):
                raise ValueError("incomplete measurements")
            packet=root/"sensor"/i
            receipt=packet/settings["receipt"]
            det=read(receipt)
            if doc["identity"]!=sha256((packet/"sensor.json").read_bytes()+receipt.read_bytes()).hexdigest():
                raise ValueError("changed sensor packet")
            for r in entries:
                if (r["box"]!=det["box"] or r["digest"]!=det["digest"] or r["ledger_id"]!=det["ledger_id"]
                        or r["detector"]!=det["status"] or r["camera"]!=item["channel"]):
                    raise ValueError("unpaired sources")
                pt=r["surface_enu"]
                if (pt is None)!=(r["range_m"] is None) or (pt is not None and (
                        r["box"] is None or not math.isclose(math.dist(pt,r["eye"]),r["range_m"],abs_tol=1e-7))):
                    raise ValueError("inconsistent estimated range")
                if gt and math.dist(r["eye"],gt["camera_enu"])>.01:
                    raise ValueError("estimated/recorded camera disagreement")
        for mode in modes:
            r=records.get(mode,dict(id=i,mode=mode,reason="missing_packet_or_receipt"))
            rows.append(score(item,gt,mask,r))
    result=dict(plan_sha256=sha256((root/"plan.json").read_bytes()).hexdigest(),
                categories=Counter(r["class"] for r in rows if r["mode"]==modes[0]),
                modes={m:metrics([r for r in rows if r["mode"]==m]) for m in modes})
    if select:
        if (len(plan)!=228 or result["plan_sha256"]!=FROZEN["D"] or any(r["reason"]=="missing_packet_or_receipt" for r in rows)
                or result["categories"].get("unverified",0)):
            raise ValueError("incomplete D for freezing")
        result["base"]=best_laser(rows)
    out.mkdir(exist_ok=True,parents=True)
    write_json(out/"rows.json",rows)
    write_json(out/"summary.json",result)
    print("all opportunities",result["categories"],"base",result.get("base"))
    for m,j in result["modes"].items():
        print(m,*[f"{k}={j[k]}" for k in ("N","matched","M","hit05","mae","p95","angle","fallback")])


if __name__=="__main__":
    p=argparse.ArgumentParser()
    for name in ("root","pred","out"):
        p.add_argument(name,type=Path)
    p.add_argument("--select",action="store_true")
    evaluate(**vars(p.parse_args()))
