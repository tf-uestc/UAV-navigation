"""Offline perception runner. The only input root is sensor/; never open evaluation/ or plan."""
import argparse
from dataclasses import asdict
from hashlib import sha256
import json
from zipfile import BadZipFile
import zlib
from pathlib import Path
import tempfile
import time

import numpy as np

from navigation_core.outdoor.contracts import Estimate
from navigation_core.outdoor.ranging import estimate, supplement
from navigation_core.storage import write_json
from .sensors import legacy, native_depth, near_view, read_observation, view_for

PRIMARY = ("R0","R1","R2","R3","R4","R5")
LASER = PRIMARY[1:]
PARALLAX = ("F2","F2L","F3","F3N","F4","F4N","F5","F5R","F7","F9","F10")
COLOR_SINGLE = ("F11L","F11","F12L","F12")
SINGLE = COLOR_SINGLE+("F13L","F13")
WITH_NATIVE = ("F11","F12","F13")


def _single_only(modes, receipt, lateral):
    if set(SINGLE).intersection(modes) and (lateral is not None or receipt!="consensus.json"
            or set(modes)-set(SINGLE+("F1","F1C"))):
        raise ValueError("single-station inference requires central Q2 only")


def laser_with_depth(view,base,depth,depth_stamp):
    return estimate(view,"R7",base=base,
                    depth_view=near_view(view.camera,view.box,depth,depth_stamp))


def _relief_controls(view,baseline,bare,actual,native,cam,mode="F7",color=None):
    """Keep every station. Perturbations are diagnostics and cannot select a result."""
    from navigation_core.outdoor.relief import supplement as relief
    controls={}
    fields=("none","far_false","nan","near_false","jitter","keep_near","shift_local","shift_all")
    if mode=="F9":
        from navigation_core.outdoor.near_pair import supplement as relief
        fields+=("mirror_x","mirror_y","move_8px")
    if mode in WITH_NATIVE:
        if mode=="F13":
            from navigation_core.outdoor.range_contrast import supplement as relief
        elif mode=="F12":
            from navigation_core.outdoor.beam import supplement as relief
        else:
            from navigation_core.outdoor.single import supplement as relief
        fields+=("mirror_x","mirror_y","move_8px")
    for name in fields:
        observations=changed=0
        proof={}
        if view is None:
            check=baseline
            proof["modality"]="no_box"
        else:
            packet=None
            if name in ("far_false","nan","near_false","jitter"):
                invalid={"far_false":47.,"nan":np.nan,"near_false":1.4,"jitter":1.4}
                field=np.full((256,256),invalid[name],np.float32)
                if name=="jitter":
                    field+=np.random.RandomState(0).normal(0.,.00025,field.shape)
                packet=near_view(cam,view.box,field,cam.stamp_ns)
            if native is not None and name in ("keep_near","shift_local","shift_all"):
                d=native.depth_m
                valid=np.isfinite(d)&(d>=.30)&(d<=3.)
                observations=int(valid.sum())
                v,u=np.indices(d.shape)
                field=np.where(valid,d,np.where((v+u)%2,47.,np.nan)).astype(np.float32)
                if name!="keep_near":
                    select=valid.copy()
                    if name=="shift_local":
                        a,b=np.asarray(view.box).reshape(2,2)*.256
                        select&=(abs(u-.5*(a[0]+b[0]))<.10*(b[0]-a[0]))
                        select&=(abs(v-.5*(a[1]+b[1]))<.10*(b[1]-a[1]))
                    changed=int(select.sum())
                    field[select]+=np.where(field[select]<=1.65,.50,-.50)
                packet=near_view(cam,view.box,field,native.camera.stamp_ns)
            if native is not None and name in ("mirror_x","mirror_y","move_8px"):
                d=native.depth_m
                observations=int((np.isfinite(d)&(d>=.30)&(d<=3.)).sum())
                if name=="move_8px":
                    field=np.full_like(d,np.nan)
                    field[:,8:]=d[:,:-8]
                else:
                    field=np.flip(d,axis=1 if name=="mirror_x" else 0)
                changed=int(np.count_nonzero(~np.isclose(field,d,rtol=0,atol=0,equal_nan=True)))
                packet=near_view(cam,view.box,field,native.camera.stamp_ns)
            if mode in WITH_NATIVE and mode in COLOR_SINGLE:
                check=relief(baseline,view,packet,bgr=color,evidence=proof)
            else:
                check=relief(baseline,view,packet,evidence=proof)
        if ((name in fields[:5] and check!=bare) or
                (name=="keep_near" and check!=actual) or
                (bare.surface_enu is not None and check!=bare)):
            raise RuntimeError(mode+" depth affected a protected result")
        controls[name]=dict(estimate=asdict(check),r=check.range_m(cam),changed_vs_base=check!=baseline,
                            changed_vs_bare=check!=bare,changed_vs_actual=check!=actual,
                            native_count=observations,shifted_count=changed,modality=proof["modality"],
                            near=proof.get("near"),selected_row=proof.get("selected_row"),
                            native_pixel=proof.get("native_pixel"))
    return controls


def _frustum_controls(view,cam,color,others,baseline,paired,actual,proof,original):
    """A single depth-blind calculation is shared by all identical F9 abstentions."""
    from dataclasses import replace
    from navigation_core.outdoor.frustum import supplement as frustum
    checks={}
    fallback=actual
    record=proof
    if view is not None and baseline.surface_enu is None and paired.surface_enu is not None:
        # The actual F9 output is protected. This separate calculation is
        # used only to report the no-depth counterfactual, after selection.
        record={}
        fallback=frustum(baseline,view,color,others,evidence=record)
    for name,row in original.items():
        prior=Estimate(**row["estimate"])
        take=prior.surface_enu is None and view is not None
        if take and prior!=baseline:
            raise RuntimeError("F9 changed a rejected input")
        value=fallback if take else prior
        if ((name in ("none","nan","near_false","far_false","jitter") and value!=fallback)
                or (name=="keep_near" and value!=actual)
                or (baseline.surface_enu is not None and value!=baseline)):
            raise RuntimeError("F10 control affected protected output")
        checks[name]=dict(row,estimate=asdict(value),r=value.range_m(cam),
                          changed_vs_base=value!=baseline,changed_vs_bare=value!=fallback,
                          changed_vs_actual=value!=actual,modality=record["modality"] if take else row["modality"],
                          selected_row=record.get("selected_row") if take else row["selected_row"])
    probes={}
    for name in ("no_scan","latest_only","no_rgb","swapped_sides"):
        detail={"modality":"no_box","decision":"no_box"}
        value=paired
        if view is not None:
            current=view
            image=color
            sides=others
            if name=="no_scan":
                current=replace(view,scans=())
            elif name=="latest_only":
                current=replace(view,scans=view.scans[-1:])
            elif name=="no_rgb":
                image,sides=None,()
            elif len(others)==2:
                sides=[(c,others[1-i][1]) for i,(c,_) in enumerate(others)]
            value=frustum(paired,current,image,sides,evidence=detail)
        if (paired.surface_enu is not None or name=="no_scan") and value!=paired:
            raise RuntimeError("F10 invalid laser control")
        probes[name]=dict(estimate=asdict(value),r=value.range_m(cam),decision=detail["decision"],
                          selected_row=detail.get("selected_row"),changed_vs_actual=value!=actual)
    return dict(controls=checks,f9_controls=original,frustum_controls=probes,
                frustum_bare_estimate=asdict(fallback),frustum_bare_proof=record)


def infer(folder,modes,base=None,negative=False,receipt="detector.json",lateral=None):
    """Write one measurement or abstention for every requested mode. I/O is separately timed."""
    started=time.perf_counter()
    _single_only(modes,receipt,lateral)
    det=json.loads((folder/receipt).read_bytes())
    meta=json.loads((folder/"sensor.json").read_bytes())
    if det["query"]!=meta["query"]:
        raise ValueError("unexpected target description")
    cam,scans=read_observation(folder)
    box=det["box"]
    sample=dict(id=folder.name,receipt=receipt,box=box,detector=det["status"],
                camera=meta["camera"],digest=det["digest"],ledger_id=det["ledger_id"],
                model_s=det["elapsed_s"],model_cny=det["cost_cny"],
                nscans=len(scans),stamp_ns=cam.stamp_ns,
                age_ms=(cam.stamp_ns-scans[-1].stamp_ns)*1e-6 if scans else None,
                eye=cam.origin.tolist())
    view=None
    if box is not None:
        view=view_for(cam,scans,box)
    color=None
    if "F1C" in modes or set(PARALLAX+SINGLE).intersection(modes):
        import cv2
        cv2.setNumThreads(1)
    if "F1C" in modes or set(PARALLAX+COLOR_SINGLE).intersection(modes):
        color=cv2.imread(str(folder/"image.png"),cv2.IMREAD_COLOR)
        if color is None or color.shape!=(cam.height,cam.width,3):
            raise ValueError("invalid registered colour")
    if set(PARALLAX).intersection(modes):
        from .sensors import stereo_observations
        others,side_inputs=stereo_observations(folder,cam,lateral)
    dep=None
    depth_error=None
    def optional_depth():
        nonlocal dep,depth_error
        if dep is not None or depth_error:
            return dep
        try:
            ts=meta["depth_ns"]
            if (type(ts) is not int or not meta["first_ns"]<=ts<=meta["last_ns"]
                    or abs(ts-cam.stamp_ns)>20_000_000):
                raise ValueError("depth clock")
            dep=native_depth(folder)
        except (ValueError,OSError,KeyError,EOFError,TypeError,BadZipFile,zlib.error) as exc:
            depth_error=type(exc).__name__
        return dep
    sample["load_ms"]=(time.perf_counter()-started)*1000
    rows=[]
    baseline=None
    for mode in modes:
        t=time.perf_counter()
        proof=None
        if box is None:
            value=Estimate(None,None,"detector",0.,0,det["status"])
        elif mode=="R0":
            # R0 uses the exact file-based historical projection; count its adapter overhead.
            if optional_depth() is None:
                value=Estimate(None,None,"depth_legacy",0.,0,"missing_or_invalid_depth")
            else:
                with tempfile.TemporaryDirectory() as tmp:
                    value=legacy(cam,box,dep,Path(tmp))
        elif mode in LASER:
            value=estimate(view,mode)
            if mode==base:
                baseline=value
        elif mode in ("F1","F1C"):
            from navigation_core.outdoor.foreground import estimate as foreground
            value=foreground(view,color if mode=="F1C" else None)
        elif mode in SINGLE:
            if mode in ("F13L","F13"):
                from navigation_core.outdoor import range_contrast as single
            elif mode in ("F12L","F12"):
                from navigation_core.outdoor import beam as single
            else:
                from navigation_core.outdoor import single
            native=None
            laser_proof={}
            near_proof={}
            appearance={"bgr":color} if mode in COLOR_SINGLE else {}
            bare=value=single.laser(view,evidence=laser_proof,**appearance)
            laser_ms=(time.perf_counter()-t)*1e3
            if mode in WITH_NATIVE:
                if bare.surface_enu is None and not laser_proof["depth_blocked"] and optional_depth() is not None:
                    native=near_view(cam,box,dep,meta["depth_ns"])
                value=single.supplement(bare,view,native,evidence=near_proof,**appearance)
        elif mode in ("F2","F2L"):
            from navigation_core.outdoor.foreground import estimate as foreground
            from navigation_core.outdoor.parallax import estimate as triangulate
            laser=foreground(view) if mode=="F2L" else None
            value=triangulate(view,color,others,laser=laser)
        elif mode in ("F3","F3N"):
            from navigation_core.outdoor.surface import estimate as surface
            native=(near_view(cam,box,dep,meta["depth_ns"])
                    if mode=="F3N" and optional_depth() is not None else None)
            value=surface(view,color,others,depth_view=native)
        elif mode in ("F4","F4N"):
            from navigation_core.outdoor.dense import estimate as dense
            from navigation_core.outdoor.near_backup import supplement as backup
            baseline=dense(view,color,others)
            value=baseline
            if mode=="F4N" and baseline.surface_enu is None and optional_depth() is not None:
                value=backup(baseline,view,near_view(cam,box,dep,meta["depth_ns"]))
        elif mode in ("F5","F5R"):
            from navigation_core.outdoor.dense import estimate as dense
            from navigation_core.outdoor.visibility import complete
            proof={}
            baseline=dense(view,color,others)
            base_ms=(time.perf_counter()-t)*1e3
            value=complete(view,color,others,baseline,refine=mode=="F5R",evidence=proof)
        elif mode in ("F7","F9","F10"):
            from navigation_core.outdoor.dense import estimate as dense
            from navigation_core.outdoor.relief import supplement as relief
            if mode in ("F9","F10"):
                from navigation_core.outdoor.near_pair import supplement as relief
            baseline=dense(view,color,others)
            base_ms=(time.perf_counter()-t)*1e3
            native=None
            relief_proof={}
            bare=relief(baseline,view,evidence=relief_proof)
            value=bare
            if bare.surface_enu is None and optional_depth() is not None:
                native=near_view(cam,box,dep,meta["depth_ns"])
                value=relief(baseline,view,native,evidence=relief_proof)
            if mode=="F10":
                from navigation_core.outdoor.frustum import supplement as frustum
                f9_ms=(time.perf_counter()-t)*1e3
                paired=value
                frustum_proof={}
                value=frustum(paired,view,color,others,evidence=frustum_proof)
        elif mode=="R7" and base in LASER:
            # Measure full R7 inference even when other modes were computed above.
            baseline=estimate(view,base)
            value=baseline
            if baseline.surface_enu is None:
                native=(near_view(cam,box,dep,meta["depth_ns"]) if optional_depth() is not None else None)
                value=supplement(baseline,view,native)
        else:
            raise ValueError("mode or R7 base not frozen")
        elapsed=(time.perf_counter()-t)*1e3
        out=dict(sample,mode=mode,**asdict(value),range_m=value.range_m(cam),ms=elapsed,
                 depth_error=depth_error if mode in ("R0","R7","F3N","F4N","F7","F9","F10")+WITH_NATIVE else None)
        if mode in SINGLE:
            if box is None:
                bare=value
                native=None
                laser_ms=elapsed
                laser_proof={"modality":"no_box","decision":"no_box"}
                near_proof={"modality":"no_box"} if mode in WITH_NATIVE else {}
            if bare.surface_enu is not None and bare!=value:
                raise RuntimeError("single-station laser override")
            if value.surface_enu is not None:
                record=laser_proof if value==bare else near_proof
                if value.source=="lidar":
                    point=scans[-1].points_enu[record["selected_row"]]
                elif value.source=="near_depth" and native is not None:
                    u,v=record["native_pixel"]
                    point=native.camera.origin+native.camera.rays([u,v])*float(native.depth_m[v,u])
                else:
                    raise RuntimeError("unknown single-station source")
                if not np.array_equal(point,value.surface_enu):
                    raise RuntimeError("missing original single-station measurement")
            files=["sensor.json","image.png","lidar.npz",receipt]
            if native is not None:
                files.append("depth.npz")
            out.update(single_inputs={n:sha256((folder/n).read_bytes()).hexdigest() for n in files},
                       bare_estimate=asdict(bare),laser_proof=laser_proof,near_proof=near_proof,
                       laser_ms=laser_ms,additional_ms=elapsed-laser_ms)
            if negative and mode in WITH_NATIVE:
                out["controls"]=_relief_controls(view,bare,bare,value,native,cam,mode,color)
        if mode in PARALLAX:
            out.update(side_inputs=side_inputs)
        if proof is not None:
            out.update(base="F4",base_estimate=asdict(baseline),visibility_proof=proof,
                       f4_ms=base_ms,additional_ms=elapsed-base_ms)
            if baseline.surface_enu is not None and value!=baseline and (
                    mode!="F5R" or value.reason!="visibility_same_surface" or
                    value.source!="lidar" or baseline.source!="lidar"):
                raise RuntimeError("unverified replacement of an existing estimate")
            if value.surface_enu is not None and value!=baseline and (
                    value.source!="lidar" or proof.get("selected_row") is None):
                raise RuntimeError("missing visibility measurement provenance")
        if mode in ("F7","F9","F10"):
            if box is None:
                baseline=bare=value
                base_ms=elapsed
                native=None
                relief_proof={"modality":"no_box"}
                if mode=="F10":
                    paired=value
                    f9_ms=elapsed
                    frustum_proof={"modality":"no_box","decision":"no_box"}
            prior=paired if mode=="F10" else value
            if ((baseline.surface_enu is not None and bare!=baseline) or
                    (bare.surface_enu is not None and prior!=bare)):
                raise RuntimeError(mode+" overwrote an existing measurement")
            if prior.surface_enu is not None and prior!=baseline:
                if prior.source=="lidar":
                    p=scans[-1].points_enu[relief_proof["selected_row"]]
                elif prior.source=="near_depth" and mode=="F7":
                    u,v=relief_proof["native_pixel"]
                    p=cam.origin+native.camera.rays([u,v])*float(native.depth_m[v,u])
                else:
                    raise RuntimeError("unknown "+mode+" source")
                if not np.array_equal(p,prior.surface_enu):
                    raise RuntimeError(mode+" point is not a raw measurement")
            out.update(base="F4",base_estimate=asdict(baseline),bare_estimate=asdict(bare),
                       relief_proof=relief_proof,f4_ms=base_ms,additional_ms=elapsed-base_ms)
            if mode=="F10":
                if value!=paired and (paired.surface_enu is not None or value.source!="lidar"
                        or value.support<3 or not scans or frustum_proof["scan_ns"]!=scans[-1].stamp_ns
                        or not np.array_equal(scans[-1].points_enu[frustum_proof["selected_row"]],value.surface_enu)):
                    raise RuntimeError("F10 changed a protected point or lost raw evidence")
                out.update(f9_estimate=asdict(paired),frustum_proof=frustum_proof,
                           f9_ms=f9_ms,frustum_ms=elapsed-f9_ms)
            if negative:
                if mode=="F10":
                    checks=_relief_controls(view,baseline,bare,paired,native,cam,"F9")
                    out.update(_frustum_controls(view,cam,color,others,baseline,paired,value,frustum_proof,checks))
                else:
                    out["controls"]=_relief_controls(view,baseline,bare,value,native,cam,mode)
        if mode=="F4N" and box is not None:
            out.update(base="F4",base_estimate=asdict(baseline))
            if baseline.surface_enu is not None and value!=baseline:
                raise RuntimeError("unnecessary near-field override")
            if negative:
                controls={}
                for name,sd in (("none",None),("near_false",1.4),("far_false",47.),
                                ("nan",np.nan),("jitter",1.4)):
                    packet=None
                    if sd is not None:
                        field=np.full((256,256),sd,np.float32)
                        if name=="jitter":
                            field+=np.random.RandomState(0).normal(0.,.00025,field.shape)
                        packet=near_view(cam,box,field,cam.stamp_ns)
                    check=backup(baseline,view,packet)
                    controls[name]=dict(changed_vs_base=check!=baseline,valid=check.surface_enu is not None,
                                        r=check.range_m(cam),source=check.source,reason=check.reason)
                    if ((baseline.surface_enu is not None and baseline!=check) or
                            (baseline.surface_enu is None and check.surface_enu is not None)):
                        raise RuntimeError("near-field control changed decision")
                out["controls"]=controls
        if mode=="R7" and box is not None:
            if baseline is None:
                baseline=estimate(view,base)
            out.update(base=base,base_estimate=asdict(baseline))
            if baseline.surface_enu is not None and baseline!=value:
                raise RuntimeError("unexpected override of accepted laser")
            if negative:
                controls={}
                for name,sd in (("none",None),("near_false",1.4),("far_false",47.),("nan",np.nan)):
                    v=(estimate(view,"R7",base=base) if sd is None else
                       laser_with_depth(view,base,np.full((256,256),sd,np.float32),cam.stamp_ns))
                    controls[name]=dict(changed_vs_laser=v!=baseline,
                                        valid=v.surface_enu is not None,
                                        r=v.range_m(cam),source=v.source,reason=v.reason)
                    if ((baseline.surface_enu is not None and v!=baseline)
                            or (baseline.surface_enu is None and name!="near_false" and v.surface_enu is not None)):
                        raise RuntimeError("depth reliability invariant failed")
                out["controls"]=controls
        rows.append(out)
    return rows


def run(root,out,modes,base=None,negative=False,receipt="detector.json",lateral=None):
    _single_only(modes,receipt,lateral)
    if any(v not in PRIMARY+("R7","F1","F1C")+PARALLAX+SINGLE for v in modes) or ("R7" in modes and base not in LASER):
        raise ValueError("choose a valid mode and base")
    if bool(set(PARALLAX).intersection(modes))!=(lateral is not None):
        raise ValueError("supply auxiliary observations only for parallax methods")
    out.mkdir(exist_ok=True,parents=True)
    settings=dict(modes=list(modes),base=base,negative=negative,receipt=receipt)
    if lateral is not None:
        if lateral.name!="sensor" or not lateral.is_dir():
            raise ValueError("secondary sensor root required")
        packets=sorted(lateral.glob("*/side.json"))
        settings.update(secondary_sha=sha256(b"".join(p.read_bytes() for p in packets)).hexdigest(),
                        secondary_count=len(packets))
    snapshot=out/"settings.json"
    if snapshot.exists() and json.loads(snapshot.read_bytes())!=settings:
        raise ValueError("do not mix methods or detector versions")
    write_json(snapshot,settings)
    files=sorted(root.glob("*/sensor.json"))
    missing=0
    for i,item in enumerate(files):
        directory=item.parent
        target=out/(directory.name+".json")
        if not (directory/receipt).is_file():
            missing+=1
            continue
        # Cheap resumability in one frozen run directory. Verify sensor digests independently.
        identity=sha256(item.read_bytes()+(directory/receipt).read_bytes()).hexdigest()
        if target.exists():
            if json.loads(target.read_bytes())["identity"]!=identity:
                raise ValueError("sensor or receipt changed")
            continue
        rows=infer(directory,modes,base,negative,receipt,lateral)
        write_json(target,dict(identity=identity,estimates=rows))
        if i%50==0:
            print("estimated",i+1,len(files),flush=True)
    print("files",len(files),"no_receipt",missing)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("root",type=Path)
    p.add_argument("out",type=Path)
    p.add_argument("--modes",nargs="+",default=PRIMARY)
    p.add_argument("--base",choices=LASER)
    p.add_argument("--negative",action="store_true")
    p.add_argument("--receipt",default="detector.json")
    p.add_argument("--lateral",type=Path)
    args=p.parse_args()
    run(**vars(args))
