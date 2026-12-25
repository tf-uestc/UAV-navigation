"""Grade archived Gazebo trials. Never changes original flights or counts retries as tasks."""
import argparse
import csv
import json
from pathlib import Path
import re
import sys
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
from tools.localization.metrics import errors, evidence, quality, read, resources


def load(path):
    return json.loads(path.read_text(encoding="utf-8"))


def write(path,rows):
    if not rows:
        return
    keys=list(dict.fromkeys(k for r in rows for k in r))
    with path.open("w",encoding="utf-8-sig",newline="") as f:
        w=csv.DictWriter(f,fieldnames=keys,lineterminator="\n")
        w.writeheader()
        for row in rows:
            w.writerow({k:round(float(v),6) if isinstance(v,(float,np.floating)) else v
                        for k,v in row.items()})


def evaluate(group,scene,seed):
    side="left" if seed==241 else "right"
    d=group/scene/"A"/("clear-"+side)/("seed-"+str(seed))
    key=scene+"-"+str(seed)
    rc=int((group/(key+".rc")).read_text())
    flight=load(d/"run/flight.json")
    contact=load(d/"physics-contacts.json")
    clear=contact["passed"] and not contact["iris_obstacle_contacts"]
    done="landed and disarmed" in (d/"ground.txt").read_text()
    trace=[json.loads(s) for s in (d/"run/trace.jsonl").read_text(encoding="utf-8").splitlines()]
    log=(group.parent/(group.name+".log")).read_text(encoding="utf-8")
    sec=int(re.search(r" end "+key+r" \d+ (\d+)",log)[1])
    ledger=[json.loads(s) for s in (d/"provider.jsonl").read_text().splitlines()]
    starts=[p for p in ledger if p["event"]=="start"]
    row=dict(group=group.name,scene=scene,seed=seed,layout=side,code=rc,
             success=False,found=bool(flight.get("found")),ground=done,
             contact_check=bool(clear),cold_wall_s=sec,trace_s=trace[-1][0]-trace[0][0] if trace else None,
             model=",".join(sorted({p["model"] for p in starts})),calls=len(starts))
    if scene=="warehouse":
        row.update(success=bool(rc==0 and flight.get("passed") and done and clear),
                   target_m=flight.get("object_error"),reason=flight.get("failure",""))
        review=d/"run/instance-check"
        if (review/"identity.json").exists():
            ident=load(review/"identity.json")
            row["identity_verdict"]=ident["verdict"]
            if ident.get("subject") and ident.get("reference"):
                eye=np.array(load(review/"views.json")["frames"][0]["pose"][:2])
                def endpoint(item):
                    xy=np.array([item["x"],item["y"]])
                    ray=eye-xy
                    length=np.linalg.norm(ray)
                    return xy+ray/max(.001,length)*min(.6,.35*length)
                row["reference_span_m"]=np.linalg.norm(endpoint(ident["subject"])-endpoint(ident["reference"]))
    else:
        grade=load(d/"grade.json")
        result=grade["row"]
        row.update(success=result["success"],target_m=result["target_error_m"],
                   entered=result["entered"],path_m=result["path_length_m"],
                   reason="" if result["success"] else result["reason"],
                   failed_checks=",".join(k for k,v in grade["checks"].items() if not v))
    if not row["success"]:
        row["reason"]=flight.get("landing_failure") or flight.get("landing_error") or row["reason"] or "not_passed"
    row.update(resources(group/(key+".stats")))
    data=track=None
    if group.name!="L0":
        data=read(d/"samples.jsonl")
        metrics,track=quality(data)
        row.update(metrics)
        row.update(camera=load(d/"rig.json")["camera"],fx=data["camera"][0][3][2][0])
        if row["camera"]!=("d435i" if group.name=="L3" else "default"):
            raise ValueError("wrong camera for "+group.name)
        if group.name in ("L2","L3"):
            if row["ev_xyz_flags"]==0 or row["ev_stream"]==0 or not (d/"handover.json").is_file():
                raise ValueError("missing active external-position fusion evidence: "+str(d))
            row.update(points=sum(r[3][1] for r in data["cloud"]))
            row.update(xyz_all_air_samples=bool(row["air_flags"]==row["ev_xyz_flags"]==row["gps_off_flags"]))
    return row,track,d


def qualification(d,out):
    flight=load(d/"run/flight.json")
    samples=read(d/"samples.jsonl")
    metrics,track=quality(samples)
    t,gt,rg,e,r=track[:5]
    events=flight["events"]
    rows=[]
    for (name,begin,_),(_,end,_) in zip(events,events[1:]):
        mask=(t>=begin)&(t<end)
        if mask.sum()<2:
            continue
        vals=errors(*(x[mask] for x in track[:5]))
        vals.update(z_min=gt[mask,2].min(),z_max=gt[mask,2].max(),
                    turn_deg=np.degrees(np.diff(np.unwrap(np.arctan2(rg[mask,1,0],rg[mask,0,0]))).sum()),
                    start_end_diff_m=np.linalg.norm(gt[mask][0]-gt[mask][-1]))
        rows.append(dict(test=name,**vals))
    write(out/"segments.csv",rows)
    views=d/"run/views.json"
    contact=load(d/"physics-contacts.json")
    metrics.update(passed=flight.get("passed",False),ground=flight.get("grounded",False),
                   contacts_ok=bool(contact["passed"] and not contact["iris_obstacle_contacts"]),
                   views=len(load(views)["frames"]) if views.exists() else 0)
    if metrics["passed"]:
        from adapters.gazebo.scene_specs import geometry
        door=geometry("two_room_backpacks",241,False,"clear")
        idx=np.flatnonzero((gt[:-1,0]<=door["door_x"])&(gt[1:,0]>door["door_x"]))
        if len(idx):
            i=idx[0]
            v=np.interp(door["door_x"],gt[i:i+2,0],gt[i:i+2,1])
            metrics.update(door_y=v,through_door=bool(abs(v-door["door_y"])<door["door_width"]/2))
        frames=load(views)["frames"]
        angles=np.degrees(np.unwrap([f["pose"][-1] for f in frames]))
        metrics.update(view_step_error_deg=max(abs(np.diff(angles)-45)),
                       all_views=all((d/"run"/(f["id"]+suffix)).is_file() for f in frames
                                     for suffix in (".jpg",".npz")))
        metrics["verified"]=all([metrics["ground"],metrics["contacts_ok"],metrics["views"]==8,
                                 metrics["evidence_ok"],metrics["coverage"]>.98,
                                 evidence(samples,events[0][1],events[-1][1]),
                                 metrics.get("through_door"),metrics["all_views"],
                                 metrics["ev_xyz_flags"]==metrics["gps_off_flags"]==metrics["air_flags"]>0,
                                 not metrics["fault"],[r["test"][:2] for r in rows]==
                                 ["T1","T2","T3","T4","T5","T6","T7","T2"]])
    write(out/"qualification.csv",[metrics])
    return metrics,track


def main(argv=None):
    p=argparse.ArgumentParser()
    p.add_argument("root",type=Path)
    p.add_argument("output",type=Path)
    p.add_argument("--qualification")
    p.add_argument("--left-only",action="store_true",help="one seed per scene (241)")
    p.add_argument("--groups",nargs="*",default=["L0","L1","L2","L3"])
    args=p.parse_args(argv)
    out=args.output
    out.mkdir(parents=True,exist_ok=True)
    from tools.localization.figures import route,grid,panorama,descent
    if args.qualification:
        d=args.root/args.qualification/"two_room_backpacks/A/clear-left/seed-241"
        metrics,track=qualification(d,out)
        print(args.qualification,metrics)
        route(d,track,out/"qualification.png")
        if metrics.get("all_views"):
            panorama(d/"run",out/"views.jpg")
    rows=[]
    for name in args.groups:
        group=args.root/name
        for scene in ("warehouse","two_room_backpacks"):
            for seed in ((241,) if args.left_only else (241,242)):
                row,track,d=evaluate(group,scene,seed)
                row["revision"]=(group/"commit").read_text().strip()
                rows.append((row,track,d))
                print(name,scene,seed,row["success"],row["calls"],row.get("ate_m"),row["reason"])
    write(out/"trials.csv",[r[0] for r in rows])
    if rows:
        grid(rows,out/"trials.png")
        descent(rows,out/"landing.png")
    return int(bool(args.qualification) and not metrics.get("verified", False))


if __name__=="__main__":
    raise SystemExit(main())
