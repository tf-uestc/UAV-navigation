"""Pack a portable evidence sample for every scored flight, with hashes of all survey depths."""
import argparse
import hashlib
import json
import os
import re
from pathlib import Path
import zipfile


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def digest(path):
    sha=hashlib.sha256()
    with path.open("rb") as fp:
        for block in iter(lambda:fp.read(1024*1024),b""):
            sha.update(block)
    return sha.hexdigest()


def sample(folder):
    run=folder/"run"
    flight=read(run/"flight.json") if (run/"flight.json").is_file() else {}
    matches=folder/"detections/observations.json"
    detections=read(matches).get("rows",[]) if matches.is_file() else []
    for item in reversed(detections):
        result=item.get("result") or {}
        names=[item.get("exact_frame"),item.get("exact_depth")]
        if (result.get("mission_id")==flight.get("terminal_mission") and result.get("status")=="SUCCEEDED"
                and all(isinstance(n,str) and n==Path(n).name for n in names)):
            paths=[folder/"detections"/n for n in names]
            if all(p.is_file() for p in paths):
                return "terminal_confirmation",paths
    # Preserve the actual subject seen in a failed or absent scene if available.
    for path in reversed(sorted(run.glob("step-*/identity.json"))):
        obj=read(path).get("subject")
        if obj and isinstance(obj.get("view"),int):
            frames=read(path.parent/"views.json")["frames"]
            stem=frames[obj["view"]]["id"]
            if stem==Path(stem).name:
                return "subject_checked_at_station",[path.parent/(stem+ext) for ext in (".jpg",".npz")]
    candidates=sorted(run.glob("step-*/view0.npz"))
    if candidates:
        last=candidates[-1]
        return "last_observation_station",[last.with_suffix(".jpg"),last]
    return "no_survey",[]


def landmark_depths(run):
    """Locate the original depth frame for every observation ever recorded on the object map."""
    locations=set()
    for path in run.glob("step-*/memory.json"):
        for entry in read(path):
            locations.update((obs["step"],obs["view"]) for obs in entry["observations"])
    frames_by_site={}
    depths=[]
    for step,view in sorted(locations):
        site=run/("step-%02d"%step)
        if site not in frames_by_site:
            frames_by_site[site]=read(site/"views.json")["frames"]
        name=frames_by_site[site][view]["id"]
        depth=site/(name+".npz")
        if name!=Path(name).name or not depth.is_file():
            raise ValueError("Missing source depth for mapped observation at "+str(site))
        depths.append(depth)
    return depths


def pack(batch,out,partial=False):
    manifest=read(batch/"manifest.json")
    graded=[batch/c["id"] for c in manifest["cases"] if (batch/c["id"]/"independent-grade.json").exists()]
    if not partial and len(graded)!=len(manifest["cases"]):
        raise ValueError("The final archive requires all scheduled grades")
    files={batch/"manifest.json"}
    for pattern in ("task-*.json","parse-*.json"):
        files.update((batch/"task-specifications").glob(pattern))
    index={}
    for d in graded:
        name,items=sample(d)
        files.update(items)
        depths=landmark_depths(d/"run")
        files.update(depths)
        paths=["case.json","independent-grade.json","ground.txt","commit.txt","source-sha256.txt","truth-trajectory.json",
               "physics-contacts.json","launch.log","run/flight.json","run/trace.jsonl",
               "detections/observations.json","run/task-*.json"]
        for gl in ("map.png","views.json","choices.json","decision.json","memory.json","identity.json",
                   "current-ranking.json","semantic-ranking.json","navigation-grid.npz","view*.jpg",
                   "cloud-*.json","verify-*.json","reference-crop-*.json"):
            paths.append("run/step-*/"+gl)
        for pattern in paths:
            files.update(d.glob(pattern))
        index[d.name]=dict(sample=name,paired_files=[str(p.relative_to(batch)) for p in items],
                           landmark_depths=[str(p.relative_to(batch)) for p in depths],
                           raw_survey_depths={str(p.relative_to(batch)):digest(p) for p in sorted(d.glob("run/step-*/view*.npz"))})
    index=dict(commit=manifest["commit"],graded=len(graded),cases=index)
    temp=out.with_suffix(".partial")
    try:
        credentials=re.compile(rb"(?<![A-Za-z0-9])sk-[A-Za-z0-9_.-]{20,}|Bearer [A-Za-z0-9_.-]{18,}|BEGIN (?:RSA |EC |OPENSSH )?PRIVATE KEY")
        with zipfile.ZipFile(temp,"w",compression=zipfile.ZIP_DEFLATED,compresslevel=3) as archive:
            for p in sorted(files):
                if p.is_file():
                    if p.suffix in (".txt",".json",".jsonl",".log") and credentials.search(p.read_bytes()):
                        raise ValueError("Credential-like content in allowlisted file: "+str(p.relative_to(batch)))
                    archive.write(p,str(p.relative_to(batch)))
            archive.writestr("archive-index.json",json.dumps(index,ensure_ascii=False,indent=2))
        with zipfile.ZipFile(temp) as archive:
            if archive.testzip() is not None:
                raise ValueError("Archive checksum validation failed")
            names=set(archive.namelist())
            for key,v in index["cases"].items():
                assert key+"/independent-grade.json" in names
                assert all(p in names for p in v["paired_files"]+v["landmark_depths"])
        os.replace(temp,out)
    finally:
        if temp.exists():
            temp.unlink()
    return dict(commit=manifest["commit"],graded=len(graded),files=len(names),bytes=out.stat().st_size,sha256=digest(out))


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("batch",type=Path)
    parser.add_argument("out",type=Path)
    parser.add_argument("--partial",action="store_true")
    args=parser.parse_args()
    print(json.dumps(pack(args.batch,args.out,args.partial)))
