"""Export compact acquisition and flight evidence. Keys and environment files are never collected."""
import argparse
import csv
import hashlib
import json
import math
import shutil
import tarfile
from pathlib import Path


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument("root",type=Path)
    ap.add_argument("export",type=Path)
    args=ap.parse_args()
    root,out=args.root.resolve(),args.export.resolve()
    out.mkdir(parents=True,exist_ok=True)

    def keep(path):
        if path.is_file():
            relative=path.relative_to(root)
            (out/relative.parent).mkdir(parents=True,exist_ok=True)
            shutil.copy2(str(path),str(out/relative))
    for n in ("comparison.csv","contrast.json","phase1-system-regression.txt","phase1-offline-regression.txt"):
        keep(root/n)
    for scene in sorted(root.glob("set-*")):
        for f in scene.glob("start/*.json"):
            keep(f)
        keep(scene/"start/map.png")
        keep(scene/"visibility-audit.json")
    attempts=[]
    for folder in sorted(root.glob("flight-*")):
        result=folder/"run/flight.json"
        if not result.exists():
            continue
        data=json.loads(result.read_text())
        if "grounded" not in data and "failure" not in data and "landing_failure" not in data:
            continue
        contact=folder/"physics-contacts.json"
        physics=json.loads(contact.read_text()) if contact.exists() else {}
        attempts.append(dict(attempt=folder.name,side=data.get("picked",{}).get("id"),found=data.get("found",False),
                             phase=data.get("visual"),failure=data.get("failure"),grounded=data.get("grounded"),
                             contacts_passed=physics.get("passed"),target_center_m=data.get("target_distance"),
                             target_estimate_error_m=data.get("object_error"),passed=data["passed"] and physics.get("passed") is True))
        for n in ("run/flight.json","run/choices.json","run/live-rank.json","run/views.json","run/map.png",
                  "ground.txt","independent-grade.json","physics-contacts.json","layout.txt","detections/observations.json"):
            keep(folder/n)
        detections=folder/"detections/observations.json"
        if detections.exists():
            items=json.loads(detections.read_text())["rows"]
            for selected in (items[:1]+items[-1:]):
                name=selected.get("exact_frame")
                if name and Path(name).name==name:
                    keep(folder/"detections"/name)
    (out/"attempts.json").write_text(json.dumps(attempts,indent=2))
    source=Path(__file__).resolve().parent
    hashes={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(source.iterdir())
            if p.suffix in (".py",".sh")}
    (out/"experiment-source-sha256.json").write_text(json.dumps(hashes,indent=2))
    archive=out.with_suffix(".tgz")
    with tarfile.open(str(archive),"w:gz") as tar:
        tar.add(str(out),arcname="evidence")
    print(archive,archive.stat().st_size)
    print(json.dumps(attempts))


if __name__=="__main__":
    main()
