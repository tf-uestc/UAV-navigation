"""Summarize start-only checks and aborts, without exporting flight logs or RGB."""
from pathlib import Path
import argparse
import json
import hashlib

KEEP=("stationary","setup_clearance","preflight_wait","ground","takeoff","startup_surface",
      "initial_heading","initial_hover","registered","ascent_contact","spawn_check","stream_summary","finished","depth_summary")


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def summarize(root):
    report=[]
    for check in sorted(root.glob("sm[0-9][0-9]")):
        for folder in check.glob("CabinLake/*/*/*/smoke/*/attempt-*"):
            source=folder/"events.jsonl"
            ev=[json.loads(x) for x in source.read_bytes().splitlines()] if source.is_file() else []
            messages=[x for x in ev if x["event"]=="model"]
            if messages:
                raise ValueError("unexpected paid diagnostics")
            res=folder.parent/"result.json"
            status=json.loads(res.read_bytes()) if res.is_file() else {}
            settings=folder/"settings.json"
            cfg=json.loads(settings.read_bytes())["Vehicles"]["Drone_1"] if settings.exists() else {}
            report.append(dict(run=check.name,episode=int(folder.parent.name),stage="smoke",model_requests=0,
                   scored=status.get("scored"),position={k:cfg.get(k) for k in ("X","Y","Z","Yaw")},
                   evidence=digest(source) if source.is_file() else None,
                   result=digest(res) if res.is_file() else None,
                   summaries=[x for x in ev if x["event"] in KEEP],
                   final_event=ev[-1]["event"] if ev else None,spline_count=sum(x["event"]=="spline" for x in ev)))
    return report


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("root",type=Path)
    p.add_argument("out",type=Path)
    args=p.parse_args()
    result=summarize(args.root)
    args.out.write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding="utf8")
    print(len(result),args.out.stat().st_size,digest(args.out))
