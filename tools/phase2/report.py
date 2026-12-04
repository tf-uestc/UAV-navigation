"""Compile fixed-view experiment receipts without changing original responses."""
import argparse
import csv
import json
from pathlib import Path


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("root",type=Path)
    root=parser.parse_args().root
    rows=[]
    for label,side in (("a",1),("b",-1),("holdout",-1),("absent",1)):
        data=root/("set-"+label)
        evidence=json.loads((data/"visibility-audit.json").read_text())
        max_start=max((v for frame in evidence["frames"]["start"] for v in frame.values()),default=0)
        assert max_start==0
        folder=data/"start"
        choices=json.loads((folder/"choices.json").read_text())
        by_id={c["id"]:c for c in choices}
        for name,record in [("geometry",{})]+[(p.stem,json.loads(p.read_text())) for p in sorted(folder.glob("rank-*.json"))]:
            mode=record.get("mode","geometry")
            parsed=record.get("parsed",{})
            chosen=choices[0]["id"] if mode=="geometry" else parsed.get("site")
            visible=parsed.get("visible_target")
            ok=chosen in by_id and side*by_id[chosen]["bearing"]>0
            rows.append(dict(layout=label,mode=mode,site=chosen,landmark_side_correct=int(ok),
                             false_visibility=int(visible is True),valid=int(chosen in by_id),
                             object_present=int(label!="absent"),start_target_pixels=max_start,
                             latency_s=record.get("seconds",0),tokens=record.get("usage",{}).get("total_tokens",0),
                             failure=record.get("failure","")))
    with (root/"comparison.csv").open("w",newline="") as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print("mode: valid / correct landmark side / false-visible / observations")
    for mode in sorted({row["mode"] for row in rows}):
        sel=[r for r in rows if r["mode"]==mode]
        print(mode,*[sum(r[k] for r in sel) for k in ("valid","landmark_side_correct","false_visibility")],len(sel))


if __name__=="__main__":
    main()
