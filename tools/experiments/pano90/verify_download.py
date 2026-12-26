"""Compare the entire remote artifact catalog to the extracted, sealed Windows copies."""
from pathlib import Path
import sys
import json
import hashlib
import csv


def digest(file):
    h=hashlib.sha256()
    with file.open("rb") as f:
        for block in iter(lambda:f.read(1024*1024),b""):
            h.update(block)
    return h.hexdigest()


def verify(root, supplement=False):
    catalog=json.loads((root/"remote-files.json").read_bytes())
    with (root/"trials.csv").open(encoding="utf-8-sig", newline="") as f:
        rows=list(csv.DictReader(f))
    ids={(r["policy"],r["episode_id"]) for r in rows}
    expected = {str(i) for i in range(51)}
    if supplement:
        history = Path(__file__).resolve().parents[3]/"docs/uav-on/cabinlake/episodes.csv"
        with history.open(encoding="utf-8-sig",newline="") as f:
            old = list(csv.DictReader(f))
        for p in "AD":
            previous = [r["episode_id"] for r in old if r["group"]==p+"4"]
            if p=="A":
                seen = set(previous)
            if len(previous)!=20 or len(seen)!=20 or seen!=set(previous) or not seen<=expected:
                raise RuntimeError("invalid history")
        expected -= seen
    if len(rows)!=2*len(expected) or ids!={(p,i) for p in "AD" for i in expected}:
        raise RuntimeError(f"expected {len(expected)} unique paired trials")
    mode = "official4" if supplement else "panoramic90"
    if json.loads((root/"manifest.json").read_bytes())["mode"]!=mode:
        raise RuntimeError("wrong observation protocol")
    if any(r["folder"]+"/seal.json" not in catalog for r in rows):
        raise RuntimeError("missing trial seal")
    size=0
    mismatches=[]
    for name, h in catalog.items():
        path=root/name
        if not path.is_file() or digest(path)!=h:
            mismatches.append(name)
        else:
            size+=path.stat().st_size
    report=dict(remote_files=len(catalog),verified_bytes=size,failed=mismatches,
                rows=len(rows),catalog_sha256=digest(root/"remote-files.json"))
    (root.parent/"download-verification.json").write_text(json.dumps(report,indent=2),encoding="utf8")
    print(json.dumps(report)[:800])
    if mismatches:
        raise ValueError("incomplete transfer")


if __name__=="__main__":
    verify(Path(sys.argv[1]), "--supplement" in sys.argv[2:])
