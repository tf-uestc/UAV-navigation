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


def verify(root):
    catalog=json.loads((root/"remote-files.json").read_bytes())
    with (root/"trials.csv").open(encoding="utf-8-sig", newline="") as f:
        rows=list(csv.DictReader(f))
    ids={(r["policy"],r["episode_id"]) for r in rows}
    if len(rows)!=102 or ids!={(p,str(i)) for p in "AD" for i in range(51)}:
        raise RuntimeError("expected 51 unique paired trials")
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
    verify(Path(sys.argv[1]))
