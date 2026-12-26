"""Pack only immutable, finished task folders and fresh scheduler records for SSH transfer."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import sqlite3
import tarfile
import time


def hashfile(path):
    h=sha256()
    with path.open("rb") as f:
        for b in iter(lambda:f.read(2**20),b""):
            h.update(b)
    return h.hexdigest()


def snapshot(base, have, final=False, supplement=False):
    root=base/"exp"
    db=sqlite3.connect("file:"+str(root/"state.db")+"?mode=ro",uri=True)
    rows=db.execute("select id,state,folder from jobs order by seq").fetchall()
    ready=[key for key,s,_ in rows if s in ("COMPLETED","BLOCKED","INFRA_ERROR")]
    done=[key for key,s,_ in rows if s=="COMPLETED"]
    target = 62 if supplement else 102
    mode = "official4" if supplement else "panoramic90"
    if json.loads((root/"manifest.json").read_bytes())["mode"] != mode:
        raise ValueError("wrong observation protocol")
    if final and (len(rows)!=target or len(done)!=target):
        raise ValueError("incomplete official experiment")
    selected=[key for key in ready if key not in have]
    if not final:
        selected=selected[:10]
    dest=base/"exchange"
    dest.mkdir(exist_ok=True)
    with sqlite3.connect(str(dest/"state.db")) as dst:
        db.backup(dst)
    db.close()
    archive=dest/"snapshot.tar"
    allfiles={}
    with tarfile.open(str(archive),"w") as tf:
        def add(path, rel):
            if path.is_symlink():
                raise ValueError("unexpected link")
            tf.add(str(path),arcname=rel,recursive=False)
        for p in root.iterdir():
            if p.is_file() and (p.suffix in (".csv",".json",".jsonl") or (final and p.name=="controller.lock")):
                add(p,p.name)
        add(dest/"state.db","state.db")
        for key in selected:
            tf.add(str(root/"raw"/key),arcname="raw/"+key)
        if final:
            for sub in root.glob("worker-*"):
                tf.add(str(sub),arcname=sub.name)
            # Only the worker directories recorded by this run. Do not follow symlinks.
            for line in (root/"events.jsonl").read_text(encoding="utf8").splitlines():
                e=json.loads(line)
                if e.get("event")!="engine":
                    continue
                home=Path(e["home"])
                if home.parent!=Path("/tmp") or not home.name.startswith("uavon-slot") or home.is_symlink():
                    raise ValueError("invalid engine directory")
                for p in home.rglob("*"):
                    if (p.is_file() and (p.suffix==".log" or p.name=="settings.json")
                            and home in p.resolve().parents):
                        add(p,"logs/"+home.name+"/"+p.relative_to(home).as_posix())
            for p in base.glob("*.log"):
                add(p,"logs/"+p.name)
            # Root dashboard and SQLite snapshot arrive in the same authenticated package.
            for p in sorted(root.rglob("*")):
                if p.is_file() and p.name!="state.db" and p.suffix not in (".tmp",".new",".db-journal"):
                    allfiles[p.relative_to(root).as_posix()]=hashfile(p)
            (dest/"remote-files.json").write_text(json.dumps(allfiles,indent=1))
            add(dest/"remote-files.json","remote-files.json")
    info=dict(sha256=hashfile(archive),size=archive.stat().st_size,selected=selected,
              completed=len(done),backlog=len(ready)-len(selected)-len(set(ready)&set(have)),time=time.time())
    print(json.dumps(info),flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--have",nargs="*",default=[])
    p.add_argument("--final",action="store_true")
    p.add_argument("--supplement",action="store_true")
    args=p.parse_args()
    snapshot(Path.cwd(),set(args.have),args.final,args.supplement)
