"""Low-traffic, incremental transfer of sealed trial receipts and raw traces.

Only immutable data enter part files. Images, depth, ROS logs, firmware logs and
model credentials do not enter these archives. Use a separate, consistent
database snapshot for recovery after the controller has stopped.
"""
import argparse
from contextlib import closing
import hashlib
import io
import json
from pathlib import Path, PurePosixPath
import re
import sqlite3
import tarfile
import tempfile


JOB = re.compile(r"(?:A4|P1|P3|B1|B9|F1|F3|L1|L3)-[0-9]{2}")
SECRET = re.compile(rb"-----BEGIN [A-Z ]*PRIVATE KEY-----|(?:sk-|st-)[A-Za-z0-9_.:-]{24,}|Bearer [A-Za-z0-9_-]{10,}")
PART = re.compile(r"part-[0-9]{3}\.tar\.xz")


def sha(b):
    return hashlib.sha256(b).hexdigest()


def file_hash(path):
    h = hashlib.sha256()
    with path.open("rb") as f:
        for part in iter(lambda: f.read(1024**2), b""):
            h.update(part)
    return h.hexdigest()


def read(path):
    return json.loads(path.read_bytes())


def safe(s):
    if (not isinstance(s, str) or not re.fullmatch(r"[a-zA-Z0-9_./-]{1,300}", s)
            or any(p in ("", ".", "..") or p.endswith(".") for p in s.split("/"))
            or PurePosixPath(s).is_absolute()):
        raise ValueError("unsafe archive name")
    return s


def push(tar, name, data):
    info = tarfile.TarInfo(safe(name))
    if not data or len(data) > 64 * 1024**2 or SECRET.search(data):
        raise ValueError("refusing empty, oversized or sensitive source: "+name)
    info.size = len(data)
    info.mode = 0o600
    tar.addfile(info, io.BytesIO(data))


def atomic(path, obj):
    tmp = path.with_suffix(".new")
    tmp.write_text(json.dumps(obj, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf-8")
    tmp.replace(path)


def sqlite_view(path):
    return sqlite3.connect(path.resolve().as_uri()+"?mode=ro", uri=True, timeout=15)


def sealed(root):
    with closing(sqlite_view(root/"state.db")) as db:
        return [(key,folder,json.loads(row)) for key,folder,row in db.execute(
            "SELECT id,folder,result FROM jobs WHERE state='COMPLETED' ORDER BY seq")]


def sources(root, job):
    key, folder, row = job
    if not JOB.fullmatch(key) or not re.fullmatch(r"raw/"+key+r"/try-\d{2,3}",folder) or row["id"] != key:
        raise ValueError("unexpected job")
    d = root/folder
    receipts = (d/"checksums.json").read_bytes()
    if sha(receipts) != row["evidence"]:
        raise ValueError("unsealed job "+key)
    yield folder+"/checksums.json", receipts
    yield folder+"/job.json", (d/"job.json").read_bytes()
    checked = json.loads(receipts)
    if not {"trajectory.jsonl", "result.json", "events.jsonl", "manifest.json", "ports.json"} <= {
            PurePosixPath(k).name for k in checked}:
        raise ValueError("incomplete evidence "+key)
    for name, match in sorted(checked.items()):
        f = d/safe(name)
        if (d.resolve() not in f.resolve().parents or f.suffix not in (".json",".jsonl")
                or f.is_symlink() or not name.startswith("CabinLake/ego-px4_sitl/")):
            raise ValueError("unexpected source")
        b = f.read_bytes()
        if sha(b) != match:
            raise ValueError("receipt changed "+key)
        yield folder+"/"+name, b


def description(path):
    return dict(file=path.name, size=path.stat().st_size, sha256=file_hash(path))


def assemble(root, out, batch, flush):
    out.mkdir(exist_ok=True, parents=True)
    index = out/"parts.json"
    parts = read(index) if index.exists() else []
    rows = sealed(root)
    expected = {k:r["evidence"] for k,_,r in rows}
    done = set()
    for p in parts:
        if not PART.fullmatch(p["file"]) or (out/p["file"]).stat().st_size != p["size"]:
            raise ValueError("existing part missing")
        for key, value in p["jobs"].items():
            if key in done or expected.get(key) != value:
                raise ValueError("changed or duplicated completion")
            done.add(key)
    pending = [row for row in rows if row[0] not in done]
    created = 0
    while len(pending) >= batch or (pending and flush):
        items, pending = pending[:batch], pending[batch:]
        dest = out/("part-%03d.tar.xz"%(1+len(parts)))
        temp = dest.with_suffix(".new")
        with tarfile.open(temp, "w:xz", preset=3) as tar:
            for item in items:
                for name, b in sources(root, item):
                    push(tar, name, b)
        temp.replace(dest)
        parts.append(dict(description(dest),jobs={i[0]:i[2]["evidence"] for i in items}))
        atomic(index, parts)
        created += 1
    print(json.dumps(dict(sealed=len(rows), pending=len(pending), parts=len(parts), created=created,
                          bytes=sum(r["size"] for r in parts), index_sha256=file_hash(index) if parts else None)))


def snapshot(root, out):
    """Caller must stop dispatch and wait for every active worker."""
    import fcntl
    with (root/"controller.lock").open("rb") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        with closing(sqlite_view(root/"state.db")) as c:
            if c.execute("select count(*) from jobs where state='RUNNING'").fetchone()[0]:
                raise ValueError("active job")
        assemble(root, out, 12, True)
        dest = out/"checkpoint.tar.xz"
        tmp = dest.with_suffix(".new")
        with tempfile.TemporaryDirectory(dir=out) as td, tarfile.open(tmp, "w:xz", preset=3) as tar:
            for filename in ("state.db", "wallet.db"):
                dump = Path(td)/filename
                with closing(sqlite_view(root/filename)) as src, closing(sqlite3.connect(str(dump))) as dst:
                    src.backup(dst)
                    if dst.execute("pragma integrity_check").fetchone() != ("ok",):
                        raise ValueError("damaged database")
                push(tar, filename, dump.read_bytes())
            for name in ("manifest.json", "progress.json", "scores.json", "winner.json", "events.jsonl", "samples.jsonl"):
                path = root/name
                if path.exists():
                    push(tar, name, path.read_bytes())
            # Include billable receipts from interrupted attempts without system logs.
            with closing(sqlite_view(root/"state.db")) as db:
                for folder, in db.execute("select folder from attempts where state!='COMPLETED'"):
                    d = root/safe(folder)
                    for a in d.glob("CabinLake/*/*/*/mission/*/attempt-*"):
                        for p in [a/"events.jsonl", a/"interrupted.json", a/"trajectory.jsonl",
                                  *a.glob("step-*/*.json")]:
                            if p.exists() and p.stat().st_size:
                                push(tar, p.relative_to(root).as_posix(), p.read_bytes())
        tmp.replace(dest)
        info = description(dest)
        atomic(out/"checkpoint.json", info)
        print(json.dumps(info))


def unpack(path, dest, meta, replace=False):
    if description(path) != {k:meta[k] for k in ("file","size","sha256")}:
        raise ValueError("transport digest mismatch")
    seen = set()
    with tarfile.open(path, "r:xz") as tar:
        for entry in tar:
            name = safe(entry.name)
            if name in seen or not entry.isfile() or entry.size>64*1024**2:
                raise ValueError("unsafe or repeated tar entry")
            seen.add(name)
            target = dest/name
            if dest.resolve() not in target.resolve().parents or target.is_symlink():
                raise ValueError("path escape")
            data = tar.extractfile(entry).read()
            if len(data) != entry.size:
                raise ValueError("short read")
            if target.exists() and not replace:
                if file_hash(target) != sha(data):
                    raise ValueError("refusing to replace trial data")
                continue
            target.parent.mkdir(parents=True, exist_ok=True)
            tmp = target.with_name(target.name+".tmp")
            tmp.write_bytes(data)
            tmp.replace(target)
    if "jobs" in meta:
        check = {n.split("/")[1]:file_hash(dest/n) for n in seen if n.endswith("/checksums.json")}
        if check != meta["jobs"]:
            raise ValueError("part job digest mismatch")
    return len(seen)


def restore(out, dest, final):
    index = out/"parts.json"
    parts = read(index) if index.is_file() else []
    jobs, files = {}, 0
    for part in parts:
        if not PART.fullmatch(part["file"]) or set(jobs).intersection(part["jobs"]):
            raise ValueError("unrecognized part or duplicate job")
        files += unpack(out/part["file"],dest,part)
        jobs.update(part["jobs"])
    if final:
        files += unpack(out/"checkpoint.tar.xz",dest,read(out/"checkpoint.json"),replace=True)
        for name in ("state.db","wallet.db"):
            with closing(sqlite_view(dest/name)) as db:
                if db.execute("pragma integrity_check").fetchone()!=("ok",):
                    raise ValueError("unreadable ledger")
        rows=sealed(dest)
        if jobs!={key:x["evidence"] for key,_,x in rows}:
            raise ValueError("missing result")
        for job in rows:
            for _ in sources(dest,job):
                pass
    print(json.dumps(dict(files=files,jobs=len(jobs),parts=len(parts),checkpoint=final)))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("action", choices=("bundle","checkpoint","unpack","verify"))
    p.add_argument("root", type=Path)
    p.add_argument("out", type=Path)
    p.add_argument("--batch",type=int,default=12)
    p.add_argument("--flush",action="store_true")
    a=p.parse_args()
    if not 1<=a.batch<=51:
        p.error("batch outside range")
    if a.action=="bundle":
        assemble(a.root, a.out, a.batch, a.flush)
    elif a.action=="checkpoint":
        snapshot(a.root, a.out)
    else:
        restore(a.out,a.root,a.action=="verify")


if __name__=="__main__":
    main()
