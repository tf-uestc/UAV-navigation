"""Copy only explicitly chosen, sealed, single-view JPGs for a local casebook."""
import argparse
import json
import re
from pathlib import Path
import tarfile

if __package__:
    from .evidence import sha,file_hash,read,safe,push,sealed
else:
    from evidence import sha,file_hash,read,safe,push,sealed

PATTERN=re.compile(r"((?:A4|P1|P3|B1|B9|F1|F3|L1|L3)-[0-9]{2})/([0-9]{3})/([0-3])")
SIZE=1024**2


def inspect(root,request,directory,checks):
    match=PATTERN.fullmatch(request)
    if not match:
        raise ValueError("bad case identifier")
    key,step,n=match.groups()
    a,=directory.glob("CabinLake/*/*/*/mission/*/attempt-*")
    view=a/("step-"+step)/"views.json"
    if root.resolve() not in directory.resolve().parents or directory.resolve() not in view.resolve().parents:
        raise ValueError("path")
    if file_hash(view)!=checks.get(view.relative_to(directory).as_posix()):
        raise ValueError("step evidence mismatch")
    image=view.with_name("view"+n+".jpg")
    stamp=read(view)["frames"][int(n)]["stamp"]
    return dict(id=key,step="step-"+step,view=int(n),stamp=stamp,views_hash=file_hash(view),
                file=key+"-"+step+"-v"+n+".jpg"),image


def require_jpeg(data):
    if not 400<=len(data)<=SIZE or data[:3]!=b"\xff\xd8\xff" or data[-2:]!=b"\xff\xd9":
        raise ValueError("invalid benchmark JPEG")


def pack(root,out,items):
    if not 1<=len(set(items))==len(items)<=12:
        raise ValueError("small unique sets only")
    completed={key:(root/safe(rel),meta["evidence"]) for key,rel,meta in sealed(root)}
    sample={}
    with tarfile.open(out,"x:xz",preset=1) as tar:
        for req in items:
            k=req.split("/")[0]
            d,digest=completed[k]
            c=d/"checksums.json"
            if file_hash(c)!=digest:
                raise ValueError("unsealed")
            record,p=inspect(root,req,d,read(c))
            if p.is_symlink() or p.stat().st_size>SIZE or d.resolve() not in p.resolve().parents:
                raise ValueError("invalid path")
            data=p.read_bytes()
            require_jpeg(data)
            push(tar,record["file"],data)
            sample[req]=dict(record,sha256=sha(data),size=len(data))
        push(tar,"cases.json",json.dumps(sample,sort_keys=True).encode())
    print(len(sample),out.stat().st_size,file_hash(out))


def check(root,out,digest):
    if file_hash(out)!=digest or out.stat().st_size>14*SIZE:
        raise ValueError("case checksum")
    dest=root.parent/"cases"/"frames"
    dest.mkdir(exist_ok=True,parents=True)
    def write(p,d):
        if not p.exists():
            p.write_bytes(d)
        if file_hash(p)!=sha(d):
            raise ValueError("conflicting case")
    with tarfile.open(out,"r:xz") as tar:
        records=tar.getmembers()
        if not 2<=len(records)<=13 or not all(x.isfile() and 0<x.size<=SIZE for x in records):
            raise ValueError("unexpected case size")
        raw=tar.extractfile("cases.json").read()
        samples=json.loads(raw)
        if len(samples)+1!=len(records) or {v["file"] for v in samples.values()}|{"cases.json"}!=set(tar.getnames()):
            raise ValueError("bad case index")
        for key,meta in samples.items():
            if not PATTERN.fullmatch(key):
                raise ValueError("invalid sample")
            folder,=(root/"raw"/key.split("/")[0]).glob("try-*/checksums.json")
            template,_=inspect(root,key,folder.parent,read(folder))
            data=tar.extractfile(template["file"]).read()
            if dict(template,sha256=sha(data),size=len(data))!=meta:
                raise ValueError("case content")
            require_jpeg(data)
            write(dest/template["file"],data)
        write(dest/(out.name.split(".")[0]+".json"),raw)
        print("checked",len(samples),sum(r["size"] for r in samples.values()))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("task",choices=("pack","check"))
    p.add_argument("root",type=Path)
    p.add_argument("archive",type=Path)
    p.add_argument("ids",nargs="+")
    a=p.parse_args()
    if a.task=="pack":
        pack(a.root,a.archive,a.ids)
    else:
        check(a.root,a.archive,a.ids[0])
