"""Export only bit-packed horizontal observation masks, compute area on Windows."""
import argparse
import base64
import hashlib
import io
import json
import lzma
import math
from pathlib import Path
import sqlite3

import numpy as np


def pack(f,near=False):
    raw = f.read_bytes()
    with np.load(io.BytesIO(raw), allow_pickle=False) as grid:
        z=grid["seen"].astype(bool)
        if z.ndim!=2 or z.shape[0]!=z.shape[1] or z.size>10**7:
            raise ValueError("unknown grid")
        data=dict(size=z.shape[0],res=float(grid["resolution"]),origin=grid["origin"].tolist(),
                    bits=base64.b64encode(np.packbits(z).tobytes()).decode(),
                    source=hashlib.sha256(raw).hexdigest(), observed=int(z.sum()))
        if near:
            if z.shape!=(201,201) or data["res"]!=.5:
                raise ValueError("unexpected upper grid")
            for name in ("wall","known"):
                whole=grid[name]
                if whole.shape!=z.shape or not np.isin(whole,[0,1]).all():
                    raise ValueError("invalid local map")
                cropped=whole[88:113,88:113].astype(bool)
                data["local_"+name]=base64.b64encode(np.packbits(cropped).tobytes()).decode()
                data["total_"+name]=int(whole.sum())
        return data


def compute(records):
    """Use the same world raster and rounding as benchmarks.replay.diagnostics.grid_stats."""
    cells=set()
    res=None
    rows={}
    for label,record in sorted(records.items()):
        n=record["size"]
        if not 0<n<=3162 or res is not None and res!=record["res"]:
            raise ValueError("inconsistent grid")
        res=record["res"]
        if not math.isfinite(res) or res<=0:
            raise ValueError("invalid resolution")
        src=base64.b64decode(record["bits"],validate=True)
        if len(src)!=(n*n+7)//8:
            raise ValueError("short mask")
        seen=np.unpackbits(np.frombuffer(src,dtype=np.uint8),count=n*n).reshape(n,n)
        y,x=np.where(seen)
        if len(x)!=record["observed"]:
            raise ValueError("corrupted mask")
        ox,oy=record["origin"][:2]
        xx=np.rint(ox/res+x-n//2).astype(np.int64)
        yy=np.rint(oy/res-y+n//2).astype(np.int64)
        before=len(cells)
        cells.update(zip(xx.tolist(),yy.tolist()))
        rows[label]=dict(seen_m2=len(x)*res**2,added_m2=(len(cells)-before)*res**2,
                         total_m2=len(cells)*res**2)
    return rows


def export(root,out,near=False):
    temp=out.with_name(out.name+".new")
    db=sqlite3.connect((root/"state.db").resolve().as_uri()+"?mode=ro",uri=True)
    try:
        rows=list(db.execute("select id,folder from jobs where state='COMPLETED' order by seq"))
    finally:
        db.close()
    count=0
    with lzma.open(temp,"wt",encoding="utf8",preset=3) as log:
        for key,rel in rows:
            directory,=(root/rel).glob("CabinLake/*/*/*/mission/*/attempt-*")
            records={f.parent.name:pack(f,near) for f in directory.glob("step-*/navigation-grid.npz")}
            count+=len(records)
            print(json.dumps(dict(id=key,masks=records),separators=(",",":")),file=log)
    temp.replace(out)
    print(len(rows),count,out.stat().st_size,hashlib.sha256(out.read_bytes()).hexdigest())


def load(out):
    records={}
    with lzma.open(out, "rt", encoding="utf8") as f:
        for line in f:
            row=json.loads(line)
            if row["id"] in records:
                raise ValueError("duplicate trial")
            records[row["id"]]=compute(row["masks"])
    return records


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("root",type=Path)
    p.add_argument("out",type=Path)
    p.add_argument("--near",action="store_true",help="Also retain two 25 by 25 local bitmaps per phase 3 view")
    a=p.parse_args()
    export(a.root,a.out,a.near)
