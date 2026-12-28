"""Local receipts, immutable files and shared charging conventions."""
import csv
import hashlib
import json
import os
import time
from pathlib import Path

MODEL = "qwen3.8-omni-flash"
ARMS = ("P1", "P2", "P3")
FIELDS = ("id", "x", "y", "bearing", "path_m", "gain")


def digest(value):
    return hashlib.sha256(value if isinstance(value, bytes) else
                          json.dumps(value, sort_keys=True, allow_nan=False).encode()).hexdigest()


def read(p):
    return json.loads(p.read_bytes())


def save(p, data, immutable=False):
    p.parent.mkdir(parents=True, exist_ok=True)
    raw = (json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False)+"\n").encode()
    if immutable and p.exists():
        if p.read_bytes() != raw:
            raise ValueError("immutable file mismatch: "+p.name)
        return
    tmp = p.with_name(p.name+"."+str(os.getpid())+".tmp")
    tmp.write_bytes(raw)
    # Windows may temporarily lock a file being inspected by a reader.
    # Retry only the atomic rename. A persistence error must never resend an API call.
    for delay in (.03, .08, .15, .25, .5, 1., 2., 3., None):
        try:
            os.replace(tmp, p)
            break
        except PermissionError:
            if delay is None:
                raise
            time.sleep(delay)


def table(p, rows):
    p.parent.mkdir(parents=True, exist_ok=True)
    with p.open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


def csv_rows(p, group="A4"):
    with p.open(encoding="utf-8-sig", newline="") as f:
        return [r for r in csv.DictReader(f) if r.get("group", group) == group]


def state(r):
    return "%02d-%03d" % (int(r["episode"]), int(r["step"].split("-")[1]))


def paths(old):
    return {int(r["episode"]): (old/r["folder"]).resolve() for r in csv_rows(old/"baseline/index.csv")}


def folder(index, label):
    episode, step = label.split("-")
    return index[int(episode)]/("step-"+step)


def units(u):
    # 1 unit = 1e-7 CNY. Beijing, text output. Ignore potential free tier.
    i, o, c = u["prompt_tokens"], u["completion_tokens"], (u.get("prompt_tokens_details") or {}).get("cached_tokens", 0)
    if (not all(type(x) is int for x in (i, o, c)) or not 0 <= c <= i or i <= 0 or o < 0
            or i+o != u["total_tokens"]):
        raise ValueError("incomplete token receipt")
    return 8*i-7*c+27*o
