"""Three workers share one durable spend ceiling. All amounts in 1e-7 CNY."""
from contextlib import closing
import hashlib
import json
from pathlib import Path
import sqlite3
import time

from navigation_core.perception.vlm import API

CAP = 100_000_000
# A live A4 request has four 512² views and at most one 2D map.
# Allow up to 22k uncached input tokens and 650 text tokens before admitting it.
RESERVE = 200_000
MODEL = "qwen3.8-omni-flash"


class NoFunds(RuntimeError):
    pass


def amount(u):
    n, m = u["prompt_tokens"], u["completion_tokens"]
    cached = (u.get("prompt_tokens_details") or {}).get("cached_tokens", 0)
    if (not all(type(v) is int for v in (n,m,cached)) or n <= 0 or m < 0 or
            not 0 <= cached <= n or n+m != u["total_tokens"]):
        raise ValueError("invalid usage")
    return 8*n-7*cached+27*m


def envelope(url, payload):
    if (url != API or payload["model"] != MODEL or payload.get("stream") is not False or
            not 0 < payload["max_tokens"] <= 650 or payload.get("reasoning_effort") != "none"):
        raise ValueError("unaudited model request")
    images, text = 0, 0
    for message in payload["messages"]:
        parts = message["content"]
        if isinstance(parts,str):
            text += len(parts.encode())
            continue
        for part in parts:
            if part["type"] == "text":
                text += len(part["text"].encode())
            elif part["type"] == "image_url" and part["image_url"]["url"].startswith("data:image/jpeg;base64,"):
                images += 1
            else:
                raise ValueError("unexpected model input")
    raw = json.dumps(payload, sort_keys=True,allow_nan=False).encode()
    if text > 10000 or not 1 <= images <= 5 or len(raw)>2_200_000:
        raise ValueError("oversize model input")
    return hashlib.sha256(raw).hexdigest()


class Wallet:
    def __init__(self, path):
        self.path = Path(path)
        with closing(self.connect()) as c:
            c.execute("""CREATE TABLE IF NOT EXISTS spend (
                id INTEGER PRIMARY KEY, job TEXT, attempt TEXT, n INTEGER, digest TEXT, began REAL,
                units INTEGER, status TEXT, prompt INTEGER, completion INTEGER, cached INTEGER,
                ended REAL, request_id TEXT, UNIQUE(job,attempt,n))""")

    def connect(self):
        return sqlite3.connect(str(self.path), timeout=10,isolation_level=None)

    def reserve(self, job, attempt, n, digest):
        with closing(self.connect()) as c:
            with c:
                c.execute("BEGIN IMMEDIATE")
                current = c.execute("SELECT coalesce(sum(units),0) FROM spend").fetchone()[0]
                if current+RESERVE > CAP:
                    raise NoFunds("API budget exhausted")
                return c.execute("""INSERT INTO spend (job,attempt,n,digest,began,units,status)
                    VALUES(?,?,?,?,?,?,'reserved')""",
                    (job,attempt,n,digest,time.time(),RESERVE)).lastrowid

    def finish(self, key, usage, request_id):
        value = amount(usage)
        cached = (usage.get("prompt_tokens_details") or {}).get("cached_tokens",0)
        with closing(self.connect()) as c:
            cur = c.execute("""UPDATE spend SET units=?,status='billed',prompt=?,completion=?,
                cached=?,ended=?,request_id=? WHERE id=? AND status='reserved'""",
                (value,usage["prompt_tokens"],usage["completion_tokens"],cached,time.time(),request_id,key))
            if cur.rowcount != 1:
                raise RuntimeError("duplicate bill")
        if value > RESERVE:
            raise NoFunds("request exceeded price envelope")
        return value/1e7

    def unknown(self, key):
        # Retain the entire reservation, including on transport failure.
        with closing(self.connect()) as c:
            c.execute("UPDATE spend SET status='unknown',ended=? WHERE id=? AND status='reserved'",
                      (time.time(),key))

    def status(self):
        with closing(self.connect()) as c:
            n,actual,total,pending,unknown = c.execute("""SELECT count(*),
                coalesce(sum(case when status='billed' then units else 0 end),0),
                coalesce(sum(units),0),coalesce(sum(status='reserved'),0),coalesce(sum(status='unknown'),0)
                FROM spend""").fetchone()
        return dict(requests=n, billed_cny=actual/1e7, charged_or_held_cny=total/1e7,
                    pending=pending, unknown=unknown, remaining_units=CAP-total)
