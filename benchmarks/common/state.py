"""Single host. SQLite owns claims, sealed receipts own completed results."""
import hashlib
import json
import sqlite3
import time
from contextlib import contextmanager
from pathlib import Path


def digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, allow_nan=False).encode()).hexdigest()


def publish(temp, path):
    """Keep the previous snapshot intact while a Windows reader holds it open."""
    for attempt in range(7):
        try:
            temp.replace(path)
            return
        except PermissionError as exc:
            if attempt == 6 or getattr(exc, "winerror", None) not in (5, 32, 33):
                raise
            time.sleep(0.02 * 2**attempt)


def save(path, value):
    path = Path(path)
    tmp = path.with_name(path.name + ".new")
    tmp.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf8")
    publish(tmp, path)


def read(path):
    return json.loads(Path(path).read_bytes())


def append(path, **data):
    with path.open("a", encoding="utf8") as f:
        f.write(json.dumps(dict(data, t=time.time()), ensure_ascii=False, allow_nan=False) + "\n")


def lines(path):
    if path.exists():
        with path.open(encoding="utf8") as f:
            for line in f:
                if line.endswith("\n"):
                    yield json.loads(line)


class Queue:
    def __init__(self, root):
        self.root = Path(root)
        self.root.mkdir(parents=True, exist_ok=True)
        self.db = sqlite3.connect(str(self.root / "state.db"), timeout=30, isolation_level=None)
        self.db.row_factory = sqlite3.Row
        self.db.executescript("""
          CREATE TABLE IF NOT EXISTS config (id INTEGER PRIMARY KEY, fingerprint TEXT, capacity INTEGER);
          CREATE TABLE IF NOT EXISTS jobs (
            id TEXT PRIMARY KEY, seq INTEGER UNIQUE, policy TEXT, episode TEXT, state TEXT,
            n INTEGER DEFAULT 0, slot INTEGER, began REAL, heartbeat REAL, ended REAL, folder TEXT,
            reason TEXT, success INTEGER, result TEXT, retry_after REAL DEFAULT 0);
          CREATE TABLE IF NOT EXISTS attempts (
            id TEXT, n INTEGER, slot INTEGER, concurrency INTEGER, began REAL, heartbeat REAL,
            ended REAL, duration REAL, folder TEXT UNIQUE, state TEXT, reason TEXT,
            PRIMARY KEY (id,n));
        """)

    @contextmanager
    def atomic(self):
        self.db.execute("BEGIN IMMEDIATE")
        try:
            yield
        except BaseException:
            self.db.rollback()
            raise
        self.db.commit()

    def init(self, config, resume=False):
        batch = config["jobs"]
        if not batch or len({j["id"] for j in batch}) != len(batch):
            raise ValueError("empty or duplicate job ids")
        with self.atomic():
            row = self.db.execute("select * from config").fetchone()
            manifest = self.root / "manifest.json"
            if row:
                if not resume or row["fingerprint"] != digest(config) or read(manifest) != config:
                    raise ValueError("resume requires identical manifest, code and protocol")
                return row["capacity"]
            if manifest.exists() and read(manifest) != config:
                raise ValueError("output folder already in use")
            save(manifest, config)
            self.db.execute("insert into config values (1,?,NULL)", (digest(config),))
            self.db.executemany("insert into jobs(id,seq,policy,episode,state) values(?,?,?,?,'PENDING')",
                                [(j["id"], i, j["policy"], j["episode"]) for i,j in enumerate(batch)])

    def claim(self, slot, concurrency, limit):
        now = time.time()
        with self.atomic():
            row = self.db.execute("""select * from jobs where state in ('PENDING','RETRYING')
                 and seq < ? and retry_after<=? order by seq limit 1""", (limit,now)).fetchone()
            if not row:
                return None
            job = dict(row)
            n = job["n"] + 1
            folder = "raw/%s/try-%02d" % (job["id"], n)
            job.update(n=n, folder=folder, slot=slot, state="RUNNING", began=now,
                       heartbeat=now, ended=None, reason=None)
            self.db.execute("""update jobs set state='RUNNING',n=:n,slot=:slot,folder=:folder,
               began=:began,heartbeat=:heartbeat,ended=NULL,reason=NULL where id=:id""", job)
            self.db.execute("insert into attempts(id,n,slot,concurrency,began,heartbeat,folder,state) "
                            "values(:id,:n,:slot,:capacity,:began,:heartbeat,:folder,'RUNNING')",
                            dict(job,capacity=concurrency))
            return job

    def beat(self, job):
        where = " where id=? and n=? and state='RUNNING'"
        args = (time.time(),job["id"],job["n"])
        with self.atomic():
            for table in ("jobs", "attempts"):
                if not self.db.execute("update "+table+" set heartbeat=?"+where,args).rowcount:
                    raise RuntimeError("lost claim")

    def finish(self, job, result=None, error=None, retryable=True, delay=0):
        if (result is None) == (error is None):
            raise ValueError("provide exactly one outcome")
        now = time.time()
        success = None
        if result is not None:
            state = outcome = "COMPLETED"
            reason = result["reason"]
            success = int(result["sr"])
        else:
            outcome = "INFRA_ERROR" if retryable else "BLOCKED"
            state = "RETRYING" if retryable and job["n"] < 3 else outcome
            reason = error
        where = " where id=? and n=? and state='RUNNING'"
        key = (job["id"],job["n"])
        with self.atomic():
            changed = self.db.execute("""update jobs set state=?,ended=?,reason=?,success=?,result=?,
              retry_after=?""" + where,(state,now,reason,success,json.dumps(result),now+delay,*key))
            if not changed.rowcount:
                raise RuntimeError("stale completion")
            self.db.execute("update attempts set state=?,ended=?,duration=?-began,reason=?"+where,
                            (outcome,now,now,reason,*key))
        return state

    def jobs(self):
        return [dict(r) for r in self.db.execute("select * from jobs order by seq")]

    def attempts(self):
        return [dict(r) for r in self.db.execute("select * from attempts order by began")]

    def close(self):
        self.db.close()
