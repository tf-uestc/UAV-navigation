"""Recover a rejected SITL registration while the sealed scheduler is stopped.

Only the queue state of a never-scored job may change. The original controller,
3 degree check, simulation, pose and every earlier attempt remain immutable.
"""
import argparse
from contextlib import closing
import hashlib
import json
import math
from pathlib import Path
import sqlite3

from benchmarks.common.scheduler import exclusive
from benchmarks.common.state import Queue, append, digest, lines, read
from benchmarks.uav_on.continuous import revision
from tools.experiments.continuous import full
from tools.experiments.ego_phase4 import cohort

REJECT = "adapters.airsim.geometry.Reject: SITL heading disagrees with start, check magnetic settings"
SHA = hashlib.sha256(Path(__file__).read_bytes().replace(b"\r\n", b"\n")).hexdigest()
SCORED = {"registered","spawn_check","model","survey","decision","plan","spline","finished"}


def evidence(root, job, attempts):
    """Validate every attempt and recompute the rejected yaw from measured poses."""
    key = job["id"]
    if (key not in {x["id"] for x in cohort.jobs()} or job["state"] != "INFRA_ERROR"
            or job["reason"] != REJECT or job["n"] != len(attempts) or len(attempts) < 3
            or job["success"] is not None or json.loads(job["result"] or "null") is not None):
        raise ValueError("not an unscored heading rejection")
    residual = None
    for n, row in enumerate(attempts, 1):
        folder = "raw/%s/try-%02d" % (key, n)
        path = root/folder
        if (row["id"] != key or row["n"] != n or row["state"] != "INFRA_ERROR" or
                row["folder"] != folder or not path.is_dir() or path.resolve() != path or
                (n == len(attempts) and (row["reason"] != REJECT or job["folder"] != folder))):
            raise ValueError("attempt identity mismatch")
        for pattern in ("trajectory.jsonl", "result.json", "cloud-*.json", "verify-*.json",
                        "decision.json", "checksums.json"):
            if any(path.rglob(pattern)):
                raise ValueError("existing flight evidence")
        events = [e for p in path.rglob("events.jsonl") for e in lines(p)]
        if any(e["event"] in SCORED for e in events):
            raise ValueError("registration or scored activity already present")
        if row["reason"] != REJECT:
            continue
        record, = [e for e in events if e["event"]=="heading_gate"]
        residual = math.degrees(math.remainder(record["prescribed_enu"]-record["measured_enu"], 2*math.pi))
        if (record["alignment"] != "sitl_enu" or not math.isfinite(residual) or abs(residual) <= 3 or
                not math.isclose(record["residual_deg"], residual, abs_tol=1e-4)):
            raise ValueError("no reproducible heading gate rejection")
    return residual


def inspect(root, key):
    with closing(sqlite3.connect((root/"state.db").as_uri()+"?mode=ro", uri=True)) as db:
        db.row_factory = sqlite3.Row
        job, = db.execute("select * from jobs where id=?", (key,))
        attempts = list(db.execute("select * from attempts where id=? order by n", (key,)))
        deviation = evidence(root, job, attempts)
    with closing(sqlite3.connect((root/"wallet.db").as_uri()+"?mode=ro", uri=True)) as db:
        if db.execute("select 1 from spend where id>? and job=?",(cohort.PRIOR["calls"],key)).fetchone():
            raise ValueError("billed job")
    if any(r["id"] == key for r in read(root/"scores.json")):
        raise ValueError("sealed score")
    return deviation,job["n"]


def recover(root, key):
    with exclusive(root):
        cfg = read(root/"manifest.json")
        if cfg["phases"] != [72] or cfg["revision"] != revision() or cfg["jobs"] != cohort.jobs():
            raise ValueError("changed schedule, phase or code")
        cohort.check_carry(root/"wallet.db")
        status = full.Wallet(root/"wallet.db").status()
        if status["pending"] or status["unknown"] or status["remaining_units"] < full.RESERVE:
            raise ValueError("unsettled wallet or insufficient remaining budget")
        residual, n = inspect(root, key)
        q = Queue(root)
        try:
            with q.atomic():
                if q.db.execute("select fingerprint from config").fetchone()[0] != digest(cfg):
                    raise ValueError("job configuration mismatch")
                if any(x["state"]=="RUNNING" for x in q.jobs()):
                    raise ValueError("active job")
                changed = q.db.execute("""update jobs set state='RETRYING',retry_after=0
                    where id=? and n=? and state='INFRA_ERROR' and success is null and reason=?""",
                    (key, n, REJECT)).rowcount
                if changed != 1:
                    raise ValueError("stale invalid registration")
            append(root/"events.jsonl",event="heading_recovery",job=key,n=n,residual_deg=residual,
                   recovery_sha256=SHA,prior=REJECT)
        finally:
            q.close()


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root",type=Path)
    p.add_argument("job",choices=[j["id"] for j in cohort.jobs()])
    p.add_argument("--recover",action="store_true",help="Requeue one unscored job during downtime")
    args = p.parse_args()
    base = args.root.resolve()
    print("rejected registration",args.job,inspect(base,args.job),SHA)
    if args.recover:
        recover(base,args.job)
        print("registration requeued",args.job)
