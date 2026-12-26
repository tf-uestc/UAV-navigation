"""Commit a task at most once, even on interruption between export and SQL commit."""
import csv
import hashlib
import json
from .state import publish, read, save


def checksum(path):
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1048576), b""):
            h.update(chunk)
    return h.hexdigest()


def seal(folder, task, result):
    # console and runtime metadata may still change as the process exits.
    save(folder/"result.json", result)
    files = {p.relative_to(folder).as_posix(): checksum(p)
             for p in sorted(folder.rglob("*")) if p.is_file() and p.name not in ("console.log","seal.json")}
    save(folder/"seal.json", dict(id=task["id"], attempt=task["n"], sha256=files))


def verified(folder, task):
    doc = read(folder/"seal.json")
    if doc["id"] != task["id"] or doc["attempt"] != task["n"] or "result.json" not in doc["sha256"]:
        raise ValueError("wrong seal")
    for name, h in doc["sha256"].items():
        if checksum(folder/name) != h:
            raise ValueError("damaged output "+name)
    return read(folder/"result.json")


def recover(q):
    for job in q.jobs():
        folder = q.root/job["folder"] if job["folder"] else None
        if job["state"] == "COMPLETED":
            if verified(folder,job) != json.loads(job["result"]):
                raise ValueError("committed result changed")
        elif job["state"] == "RUNNING":
            if (folder/"seal.json").exists():
                q.finish(job, verified(folder,job))
            elif (folder/"result.json").exists():
                # Reject a torn finalization rather than buying a second attempt.
                q.finish(job, error="incomplete seal", retryable=False)
            elif (folder/"error.json").exists():
                error = read(folder/"error.json")
                q.finish(job, error=error["reason"], retryable=error["retryable"])
            else:
                q.finish(job, error="interrupted worker")


def table(path, rows):
    if not rows:
        return
    temp = path.with_suffix(".tmp")
    with temp.open("w", newline="", encoding="utf-8-sig") as f:
        writer = csv.DictWriter(f, fieldnames=list(dict.fromkeys(k for row in rows for k in row)))
        writer.writeheader()
        writer.writerows(rows)
    publish(temp, path)


def checkpoint(q, final=False):
    jobs = q.jobs()
    rows = [dict(json.loads(j["result"]), policy=j["policy"], slot=j["slot"], attempt=j["n"],
                 id=j["id"], folder=j["folder"], began=j["began"], ended=j["ended"])
            for j in jobs if j["state"]=="COMPLETED"]
    table(q.root/"trials.csv",rows)
    table(q.root/"attempts.csv",q.attempts())
    if rows and (len(rows)%10==0 or final):
        table(q.root/("trials-%03d.csv"%len(rows)), rows)
    return rows
