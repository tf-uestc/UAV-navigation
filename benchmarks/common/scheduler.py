"""Run one controller per local output tree, with replaceable child processes."""
from collections import deque
from contextlib import contextmanager
import os
from pathlib import Path
import sys
import time

from .monitor import Monitor
from .results import checkpoint, recover, verified
from .state import Queue, read, save, append
from .worker import start, stop


@contextmanager
def exclusive(root):
    root.mkdir(parents=True, exist_ok=True)
    with (root/"controller.lock").open("a+b") as lock:
        if os.name == "nt":
            import msvcrt
            lock.seek(0)
            msvcrt.locking(lock.fileno(),msvcrt.LK_NBLCK,1)
        else:
            import fcntl
            fcntl.flock(lock, fcntl.LOCK_EX|fcntl.LOCK_NB)
        yield


class Slot:
    def __init__(self, index, root, engine):
        self.index = index
        self.home = root/("worker-%d"%index)
        self.home.mkdir(exist_ok=True)
        self.engine = engine
        self.job = self.proc = None

    def launch(self, q, job):
        self.job = job
        self.path = q.root/job["folder"]
        self.path.mkdir(parents=True)
        save(self.path/"job.json",job)
        self.changed = time.monotonic()
        self.signature = None
        env = dict(os.environ, TMPDIR=str(self.home), TEMP=str(self.home),TMP=str(self.home),
                   OPENBLAS_NUM_THREADS="1",OMP_NUM_THREADS="1",PYTHONUTF8="1")
        module = self.engine.worker_module if self.engine else "benchmarks.common.worker"
        self.proc = start([sys.executable,"-m",module,str(self.path)],
                          self.path/"console.log", env=env)

    def poll(self,q,timeout):
        if self.proc.poll() is None:
            files = [self.path/k for k in ("physical.jsonl","billing.jsonl")]
            sig = [f.stat().st_size if f.exists() else 0 for f in files]
            if sig != self.signature:
                self.changed = time.monotonic()
                self.signature = sig
            if self.engine and not self.engine.alive():
                self.cancel("UE exited")
            elif time.monotonic()-self.changed > timeout:
                self.cancel("worker timeout")
            else:
                if time.time()-self.job["heartbeat"] > 5:
                    q.beat(self.job)
                    self.job["heartbeat"] = time.time()
                return None
        if (self.path/"seal.json").exists():
            result = verified(self.path,self.job)
            q.finish(self.job, result)
            reason = None
        else:
            name = self.path/"error.json"
            info = read(name) if name.exists() else dict(reason="worker exit %s"%self.proc.returncode,
                                                       retryable=not (self.path/"result.json").exists())
            reason = info["reason"]
            q.finish(self.job,error=reason,retryable=info["retryable"],
                     delay=0 if self.engine is None else min(60,10*self.job["n"]))
            if self.engine:
                self.engine.stop()
        append(q.root/"events.jsonl",event="finish", slot=self.index,job=self.job["id"],error=reason)
        self.proc = self.job = None
        return reason or ""

    def cancel(self, reason):
        stop(self.proc)
        if not (self.path/"error.json").exists():
            save(self.path/"error.json", dict(reason=reason,retryable=True))


def run(config, root, workers=3, resume=False, limit=None, factory=None, timeout=210,
        poll_interval=.5, monitor_interval=10, cores=12):
    root = Path(root).resolve()
    limit = limit or len(config["jobs"])
    if not (1 <= workers and 0 < limit <= len(config["jobs"])):
        raise ValueError("invalid capacity or limit")
    with exclusive(root):
        q = Queue(root)
        slots = []
        try:
            cap = min(q.init(config,resume) or workers, workers)
            recover(q)
            checkpoint(q)
            watch = Monitor(q, factory is not None, cores)
            events = root/"events.jsonl"
            append(events,event="session",capacity=cap,limit=limit)
            slots = [Slot(i,root,factory(i) if factory else None) for i in range(1,cap+1)]
            faults, pressure = deque(maxlen=6),0
            next_report = 0
            while True:
                for slot in slots:
                    if not slot.job:
                        continue
                    error = slot.poll(q,timeout)
                    if error is not None:
                        checkpoint(q)
                        if error == "credential rejected":
                            raise RuntimeError("credential rejected; check provider access")
                        next_report = 0
                        faults.append(bool(error))
                        if error and sum(faults)>=2 and cap>1:
                            cap -= 1
                            q.db.execute("update config set capacity=?", (cap,))
                            append(events,event="decrease",capacity=cap,reason=error)
                            faults.clear()
                todo = [j for j in q.jobs()[:limit] if j["state"] in ("PENDING","RETRYING")]
                if not todo and not any(s.job for s in slots):
                    break
                for slot in slots:
                    if slot.job:
                        continue
                    if slot.index>cap:
                        if slot.engine:
                            slot.engine.stop()
                        continue
                    if not todo or sum(bool(s.job) for s in slots)>=cap:
                        continue
                    if slot.engine:
                        slot.engine.ensure()
                    job = q.claim(slot.index,cap,limit)
                    if job:
                        slot.launch(q,job)
                        append(events,event="start",slot=slot.index,job=job["id"],n=job["n"],capacity=cap)
                        todo.pop()
                        next_report = 0
                if time.monotonic() >= next_report:
                    data = watch.snapshot([s.job for s in slots if s.job],cap,limit)
                    stats = data["resources"]
                    risk = (stats.get("temp_c",0)>=85 or stats.get("total_mib",1e9)-stats.get("vram_mib",0)<512
                            or stats["cpu_pct"]>=99)
                    pressure = pressure+1 if risk else 0
                    if pressure>=6 and cap>1:
                        cap -= 1
                        q.db.execute("update config set capacity=?", (cap,))
                        append(events,event="decrease",reason="sustained resource pressure",capacity=cap)
                        pressure=0
                    next_report = time.monotonic()+monitor_interval
                time.sleep(poll_interval)
            completed = checkpoint(q,final=True)
            data = watch.snapshot([],cap,limit)
            append(events,event="end",count=len(completed),limit=limit)
            return data
        finally:
            for slot in slots:
                stop(slot.proc)
                if slot.engine:
                    slot.engine.stop()
            q.close()
