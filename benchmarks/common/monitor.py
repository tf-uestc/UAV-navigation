"""Live dashboard, portable progress file and resource samples."""
import collections
import json
import os
import subprocess
import time
from pathlib import Path
from .state import append, lines, read, save


def resource_sample():
    out = {}
    if Path("/proc/meminfo").exists():
        vals = {line.split(":")[0]: int(line.split()[1]) for line in Path("/proc/meminfo").read_text().splitlines()}
        out["ram_used_mib"] = (vals["MemTotal"]-vals["MemAvailable"])//1024
        for file in ("/sys/fs/cgroup/memory.current","/sys/fs/cgroup/memory/memory.usage_in_bytes"):
            if Path(file).is_file():
                out["ram_used_mib"] = int(Path(file).read_text())//1048576
                break
    try:
        a = subprocess.check_output(["nvidia-smi",
            "--query-gpu=utilization.gpu,memory.used,memory.total,temperature.gpu",
            "--format=csv,noheader,nounits"], timeout=4, stderr=subprocess.DEVNULL)
        out.update(zip(("gpu_pct","vram_mib","total_mib","temp_c"),map(int,a.decode().splitlines()[0].split(","))))
    except (OSError,subprocess.SubprocessError,ValueError,IndexError):
        pass
    return out


def cpu():
    usage = Path("/sys/fs/cgroup/cpuacct/cpuacct.usage")
    if usage.exists():
        return int(usage.read_text())/1e9
    path = Path("/sys/fs/cgroup/cpu.stat")
    if path.exists():
        return int(dict(x.split() for x in path.read_text().splitlines())["usage_usec"])/1e6
    return 0


class Monitor:
    def __init__(self, q, live, cores):
        self.q, self.live, self.cores = q, live, cores
        self.start = self.last = time.time()
        self.cpu = cpu()
        self.prior = sum(j["state"]=="COMPLETED" for j in q.jobs())
        self.costs = {}

    def snapshot(self, running, capacity, limit):
        q, now = self.q, time.time()
        stats = resource_sample() if self.live else {}
        current_cpu = cpu()
        stats["cpu_pct"] = round((current_cpu-self.cpu)/max(now-self.last,.001)*100/self.cores,2)
        self.cpu, self.last = current_cpu,now
        jobs, attempts = q.jobs(),q.attempts()
        counts = collections.Counter(j["state"] for j in jobs)
        done = counts["COMPLETED"]
        success = sum(j["success"] or 0 for j in jobs)
        by = {}
        for p in sorted({j["policy"] for j in jobs}):
            results = [j["success"] for j in jobs if j["policy"]==p and j["state"]=="COMPLETED"]
            by[p] = dict(n=len(results),success=sum(results),sr=round(sum(results)/len(results),4) if results else None)
        active = []
        for w in running:
            path = q.root/w["folder"]
            active.append(dict(worker=w["slot"],id=w["id"],policy=w["policy"],episode=w["episode"],
                               elapsed_s=round(now-w["began"],1),
                               steps=max(0,sum(1 for _ in lines(path/"physical.jsonl"))-1),
                               calls=len(list(path.glob("calls/*.request.json.gz")))))
        for a in attempts:
            key = a["folder"]
            if key not in self.costs or not self.costs[key][0]:
                receipts = list(lines(q.root/key/"billing.jsonl"))
                self.costs[key] = (bool(a["ended"]),sum(r.get("tokens",0) for r in receipts),
                                   sum(r.get("estimated_cny",0) for r in receipts))
        elapsed = now-self.start
        rate = (done-self.prior)/max(elapsed,.01)
        data = dict(time=now, total=len(jobs), phase_target=limit, completed=done, pct=round(100*done/len(jobs),2),
                    success=success, failure=done-success, waiting=counts["PENDING"]+counts["RETRYING"],
                    capacity=capacity, active=active, states=dict(counts), policies=by, resources=stats,
                    session_s=round(elapsed,1), eta_s=round((len(jobs)-done)/rate) if rate else None,
                    tokens=sum(c[1] for c in self.costs.values()),
                    estimated_api_cny=round(sum(c[2] for c in self.costs.values()),6),
                    errors=sum(a["state"] in ("INFRA_ERROR","BLOCKED") for a in attempts),
                    retries=sum(a["n"]>1 for a in attempts))
        save(q.root/"progress.json",data)
        append(q.root/"samples.jsonl", **data)
        print(json.dumps(data, ensure_ascii=False), flush=True)
        return data


if __name__ == "__main__":
    import sys
    path = Path(sys.argv[1])/"progress.json"
    while True:
        data = read(path)
        print("\033[2J\033[H"+json.dumps(data, indent=2),flush=True)
        if "--once" in sys.argv or (not data["active"] and data["completed"] >= data["phase_target"]):
            break
        time.sleep(5)
