"""Passive Linux process-tree and cgroup snapshots for the simulator.

Only process ids, kernel names, thread counts, affinity and CPU accounting are
retained. No command lines, file descriptors, environment or credentials.
Use a separate log outside the immutable run folders.
"""
import argparse
import json
import os
from pathlib import Path
import time


def members(expr):
    result = set()
    for component in expr.split(","):
        ends = component.strip().split("-")
        if len(ends) > 2 or not all(t.isdigit() for t in ends):
            raise ValueError("invalid CPU list")
        a,b = int(ends[0]),int(ends[-1])
        if not 0 <= a <= b <= 65535:
            raise ValueError("invalid CPU id")
        result.update(range(a,b+1))
    return result


def read(path, default=None):
    try:
        return path.read_text().strip()
    except (OSError,UnicodeError):
        return default


def topology(cpus, sysroot=Path("/sys")):
    cores = {}
    for i in sorted(cpus):
        path = sysroot/"devices/system/cpu"/("cpu%d"%i)/"topology"
        cores[str(i)] = [int((path/key).read_text()) for key in
                         ("physical_package_id","core_id")]
    if len({tuple(v) for v in cores.values()}) != len(cores):
        raise ValueError("duplicate physical cores")
    return cores


def control(root):
    return {key:read(root/key) for key in
            ("cpu.max","cpu.cfs_period_us","cpu.cfs_quota_us","cpu.stat") if (root/key).exists()}


def entries(root):
    out = {}
    for folder in root.iterdir():
        if not folder.name.isdigit():
            continue
        record = read(folder/"stat")
        if not record:
            continue
        tail = record.rsplit(")",1)[-1].split()
        if len(tail)<20:
            continue
        out[int(folder.name)] = (int(tail[1]),int(tail[19]),tail[0])
    return out


def subtree(records, main):
    people = {main}
    while True:
        extra = {pid for pid,(parent,_,_) in records.items() if parent in people} - people
        if not extra:
            return sorted(people)
        people.update(extra)


def limits(path):
    raw = read(path/"status")
    if not raw:
        return None
    fields = dict(line.split(":",1) for line in raw.splitlines() if ":" in line)
    return fields["Cpus_allowed_list"].strip()


def sample(root, table, pid):
    base = root/str(pid)
    status = read(base/"status")
    if not status:
        return None
    data = dict(line.split(":",1) for line in status.splitlines() if ":" in line)
    if int(data["PPid"].strip()) != table[pid][0]:
        return None
    return dict(pid=pid,ppid=table[pid][0],born=table[pid][1],
                name=data["Name"].strip(),threads=int(data["Threads"]),
                cpus=data["Cpus_allowed_list"].strip())


def monitor(pid, cpus, output, seconds, *, proc=Path("/proc"), cg=Path("/sys/fs/cgroup")):
    if not 1 < pid or not 1 <= seconds <= 80000:
        raise ValueError("need explicit live root and a finite observation window")
    target = members(cpus)
    table = entries(proc)
    if pid not in table or members(limits(proc/str(pid))) != target:
        raise ValueError("root not running with requested affinity")
    created = table[pid][1]
    cpu = cg/"cpu" if (cg/"cpu/cpu.stat").exists() else cg
    allowed = read(cg/"cpuset/cpuset.effective_cpus") or read(cg/"cpuset.cpus.effective")
    if (not (cpu/"cpu.stat").is_file() or (allowed and not target <= members(allowed))):
        raise ValueError("missing CPU controller or unavailable CPU")
    header = dict(event="start", pid=pid, born=created, cpus=cpus, available=allowed,
                  topology=topology(target), controller=control(cpu), version=1)
    start = time.monotonic()
    reason = "time"
    with output.open("x",encoding="utf8") as f:
        def log(**v):
            print(json.dumps(dict(unix_ns=time.time_ns(),mono_ns=time.monotonic_ns(),**v),
                             allow_nan=False,separators=(",",":")),file=f,flush=True)
        log(**header)
        while time.monotonic() - start < seconds:
            table = entries(proc)
            if pid not in table or table[pid][1] != created or table[pid][2]=="Z":
                reason = "exited"
                break
            rows = [sample(proc,table,k) for k in subtree(table,pid)]
            data = [r for r in rows if r]
            drift = [r["pid"] for r in data if not members(r["cpus"]) <= target]
            log(event="sample",processes=data,other_cpus=drift,stat=read(cpu/"cpu.stat"))
            time.sleep(1.)
        log(event="end", reason=reason, controller=control(cpu))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("pid",type=int)
    p.add_argument("cpus")
    p.add_argument("output",type=Path)
    p.add_argument("--seconds",required=True,type=int)
    monitor(**vars(p.parse_args()))
