"""Low frequency host load for isolated simulator runs. Missing GPU data stays null."""
import json
from pathlib import Path
import shutil
import statistics
import subprocess
import threading
import time


def counters():
    fields = list(map(int, Path("/proc/stat").read_text().splitlines()[0].split()[1:9]))
    return sum(fields), fields[3]+fields[4]


def gpu():
    try:
        path = Path("/sys/devices/gpu.0/load")
        if path.exists():
            return int(path.read_text())/10.
        if shutil.which("nvidia-smi"):
            output = subprocess.check_output(
                ["nvidia-smi", "--query-gpu=utilization.gpu", "--format=csv,noheader,nounits"],
                stderr=subprocess.DEVNULL, timeout=2, text=True)
            return float(output.splitlines()[0])
    except (OSError, ValueError, IndexError, subprocess.SubprocessError):
        pass
    return None


class Monitor:
    def __init__(self, path, period=2.):
        self.path, self.period = Path(path), period
        self.done = threading.Event()
        self.samples = []

    def __enter__(self):
        self.thread = threading.Thread(target=self.record, daemon=True)
        self.thread.start()
        return self

    def record(self):
        t0 = time.monotonic()
        prev, idle = counters()
        with self.path.open("x") as sink:
            while not self.done.wait(self.period):
                total, after = counters()
                memory = {s.split(":")[0]: int(s.split()[1]) for s in Path("/proc/meminfo").read_text().splitlines()}
                sample = dict(s=round(time.monotonic()-t0, 2),
                              cpu_pct=round(100*(1-(after-idle)/max(1, total-prev)), 2),
                              gpu_pct=gpu(), ram_mib=(memory["MemTotal"]-memory["MemAvailable"])//1024)
                prev, idle = total, after
                self.samples.append(sample)
                print(json.dumps(sample), file=sink, flush=True)

    def __exit__(self, *exc):
        self.done.set()
        self.thread.join()

    def summary(self):
        summary = dict(n=len(self.samples))
        for key in ("cpu_pct", "gpu_pct", "ram_mib"):
            vals = [v[key] for v in self.samples if v[key] is not None]
            summary[key] = dict(mean=round(statistics.mean(vals), 2), peak=max(vals)) if vals else None
        return summary


if __name__ == "__main__":
    import sys
    with Monitor(sys.argv[1]) as monitor:
        rc = subprocess.call(sys.argv[2:])
    print(json.dumps(monitor.summary()))
    sys.exit(rc)
