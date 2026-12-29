"""Run local, non-rendered suites in isolated interpreters. No remote sessions."""
import argparse
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import time

from navigation_core.storage import write_json


def run(out):
    root = Path(__file__).resolve().parents[3]
    suites = [p for p in sorted((root/"tests").iterdir()) if p.is_dir() and any(p.glob("test*.py"))]
    suites.append(root/"tools/experiments/airsim_sitl")
    out.mkdir(parents=True, exist_ok=False)
    env = {k:v for k,v in os.environ.items() if not any(tag in k.upper() for tag in
           ("DASHSCOPE","VLM","API_KEY","TOKEN","WALLET","UAV_EGO_","SSH_AUTH_SOCK"))}
    env.update(PYTHONDONTWRITEBYTECODE="1", PYTHONUTF8="1", OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1")
    results = []
    for path in suites:
        start = time.monotonic()
        proc = subprocess.run([sys.executable,"-B","-m","unittest","discover","-s",str(path.relative_to(root))],
                              cwd=root, env=env, capture_output=True, timeout=360)
        log = (proc.stderr+proc.stdout).decode("utf-8","replace")
        (out/(path.name+".log")).write_text(log, encoding="utf-8")
        count = re.search(r"Ran (\d+) test",log)
        result = dict(suite=path.name, n=int(count.group(1)) if count else 0,
                      seconds=round(time.monotonic()-start,3), passed=proc.returncode==0,
                      skipped=int((re.findall(r"skipped=(\d+)",log) or [0])[0]))
        results.append(result)
        print(json.dumps(result),flush=True)
        write_json(out/"summary.json",results)
    if not all(r["passed"] and r["n"] and not r["skipped"] for r in results):
        raise SystemExit("Tests failed or skipped. Check the suite logs and local UAV-ON caches.")
    print("passed",sum(r["n"] for r in results))


if __name__=="__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out",type=Path)
    run(p.parse_args().out.resolve())
