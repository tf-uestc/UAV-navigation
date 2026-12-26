"""Optional B3 ablation. Requires the original isolated Jetson queue to have finished."""
from pathlib import Path
import json
import subprocess
import sys


def main():
    import fcntl
    project=Path.cwd()/"project"
    sys.path.insert(0,str(project/"tools/experiments/adaptive"))
    from jetson_pairs import pairs, run, save, read, health
    with open("pairs.lock","a+") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        m=read(Path("pairs.json"))
        sha=subprocess.check_output(["git","-C","project","rev-parse","HEAD"],text=True).strip()
        if sha!=m["sha"] or m["jobs"]!=list(pairs()):
            raise ValueError("not the original queue")
        for j in m["jobs"]:
            attempts=sorted(Path("logs").glob(j["name"]+"-t*.json"))
            if not attempts or read(attempts[-1])["grade"]["row"]["status"]=="infrastructure":
                raise ValueError("primary queue incomplete")
        jobs=[dict(j,variant="B3",name="extra%02d-B3"%j["pair"]) for j in m["jobs"]
              if 7<=j["pair"]<=14 and j["variant"]=="B0"]
        path=Path("extra.json")
        spec=dict(m,jobs=jobs)
        if path.exists() and read(path)!=spec:
            raise ValueError("ablation manifest differs")
        save(path,spec)
        for j in jobs:
            for n in (1,2):
                health()
                row=run(j,"%s-t%d"%(j["name"],n),sha)
                if row["status"]!="infrastructure":
                    break
            else:
                raise RuntimeError("infrastructure retry exhausted")
        print("ablation complete",flush=True)


if __name__=="__main__":
    main()
