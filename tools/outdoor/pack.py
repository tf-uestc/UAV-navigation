"""Small UTF-8 source snapshots, delta manifests and asset checksums. No secret paths."""
import argparse
import hashlib
import io
import json
from pathlib import Path
import re
import subprocess
import tarfile

ROOT = Path(__file__).resolve().parents[2]
ALLOW = ("navigation_core/", "adapters/", "benchmarks/", "configs/", "tools/outdoor/",
         "tools/deployment/airsim/", "tools/experiments/", "external/ego-planner/",
         "ws/src/", "docs/uav-on/valset.json", "tests/outdoor/", "tests/continuous/",
         "tests/ego_fix/", "run.py")
TYPES = (".py", ".yaml", ".launch", ".sh", ".cpp", ".h", ".patch", ".msg",
         ".srv", ".xml", ".json", ".cfg", "CMakeLists.txt", ".txt", ".cmake", ".test")
BLOCK = re.compile(rb'-----BEGIN [A-Z0-9 ]*PRIVATE KEY-----|\b(?:sk|st)-[a-zA-Z0-9_.-]{16,}|Bearer [a-zA-Z0-9_.-]{12,}')


def pack(args):
    dest = args.dest
    dest.mkdir(exist_ok=True, parents=True)
    names = subprocess.check_output(
        ["git", "ls-files", "-cz", "--others", "--exclude-standard"], cwd=ROOT)
    paths = {s: ROOT/s for s in names.decode("utf-8").split("\0") if
             s.startswith(ALLOW) and s.endswith(TYPES) and s != "ws/src/CMakeLists.txt"}
    if args.assets:
        for item in ("UAV_ON/airsim_plugin/AirVLNSimulatorServerTool.py",
                     "UAV-ON-data/valset/CabinLake.json"):
            paths["outside/"+item] = args.assets/item
    out, hashes = dest/(args.name+".tgz"), {}
    old = json.loads(args.previous.read_bytes()) if args.previous else {}
    if out.exists():
        raise FileExistsError(out)
    count = 0
    with tarfile.open(out, "w:gz") as stream:
        for name, path in sorted(paths.items()):
            if path.is_symlink() or not path.is_file() or ".." in Path(name).parts:
                raise ValueError(name)
            data = path.read_bytes().replace(b"\r\n", b"\n") if not name.startswith("outside/") else path.read_bytes()
            if len(data)>3_000_000 or BLOCK.search(data):
                raise ValueError("review file before transferring "+name)
            hashes[name] = hashlib.sha256(data).hexdigest()
            if hashes[name] == old.get(name):
                continue
            if name.endswith(".py") and not name.startswith("outside/"):
                compile(data,name,"exec")
            info = tarfile.TarInfo(name)
            info.size = len(data)
            info.mode = 0o755 if name.endswith(".sh") or "/scripts/" in name else 0o644
            stream.addfile(info,io.BytesIO(data))
            count += 1
    if set(old) - set(hashes):
        raise ValueError("removed files require fresh release")
    (dest/(args.name+".json")).write_text(json.dumps(hashes,indent=1),encoding="utf8")
    print(len(hashes),count,out.stat().st_size,hashlib.sha256(out.read_bytes()).hexdigest())


if __name__ == "__main__":
    p=argparse.ArgumentParser()
    p.add_argument("dest", type=Path)
    p.add_argument("name", type=str)
    p.add_argument("--previous", type=Path)
    p.add_argument("--assets", type=Path)
    a=p.parse_args()
    if not re.fullmatch("[a-z0-9_-]{2,30}", a.name):
        p.error("invalid release")
    pack(a)
