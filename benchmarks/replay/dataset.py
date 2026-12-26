"""Read-only catalogue for the two generations of UAV-ON archives."""
import csv
from dataclasses import dataclass
import hashlib
import json
from pathlib import Path

from benchmarks.uav_on.dataset import read_tasks

SPLIT = Path(__file__).resolve().parents[2] / "docs/adaptive/split.json"


def read(path):
    return json.loads(path.read_bytes())


def rows(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        yield from csv.DictReader(stream)


def save(path, data):
    path.parent.mkdir(exist_ok=True, parents=True)
    tmp = path.with_suffix(path.suffix + ".part")
    tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf-8")
    tmp.replace(path)


def table(path, records):
    records = list(records)
    path.parent.mkdir(exist_ok=True, parents=True)
    with path.open("w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(dict.fromkeys(k for r in records for k in r)))
        writer.writeheader()
        writer.writerows(records)


def digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True).encode()).hexdigest()


@dataclass(frozen=True)
class Episode:
    folder: Path
    scene: str
    group: str
    key: str
    split: str
    task: dict
    metrics: dict

    @property
    def mode(self):
        return "panoramic90" if self.group.endswith("-90") else "official4"

    @property
    def slug(self):
        return "%s-%s-%s" % (self.scene, self.group, self.key)

    def observations(self, reviews=False):
        return sorted(p.parent for p in self.folder.glob("step-*/views.json")
                      if reviews or not p.parent.name.endswith("-review"))


def catalog(base, data, scene="CabinLake", index=None):
    """Only this loader and the external evaluator have access to task labels."""
    if index:
        for row in read(index):
            if row["scene"] == scene:
                yield Episode(index.parent / row["folder"], **{k: v for k, v in row.items() if k != "folder"})
        return
    split = read(SPLIT)
    if scene != split["scene"]:
        raise ValueError("use --index for additional scenes")
    tasks = {str(t["episode_id"]): t for t in read_tasks(data, scene)}
    result = base / "uav-on-pano90-results"
    for pano, source in [(False, "official4/combined"), (True, "metrics")]:
        for r in rows(result / source / "episodes.csv"):
            key = r["episode_id"]
            arm = r["policy"]
            if pano:
                path = result / "server" / r["folder"]
            elif r["folder"]:
                path = result / "official4/server" / r["folder"]
            else:
                h = base / "uav12/twenty" / scene / arm / "official4/episodes" / key
                path = h / read(h / "result.json")["attempt"]
            partition = next(k for k in ("development", "reserved") if int(key) in split[k])
            yield Episode(path, scene, arm + ("4-90" if pano else "4"), key, partition, tasks[key], r)


def arguments(p):
    p.add_argument("--base", type=Path, default=Path(".."))
    p.add_argument("--data", type=Path, default=Path("outside/UAV-ON-data"))
    p.add_argument("--scene", default="CabinLake")
    p.add_argument("--index", type=Path, help="portable list of Episode dictionaries with relative folders")
    p.add_argument("--groups", nargs="+")
    p.add_argument("--tasks", nargs="+")
    p.add_argument("--span", type=int, nargs=2, metavar=("FIRST", "LAST"))
    p.add_argument("--split", choices=["development", "reserved", "all"], default="all")
    p.add_argument("--out", required=True, type=Path)
    p.add_argument("--resume", action="store_true")
    p.add_argument("--workers", type=int, default=1)


def selected(a):
    data = [e for e in catalog(a.base, a.data, a.scene, a.index)
            if (not a.groups or e.group in a.groups) and (not a.tasks or e.key in a.tasks)
            and (not a.span or a.span[0] <= int(e.key) <= a.span[1])
            and (a.split == "all" or a.split == e.split)]
    if not data or len(set(e.slug for e in data)) != len(data):
        raise ValueError("empty or duplicate episode selection")
    for e in data:
        if e.folder.resolve() in (a.out.resolve(), *a.out.resolve().parents):
            raise ValueError("do not write results into the source archive")
    return data
