"""Build and check the private, offline results package.

Include immutable raw bundles once, never traverse operational folders, and use
a positive list of publication files. The archive is for local use only. Never
include this archive in Git. The public viewer is built separately by writeup.
"""
import argparse
import csv
import io
import json
import math
from pathlib import Path
import re
import zipfile
from xml.etree import ElementTree

from .evidence import file_hash, sha, read, SECRET

FIXED = (
    "阅读指南.md", "综合研究报告.md", "交互式报告.html", "status/progress.md",
    "protocol/ego-plan.csv", "protocol/launch-surfaces.csv", "protocol/实验协议.md",
    "protocol/复现说明.md", "audit/clearance.json", "audit/frozen.json",
    "audit/smoke-proof.json", "audit/release-scan.json", "audit/instance.json",
    "audit/verification.json", "bundles/checkpoint.json", "bundles/checkpoint.tar.xz",
    "bundles/masks.xz", "bundles/planner.xz", "bundles/parts.json",
)
TABLES = ("groups historical trials observations plans alignment contrasts pairs strata failures "
          "attempts invoices capacity action_sources candidate_counts decomposition efficiency "
          "entry_pairs interventions prior_outcomes semantic_scores overlap planning_actions first_observations "
          "screening validation_errors response_fields collisions short_legs").split()
JSONS = "validation dataset costs insights cases".split()
PLOTS = ("outcomes", "paired", "slots", "failures", "alignment", "screening", "collisions")
CATALOG = "SHA256SUMS.txt"
VAR = re.compile(r"bundles/(part-[0-9]{3}|case[0-9]{2})\.tar\.xz|plots/case-[0-9]{2}\.svg")
BASIC = frozenset(FIXED) | {"summary/"+f+".csv" for f in TABLES} | {
    "summary/"+f+".json" for f in JSONS} | {"plots/"+f+".svg" for f in PLOTS}
ROW_IDS = {a+"-%02d"%i for a in ("A4", "P1", "P3", "B1", "B9") for i in range(51)}


def require(ok, msg):
    if not ok:
        raise ValueError(msg)


def permitted(name):
    return name in BASIC or VAR.fullmatch(name) is not None


def sources(root):
    audit = read(root/"summary/validation.json")
    require(audit["complete_matrix"] and audit["final"] and audit["sealed"] == 255 and
            audit["fixed"] == 51 and audit["scores_recomputed"] == 306, "not a final experiment")
    parts = read(root/"bundles/parts.json")
    require([x["file"] for x in parts] ==
            ["part-%03d.tar.xz"%i for i in range(1, len(parts)+1)], "nonsequential bundles")
    jobs = [key for row in parts for key in row["jobs"]]
    require(len(jobs) == len(ROW_IDS) and set(jobs) == ROW_IDS, "unexpected jobs")
    evidence = {"bundles/"+it["file"]: it["sha256"] for it in audit["evidence"]}
    require(set(evidence) == {"bundles/"+f.name for f in (root/"bundles").iterdir() if f.is_file()},
            "bundle set changed after verification")
    cases = {"plots/case-%02d.svg"%x["episode"] for x in read(root/"summary/cases.json")}
    require(cases and not read(root/"audit/release-scan.json")["findings"], "publication audit")
    names = BASIC | set(evidence) | cases
    for name in sorted(names):
        path = root/name
        require(permitted(name) and path.is_file() and not path.is_symlink() and
                path.resolve() == root.resolve()/name, "unexpected file "+name)
        if name in evidence:
            require(file_hash(path) == evidence[name], "evidence changed "+name)
        yield name, path


def markdown(data, names, path):
    """Resolve local report links relative to the packaged file, without I/O."""
    for link in re.findall(r"\]\(([^)\n]+)\)", data.decode("utf-8-sig")):
        if link.startswith(("https://", "#")):
            continue
        ref = (Path(path).parent/link.split("#")[0]).as_posix()
        require(ref in names, "missing local link "+ref)


def tab(blob):
    return list(csv.DictReader(io.StringIO(blob.decode("utf-8-sig"))))


def packet(blob):
    token = b'<script id="records" type="application/json">'
    require(blob.count(token) == 1 and b"__DATA__" not in blob, "viewer content")
    return json.loads(blob.split(token)[1].split(b"</script>")[0])


def verify_viewer(view, public=False):
    require(len(view["rows"]["rows"]) == 306 and len(view["tracks"]) == 306, "viewer size")
    pos = view["rows"]["fields"].index("job_id")
    keys = {r[pos] for r in view["rows"]["rows"]}
    require(keys == set(view["tracks"]) == ROW_IDS | {"fixed-%02d"%i for i in range(51)},
            "viewer id set")
    require(not view["photos"] if public else bool(view["photos"]), "viewer photo mismatch")
    require(view["audit"]["complete_matrix"] and view["winner"] in ("A4", "P1", "P3"), "viewer status")


def check_public(root, public):
    """The browser payloads must differ only by private case images."""
    local = packet((root/"交互式报告.html").read_bytes())
    published = packet((public/"index.html").read_bytes())
    verify_viewer(local)
    verify_viewer(published, True)
    require(dict(local, photos=[]) == published, "publication changes results")
    require("data:image/jpeg" not in (public/"index.html").read_text(encoding="utf8"), "embedded media")
    for folder, suffix in (("plots", "svg"), ("summary", "csv")):
        for path in (public/folder).glob("*."+suffix):
            require(file_hash(path) == file_hash(root/folder/path.name), "stale copy "+path.name)
    names = {k.relative_to(public).as_posix() for k in public.rglob("*") if k.is_file()}
    markdown((public/"README.md").read_bytes(), names, "README.md")
    return dict(files=len(names), formal=local["audit"]["sealed"], tracks=len(local["tracks"]),
                private_photos=len(local["photos"]), public_photos=len(published["photos"]))


def verify_scores(groups, trials, history):
    require({r["job_id"] for r in trials} == ROW_IDS and len(trials) == 255, "trial CSV")
    require(len(history) == 51 and {int(i["episode"]) for i in history} == set(range(51)), "historical CSV")
    rows = trials + history
    require(len(groups) == 6 and {g["arm"] for g in groups} == {r["arm"] for r in rows}, "group CSV")
    for g in groups:
        sub = [i for i in rows if i["arm"] == g["arm"]]
        require(len(sub) == int(g["n"]) == 51, "paired set")
        for field in ("sr", "spl", "collision", "osr", "path_m", "vlm_calls", "cost_cny", "wall_s"):
            mean = math.fsum(float(r[field]) for r in sub)/len(sub)
            require(math.isclose(mean, float(g[field]), abs_tol=2e-6), g["arm"]+" "+field+" disagrees")
        for a,b in (("success","sr"), ("entered","osr"), ("collisions","collision")):
            require(int(g[a]) == sum(int(i[b]) for i in sub), "count mismatch "+a)


def build(root, dst):
    paths = dict(sources(root))
    tmp = dst.with_suffix(".zip.new")
    with zipfile.ZipFile(tmp, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=6) as z:
        sums = []
        for name, path in paths.items():
            data = path.read_bytes()
            require(0 < len(data) < 128*1024**2, "bad size "+name)
            if name.endswith(".svg"):
                ElementTree.fromstring(data)
            if name in ("阅读指南.md", "综合研究报告.md"):
                markdown(data, paths, name)
            if not name.endswith(".xz"):
                require(not SECRET.search(data), "sensitive string "+name)
            sums.append(sha(data)+"  "+name+"\n")
            info = zipfile.ZipInfo(name)
            info.compress_type = zipfile.ZIP_STORED if name.endswith(".xz") else zipfile.ZIP_DEFLATED
            z.writestr(info, data)
        z.writestr(zipfile.ZipInfo(CATALOG), "".join(sums).encode("utf8"))
    result = verify(tmp)
    tmp.replace(dst)
    dst.with_suffix(dst.suffix+".sha256").write_bytes((result["sha256"]+"  "+dst.name+"\n").encode("utf8"))
    return result


def verify(path):
    sidecar = path.with_suffix(path.suffix+".sha256")
    digest = file_hash(path)
    if sidecar.exists():
        require(sidecar.read_text(encoding="utf8").strip() == digest+"  "+path.name, "ZIP digest mismatch")
    with zipfile.ZipFile(path, "r") as z:
        members = z.namelist()
        names = set(members)
        require(len(names) == len(members) and BASIC | {CATALOG} <= names and
                all(permitted(k) for k in names-{CATALOG}), "unexpected ZIP members")
        require(all(0 < f.file_size <= 128*1024**2 for f in z.infolist()) and
                sum(f.file_size for f in z.infolist()) < 512*1024**2, "unsafe ZIP size")
        expected = "".join(sha(z.read(k))+"  "+k+"\n" for k in sorted(names-{CATALOG}))
        require(expected.encode("utf8") == z.read(CATALOG), "digest list mismatch")
        view = packet(z.read("交互式报告.html"))
        verify_viewer(view)
        verify_scores(*(tab(z.read("summary/"+f+".csv")) for f in ("groups","trials","historical")))
        for md in ("阅读指南.md", "综合研究报告.md"):
            markdown(z.read(md), names, md)
    return dict(sha256=digest, size=path.stat().st_size, files=len(members),
                formal=255, prior=51, winner=view["winner"], photos=len(view["photos"]))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("action", choices=["build","verify","public"])
    p.add_argument("results", type=Path)
    p.add_argument("--public", type=Path, default=Path("docs/ego-full"))
    a = p.parse_args()
    if a.action == "public":
        print(json.dumps(check_public(a.results, a.public)))
        return
    dst = a.results/"CabinLake-255.zip"
    print(json.dumps(build(a.results,dst) if a.action == "build" else verify(dst)))


if __name__ == "__main__":
    main()
