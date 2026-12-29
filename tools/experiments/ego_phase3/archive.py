"""Verify the public bundle and build a local, digest-indexed, allowlisted archive."""
import argparse
import json
import math
from pathlib import Path
import re
import tempfile
import xml.etree.ElementTree as ET
import zipfile

from tools.experiments.ego_report.evidence import file_hash, read, SECRET, sha
from tools.experiments.ego_report.archive import markdown, packet, tab
from tools.experiments.ego_report.audit import require
from .cohort import jobs,TASKS
from .measures import ORDER,DESIGNS
from .publish import TABLES
from .verify import FLIGHT,COMMISSION

BASIC={"阅读指南.md","交互式报告.html","综合研究报告.md","研究判断.md","复核说明.md",
       "protocol/实验协议.md","protocol/selection.csv","protocol/queue.csv",
       "audit/commission.json.xz","audit/verification.json","audit/instance.json","audit/frames.json",
       "audit/interruptions.json",
       "audit/release-scan.json","audit/final-tests.json","audit/ui-local/checks.json","audit/ui-public/checks.json",
       "summary/cases.json","summary/dataset.json","cases/frames/selected.json",
       "bundles/parts.json","bundles/checkpoint.json","bundles/checkpoint.tar.xz","bundles/masks.xz"}
PLOTS={"plots/case-%02d.svg"%i for i in TASKS}|{"plots/comparison.svg"}
BASIC|=PLOTS|{"summary/"+x+".csv" for x in (*TABLES,"attempts","observations","plans","commission")}
PUBLIC=PLOTS|{"tables/"+x+".csv" for x in TABLES}|{"README.md","研究报告.md","index.html","实验协议.md",
                                                  "selection.csv","queue.csv"}
EXPECTED={j["id"] for j in jobs()}
ALL_IDS={"%s-%02d"%(k,i)for k in ORDER for i in TASKS}
CATALOG="SHA256SUMS.txt"


def nameset(index,pictures,collisions):
    require([p["file"] for p in index]==["part-%03d.tar.xz"%(i+1)for i in range(len(index))],
            "incorrect part order")
    raw=[k for p in index for k in p["jobs"]]
    require(len(raw)==60 and set(raw)==EXPECTED,"incomplete or repeated raw trials")
    require(1<=len(pictures)<=12 and all(re.fullmatch(r"[FL][13]-\d{2}-\d{3}-v[0-3]\.jpg",
            y["file"]) for y in pictures.values()),"unexpected case file")
    return (BASIC|{"bundles/"+p["file"]for p in index}|{"cases/frames/"+y["file"]for y in pictures.values()}
           |({"summary/collisions.csv"} if collisions else set()))


def check_stats(content,directory,public=False):
    f=directory+"/"
    trials=tab(content(f+"trials.csv"))
    groups=tab(content(f+"groups.csv"))
    pairs=tab(content(f+"pairs.csv"))
    require(len(trials)==90 and {x["job_id"] for x in trials}==ALL_IDS and len(groups)==6,"table shape")
    require({x["job_id"] for x in trials if int(x["period"])==3}==EXPECTED,"incorrect study phase")
    require(len(pairs)==120 and {(x["base"],x["arm"],int(x["episode"])) for x in pairs}==
            {(a,b,i) for _,a,b in DESIGNS for i in TASKS},"pair matrix")
    for g in groups:
        items=[x for x in trials if x["arm"]==g["arm"]]
        require(len(items)==int(g["n"])==15,"task count")
        misses=[x for x in items if int(x["osr"]) and not int(x["sr"])]
        stages=("no_decision","no_confirmation","approach_only","recheck","stop_issued")
        require(all(x["entry_stage"] in stages for x in misses) and len(misses)==int(g["missed"]) and
                all(sum(x["entry_stage"]==k for x in misses)==int(g["miss_"+k]) for k in stages),
                "entry stage counts")
        for k in ("sr","osr","spl","collision","path_m","wall_s","cost_cny","vlm_calls"):
            require(math.isclose(sum(float(x[k])for x in items)/15,float(g[k]),abs_tol=2e-6),"metric "+k)
        for a,b in (("success","sr"),("entered","osr"),("collisions","collision"),("planner_end","planner_end"),
                    ("unknown_plans_total","unknown_plans")):
            require(int(g[a])==sum(int(x[b]) for x in items),"total "+a)
    viewer=packet(content("index.html" if public else "交互式报告.html"))
    require(viewer["verification"]["verified"]==60 and viewer["verification"]["revision"]==FLIGHT and
            {x["job_id"] for x in viewer["rows"]}==set(viewer["tracks"])==ALL_IDS and
            len(viewer["subjects"])==15 and len(viewer["tests"])==8,"unexpected HTML payload")
    require((not viewer["photos"])==public,"unexpected photo policy")
    require([(x["arm"],x["n"],x["success"],x["collisions"]) for x in viewer["history"]]==[
        ("A4-fixed",51,11,0),("A4",51,9,0),("P1",51,13,0),("P3",51,12,0),("B1",51,11,2),
        ("B9",51,10,1)],"unexpected historical recap")
    require(all(int(g["proposal_calls_total"])+int(g["verifier_calls_total"])==int(g["calls_total"])
                for g in groups),"grouped calls")
    return viewer


def verify_public(root,folder):
    files={p.relative_to(folder).as_posix()for p in folder.rglob("*")if p.is_file()}
    require(files==PUBLIC,"public folder contents mismatch "+str(sorted(files^PUBLIC)))
    for name in sorted(files):
        p=folder/name
        b=p.read_bytes()
        require(not p.is_symlink() and not SECRET.search(b) and b"data:image/jpeg;base64," not in b,
                "unexpected public source "+name)
        if name.endswith(".md"):
            markdown(b,files,name)
        if name.endswith(".svg"):
            ET.fromstring(b)
    a=check_stats(lambda name:(folder/name).read_bytes(),"tables",True)
    b=check_stats(lambda name:(root/name).read_bytes(),"summary")
    require(dict(b,photos=[])==a,"viewer data mismatch")
    print(json.dumps(dict(public_files=len(files),private_photos=len(b["photos"]),public_photos=0,
                          rows=len(a["rows"]),tracks=len(a["tracks"]))))


def check_parts(v,content):
    require(v["verified"]==60 and v["ops"]["completed"]==60 and v["ops"]["total_cny"]<=10,
            "wrong audit status")
    require(sha(content("audit/commission.json.xz"))==COMMISSION,"commission archive")
    for it in v["evidence"]:
        require(re.fullmatch(r"part-\d{3}\.tar\.xz|parts\.json|checkpoint\.json|checkpoint\.tar\.xz|masks\.xz",
                             it["file"]) is not None,"unexpected evidence")
        b=content("bundles/"+it["file"])
        require(len(b)==it["bytes"] and sha(b)==it["sha256"],"bundle digest "+it["file"])
    state=json.loads(content("audit/instance.json"))
    require(state["online"] and state["temporary_channel_closed"] and not state["shutdown_requested"]
            and state["completed"]==60,"online handoff")
    tests=json.loads(content("audit/final-tests.json"))
    require(all(x["passed"] for x in tests) and sum(x["n"] for x in tests)>=545,"offline tests")
    for where in ("ui-local","ui-public"):
        results=json.loads(content("audit/"+where+"/checks.json"))
        require({x["width"]for x in results}=={390,1392} and
                all(x["viewed"]==90 and not x["errors"] and not x["external"]for x in results),"UI")
    require(not json.loads(content("audit/release-scan.json"))["findings"],"failed release scan")


def build(root,out):
    v=read(root/"audit/verification.json")
    names=nameset(read(root/"bundles/parts.json"),read(root/"cases/frames/selected.json"),v["collisions"])
    tmp=out.with_suffix(".zip.new")
    link=root.resolve()
    with zipfile.ZipFile(tmp,"w",compression=zipfile.ZIP_DEFLATED,compresslevel=6) as arc:
        lines=[]
        for name in sorted(names):
            path=root/name
            require(path.resolve()==link/name and path.is_file() and not path.is_symlink(),"forbidden input")
            b=path.read_bytes()
            require(0<len(b)<128*1024**2,"size")
            if not name.endswith((".xz",".jpg")):
                require(not SECRET.search(b),"unexpected sensitive content "+name)
            lines.append(sha(b)+"  "+name+"\n")
            arc.writestr(name,b)
        arc.writestr(CATALOG,"".join(lines).encode())
    result=verify(tmp)
    tmp.replace(out)
    out.with_suffix(".zip.sha256").write_bytes((result["sha256"]+"  "+out.name+"\n").encode())
    return result


def verify(path):
    code=file_hash(path)
    side=path.with_suffix(".zip.sha256")
    if path.suffix==".zip":
        require(side.read_text(encoding="utf8").strip()==code+"  "+path.name,"zip digest mismatch")
    with zipfile.ZipFile(path) as arc:
        require(all(0<f.file_size<128*1024**2 for f in arc.infolist()) and
                sum(f.file_size for f in arc.infolist())<512*1024**2,"oversized archive")
        meta=json.loads(arc.read("audit/verification.json"))
        pictures=json.loads(arc.read("cases/frames/selected.json"))
        names=nameset(json.loads(arc.read("bundles/parts.json")),pictures,meta["collisions"])
        require(set(arc.namelist())==names|{CATALOG} and len(arc.namelist())==len(names)+1,
                "unexpected members")
        check_parts(meta,arc.read)
        expected=[]
        for name in sorted(names):
            b=arc.read(name)
            expected.append(sha(b)+"  "+name+"\n")
            if name.endswith(".md"):
                markdown(b,names,name)
            if name.endswith(".svg"):
                ET.fromstring(b)
        require(arc.read(CATALOG)=="".join(expected).encode(),"internal SHA-256")
        view=check_stats(arc.read,"summary")
        require(len(view["photos"])==len(pictures),"missing case images")
        for item in pictures.values():
            require(sha(arc.read("cases/frames/"+item["file"]))==item["sha256"],"case JPEG digest")
    return dict(size=path.stat().st_size,sha256=code,files=len(names)+1,formal=60,earlier=30,
                photos=len(pictures))


def reproduce(path,previous,dataset):
    """Rebuild the analysis in isolation, using the sealed inputs but no saved scores table."""
    from tools.experiments.ego_report.evidence import restore
    from . import analysis
    from .cases import choose,frame_requests
    result=verify(path)
    with tempfile.TemporaryDirectory(prefix="rt-",dir=str(path.parent)) as scratch, zipfile.ZipFile(path) as arc:
        root=Path(scratch)
        for info in arc.infolist():
            name=info.filename
            if not (name.startswith(("bundles/","protocol/")) or
                    name in ("audit/commission.json.xz","audit/interruptions.json")):
                continue
            target=root/name
            require(root.resolve() in target.resolve().parents,"bad destination")
            target.parent.mkdir(parents=True,exist_ok=True)
            with target.open("xb") as f:
                f.write(arc.read(info))
        restore(root/"bundles",root/"raw",True)
        analysis.build(root,previous,dataset)
        for name in ("audit/verification.json","summary/dataset.json"):
            actual=read(root/name)
            expected=json.loads(arc.read(name))
            changed=[k for k in sorted(set(actual)|set(expected)) if k not in actual or k not in expected or
                     actual[k]!=expected[k]]
            require(not changed,"independent reanalysis differs for "+name+" "+str(changed))
        data=read(root/"summary/dataset.json")
        selected=choose(data)
        require(selected==json.loads(arc.read("summary/cases.json")) and
                frame_requests(data,selected)==json.loads(arc.read("audit/frames.json")),"examples changed")
        result.update(recomputed=len(data["rows"]),scores=data["verification"]["scores"],
                      paired_comparisons=len(data["tests"]),receipts=data["ops"]["total_calls"],
                      cumulative_cny=data["ops"]["total_cny"],matching_dataset=True)
    return result


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("action",choices=["build","verify","public","reproduce"])
    p.add_argument("root",type=Path)
    p.add_argument("--public",type=Path,default=Path("docs/ego-phase3"))
    p.add_argument("--previous",type=Path)
    p.add_argument("--dataset",type=Path,default=Path("outside/UAV-ON-data"))
    a=p.parse_args()
    out=a.root/"CabinLake-phase3-60.zip"
    if a.action=="public":
        verify_public(a.root,a.public)
    elif a.action=="reproduce":
        if not a.previous:
            p.error("specify the original results with --previous")
        print(json.dumps(reproduce(out,a.previous,a.dataset)))
    else:
        print(json.dumps(build(a.root,out) if a.action=="build" else verify(out)))
