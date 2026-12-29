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
from .cohort import jobs
from .compare import ARMS, CONTRASTS, SPLITS
from .report import PUBLIC_TABLES
from .contracts import FLIGHT

BASIC={"阅读指南.md","交互式报告.html","综合研究报告.md","复核说明.md",
       "protocol/实验协议.md","protocol/补测前对照.md","protocol/queue.csv",
       "audit/verification.json","audit/instance.json","audit/frames.json",
       "audit/interruptions.json",
       "audit/release-scan.json","audit/final-tests.json","audit/ui-local/checks.json","audit/ui-public/checks.json",
       "summary/cases.json","summary/dataset.json","cases/frames/selected.json",
       "bundles/parts.json","bundles/checkpoint.json","bundles/checkpoint.tar.xz","bundles/masks.xz"}
PLOTS={"plots/case-%02d.svg"%i for i in range(51)}|{"plots/comparison.svg"}
BASIC|=PLOTS|{"summary/"+x+".csv" for x in (*PUBLIC_TABLES,"attempts","observations","plans")}
PUBLIC=PLOTS|{"tables/"+x+".csv" for x in PUBLIC_TABLES}|{"README.md","研究报告.md","index.html",
                                                      "protocol.md","history.md","queue.csv"}
EXPECTED={x["id"] for x in jobs()}
ALL_IDS={"%s-%02d"%(a,i) for a in ARMS for i in range(51)}
CATALOG="SHA256SUMS.txt"


def nameset(index,pictures,collisions):
    require([p["file"] for p in index]==["part-%03d.tar.xz"%(i+1)for i in range(len(index))],
            "incorrect part order")
    raw=[k for p in index for k in p["jobs"]]
    require(len(raw)==72 and set(raw)==EXPECTED,"incomplete or repeated raw trials")
    require(1<=len(pictures)<=12 and all(re.fullmatch(r"(?:L1|F3)-\d{2}-\d{3}-v[0-3]\.jpg",
            y["file"]) for y in pictures.values()),"unexpected case file")
    return (BASIC|{"bundles/"+p["file"]for p in index}|{"cases/frames/"+y["file"]for y in pictures.values()}
           |({"summary/collisions.csv"} if collisions else set()))


def check_stats(content,directory,public=False):
    f=directory+"/"
    trials=tab(content(f+"trials.csv"))
    groups=tab(content(f+"groups.csv"))
    pairs=tab(content(f+"pairs.csv"))
    require(len(trials)==204 and {x["job_id"] for x in trials}==ALL_IDS and len(groups)==12,"table shape")
    require({x["job_id"] for x in trials if int(x["period"])==4}==EXPECTED,"incorrect study phase")
    require(len(pairs)==510 and {(x["phase"],x["base"],x["arm"],int(x["episode"])) for x in pairs}==
            {(s,a,b,i) for a,b in CONTRASTS for s,ids in SPLITS.items() for i in ids},"pair matrix")
    require({(g["scope"],g["arm"]) for g in groups}=={(s,a) for s in SPLITS for a in ARMS},"group matrix")
    for g in groups:
        items=[x for x in trials if x["arm"]==g["arm"] and int(x["episode"]) in SPLITS[g["scope"]]]
        require(int(g["n"])==len(items),"sample size")
        for metric in ("sr","osr","spl","path_m","wall_s"):
            require(abs(float(g[metric])-sum(float(x[metric]) for x in items)/len(items))<1e-6,
                    "different mean "+metric)
        for a,b in (("success","sr"),("collisions","collision"),("calls_total","vlm_calls"),
                    ("proposal_calls_total","proposal_calls"),("verifier_calls_total","verifier_calls")):
            require(int(g[a])==sum(int(x[b]) for x in items),"total "+a)
    viewer=packet(content("index.html" if public else "交互式报告.html"))
    require(viewer["audit"]["verified"]==72 and not viewer["preliminary"] and
            {x["job_id"] for x in viewer["rows"]}==set(viewer["tracks"])==ALL_IDS and
            len(viewer["subjects"])==51 and len(viewer["tests"])==15,"unexpected HTML payload")
    require((not viewer["photos"])==public,"unexpected photo policy")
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
    require(v["verified"]==72 and v["ops"]["completed"]==72 and v["ops"]["total_cny"]<=10,
            "wrong audit status")
    require(v["revision"]==FLIGHT and sha(content("summary/dataset.json"))==v["dataset"],"sealed output")
    for it in v["evidence"]:
        require(re.fullmatch(r"part-\d{3}\.tar\.xz|parts\.json|checkpoint\.json|checkpoint\.tar\.xz|masks\.xz",
                             it["file"]) is not None,"unexpected evidence")
        b=content("bundles/"+it["file"])
        require(len(b)==it["bytes"] and sha(b)==it["sha256"],"bundle digest "+it["file"])
    state=json.loads(content("audit/instance.json"))
    require(state["temporary_channel_closed"] and state["completed"]==72 and
            state["backup_verified"] and state["shutdown_requested"] and
            state["command"]=="/usr/bin/shutdown" and state["dispatched"] and
            state["elapsed_seconds"]<=48*3600 and state["storage_preserved_requested"],
            "incomplete handoff")
    require(state["ssh_checks"] and all(s in ("unreachable","offline","refused","timeout")
            for s in state["ssh_checks"]),"instance reachability after shutdown")
    tests=json.loads(content("audit/final-tests.json"))
    require(all(x["passed"] for x in tests) and sum(x["n"] for x in tests)>=578,"offline tests")
    for where in ("ui-local","ui-public"):
        results=json.loads(content("audit/"+where+"/checks.json"))
        require({x["width"]for x in results}=={390,1392} and
                all(x["viewed"]==204 and not x["errors"] and not x["external"]for x in results),"UI")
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
    return dict(size=path.stat().st_size,sha256=code,files=len(names)+1,formal=72,earlier=132,
                photos=len(pictures))


def reproduce(path,original,phase3,dataset):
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
                    name=="audit/interruptions.json"):
                continue
            target=root/name
            require(root.resolve() in target.resolve().parents,"bad destination")
            target.parent.mkdir(parents=True,exist_ok=True)
            with target.open("xb") as f:
                f.write(arc.read(info))
        restore(root/"bundles",root/"raw",True)
        analysis.build(root,original,phase3,dataset)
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
    p.add_argument("action",choices=("public","build","verify","reproduce"))
    p.add_argument("root",type=Path)
    p.add_argument("--public",type=Path,default=Path("docs/ego-phase4"))
    p.add_argument("--original",type=Path,default=Path("../ego-full-results"))
    p.add_argument("--phase3",type=Path,default=Path("../ego-phase3-results"))
    p.add_argument("--dataset",type=Path,default=Path("outside/UAV-ON-data"))
    a=p.parse_args()
    path=a.root/"CabinLake-phase4-72.zip"
    if a.action=="public":
        verify_public(a.root,a.public)
    elif a.action=="build":
        verify_public(a.root,a.public)
        print(json.dumps(build(a.root,path)))
    elif a.action=="verify":
        print(json.dumps(verify(path)))
    else:
        print(json.dumps(reproduce(path,a.original,a.phase3,a.dataset)))
