"""Recompute the report in a fresh local scratch directory. No calls to a model or simulator."""
import argparse
from contextlib import redirect_stdout
from io import StringIO
from pathlib import Path
import shutil
from tempfile import TemporaryDirectory

from . import bundle, diagnose, freeze, metrics, online_plan, prepare, routes, sensitivity, visibility
from .common import ARMS, digest, read, save, table, paths, folder
from .release import PHASES, require


def photo_overlap(index,groups):
    pools = {g: {digest([digest((folder(index,k)/("view%d.jpg"%i)).read_bytes()) for i in range(4)])
                 for k in groups[g]} for g in ("tune","main","extra")}
    return dict(distinct_four_frames={g:len(s) for g,s in pools.items()},
                main_tune=len(pools["main"]&pools["tune"]),
                extra_tune=len(pools["extra"]&pools["tune"]),
                main_extra=len(pools["main"]&pools["extra"]))


def verify(root, old, data, public):
    with TemporaryDirectory(prefix="verify-",dir=str(root/"tests")) as scratch:
        out = Path(scratch)
        with redirect_stdout(StringIO()):
            prepare.build(old,out)
        print("rebuilt source and split",flush=True)
        for phase in PHASES:
            supplies = root/"receipts"/phase
            for p in sorted(supplies.glob("*/*/*.json")):
                target = out/p.relative_to(root)
                target.parent.mkdir(parents=True,exist_ok=True)
                shutil.copyfile(p,target)
            record = "protocol/"+phase+"-complete.json"
            shutil.copyfile(root/record,out/record)
        shutil.copyfile(root/"protocol/freeze.json",out/"protocol/freeze.json")
        # Re-evaluate revision choice without preparing any new test or overwriting the freeze.
        meta = read(out/"protocol/manifest.json")
        snapshot = read(out/"protocol/freeze.json")
        targets = {int(t["episode_id"]):t for t in freeze.read_tasks(data,"CabinLake")}
        idx = paths(old)
        overlap = photo_overlap(idx,meta["groups"])
        require(overlap==dict(distinct_four_frames={"main":183,"extra":17,"tune":30},
                              main_tune=0,extra_tune=0,main_extra=0),"duplicate four-view image sets")
        dev=[]
        for phase in PHASES[:-1]:
            ids=meta["groups"]["pilot" if phase=="pilot" else "tune"]
            batch=[freeze.assess(out,phase,idx,targets,ids,a) for a in ARMS]
            dev.extend(batch)
            if phase!="pilot":
                version = read(out/("protocol/"+phase+"-complete.json"))["config"]["version"]
                require(list(freeze.ranking(batch))==snapshot["ranks"][version],"revision scores")
        require(snapshot["rules"]==freeze.RULES and snapshot["version"]=="v3" and
                snapshot["ranks"]["v3"]<=snapshot["ranks"]["v2"],"freeze")
        table(out/"tables/development.csv", dev)
        diagnose.verify_inputs(out,old)
        print("validated revisions and every payload",flush=True)
        routes.reconstruct(old,out)
        with redirect_stdout(StringIO()):
            for dev_only in (True,False):
                metrics.write(out,metrics.evaluate(out,old,data,dev_only),dev_only)
            diagnose.diagnostics(out)
            sensitivity.analyze(out,old,data)
            visibility.audit(out,old,data)
            online_plan.main(out)
            bundle.build(out,old,out/"public.html",False)
            bundle.build(out,old,out/"reports/index.html",True,True)
        checks = {}
        for group in ("audit","tables","reports","protocol"):
            for f in sorted((out/group).rglob("*")):
                if not f.is_file() or f.name.endswith("-complete.json") or f.name=="freeze.json":
                    continue
                rel=f.relative_to(out).as_posix()
                expected=root/rel
                checks[rel]=expected.is_file() and digest(f.read_bytes())==digest(expected.read_bytes())
        checks["public.html"]=digest((out/"public.html").read_bytes())==digest(
            (public/"reports/index.html").read_bytes().replace(b"\r\n",b"\n"))
        failed = [k for k,ok in checks.items() if not ok]
        if failed:
            raise ValueError("reproduction mismatches: "+", ".join(failed[:10]))
        result=dict(checked=len(checks),source_calls=read(out/"audit/source.json")["checked"],
                    completed_calls=read(out/"audit/check.json")["verified"],
                    routes=len(read(out/"audit/routes.json")),paired_rows=len(read(out/"audit/paired.json")),
                    local_assets=sum(k.startswith("reports/gallery/") for k in checks),
                    tables=sum(k.startswith("tables/") for k in checks),new_requests=0,mismatches=failed)
        save(root/"tests/replay.json",result)
        save(root/"tests/split-check.json",overlap)
        print("reproduced",result,flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for key in ("root","old","data","public"):
        p.add_argument(key,type=Path)
    a=p.parse_args()
    verify(a.root,a.old,a.data,a.public)
