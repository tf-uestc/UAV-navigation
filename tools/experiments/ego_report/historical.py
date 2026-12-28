"""Read and rescore the existing A4 receipts. Never invoke a simulator or model."""
import argparse
import math
from pathlib import Path

from benchmarks.replay.dataset import catalog, rows
from benchmarks.uav_on.evaluator import evaluate
from .audit import RADIUS, closest, goals, enu, read, require, write_csv, sha
from .evidence import atomic


def baseline(workspace,dataset):
    audit=workspace/"adaptive-navigation-results/diagnostics/episodes.csv"
    old={r["episode_id"]:r for r in rows(audit) if r["group"]=="A4"}
    require(set(old)==set(map(str,range(51))),"wrong comparison set")
    result=[]
    for ep in catalog(workspace,dataset):
        if ep.group!="A4":
            continue
        prior=old[ep.key]
        source=ep.folder/"actions.json"
        trace=read(source)
        row,_=evaluate(ep.task,trace,prior["reason"])
        for key in ("sr","osr","spl","collision","path_m","dts","steps"):
            require(math.isclose(row[key],float(prior[key]),abs_tol=.0001),
                    "historical comparison changed "+ep.key+" "+key)
        targets=goals(ep.task)
        distances=[closest(x["ned"],targets) for x in trace]
        length=sum(math.dist(x["ned"],y["ned"]) for x,y in zip(trace[1:],trace))
        shortest=ep.task["info"]["geodesic_distance"]
        row["prior_osr"]=row.pop("osr")
        row["prior_spl"]=row.pop("spl")
        row.update(job_id="fixed-%02d"%int(ep.key),arm="A4-fixed",episode=int(ep.key),
                   name=prior["name"],source=prior["source"],size=prior["size"],split=prior["split"],
                   closest_m=min(distances),osr=int(min(distances)<=RADIUS),
                   spl=row["sr"]*shortest/max(shortest,length),task_m=shortest,
                   dts=distances[-1],path_m=length,start_m=distances[0],
                   wall_s=float(prior["elapsed_s"]),surveys=int(prior["observations"]),
                   vlm_calls=int(prior["calls"]),cost_cny=float(prior["estimated_cny"]),
                   coverage_m2=float(prior["coverage"]),revisits=int(prior["revisits"]),
                   sha256=sha(source.read_bytes()))
        result.append((row,[[i,*enu(x["ned"])] for i,x in enumerate(trace)]))
    require(len(result)==51 and len({x["episode"] for x,_ in result})==51,"historical coverage")
    return sorted(result,key=lambda v:v[0]["episode"])


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("workspace",type=Path)
    p.add_argument("dataset",type=Path)
    p.add_argument("out",type=Path)
    a=p.parse_args()
    data=baseline(a.workspace,a.dataset)
    a.out.mkdir(parents=True,exist_ok=True)
    series=[x for x,_ in data]
    write_csv(a.out/"historical.csv",series)
    atomic(a.out/"historical.json",{row["episode"]:path for row,path in data})
    print({k:round(sum(x[k] for x in series),6) for k in
           ("sr","osr","prior_osr","spl","prior_spl","collision","path_m","vlm_calls","cost_cny")})


if __name__=="__main__":
    main()
