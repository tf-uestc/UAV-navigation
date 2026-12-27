"""Package a network-free two-round report with trace exploration and paired diagnostics."""
import argparse
import json
import math
from pathlib import Path

import numpy as np

from . import synthetic as sim
from .closed_summary import receipt
from .summarize import OUT, METRICS, ROOT, read


def compact(rows, keys):
    return [[r.get(k) for k in keys.split()] for r in rows]


def track(r):
    boxes,yaw,noise = sim.scene(r["key"],r["family"])
    points = [[0,0]]
    for i,(x,y,a,_,seq) in enumerate(r["trace"]):
        moved = False
        for c in seq:
            if c!="F":
                a += (1 if c=="L" else -1)*math.pi/12
                continue
            z = np.zeros(2)
            if not moved and r["noisy"]:
                turn, jitter = noise[i]
                a += jitter
                z = .4*np.array([math.cos(turn),math.sin(turn)])
            moved = True
            x += 5*math.cos(a)+z[0]
            y += 5*math.sin(a)+z[1]
            if len(points)<=r["forward"]:
                points.append([round(float(x),3),round(float(y),3)])
    if len(points)!=r["forward"]+1:
        raise ValueError("polyline incomplete")
    return dict(line=points,stops=[[round(x,3),round(y,3),s] for x,y,_,s,c in r["trace"]],
                **{k:r[k] for k in ("key","family","arm","noisy","fraction","new","hidden","scans",
                                       "actions","forward","looks","near","contact")})


def load(name):
    return read(METRICS/(name+".json"))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--draft",action="store_true",help="exercise the interface only with smoke data")
    args=p.parse_args()
    legacy=read(ROOT/"reports/tables.json")
    history=[r for r in legacy["history"] if r["group"]=="A4"]
    if len(history)!=51 or sum(int(r["sr"]) for r in history)!=11:
        raise ValueError("wrong first-round archive")
    refs={r["key"]:r for r in load("terminal-opportunity")}
    terminals=[]
    for r in load("terminals"):
        key=r["key"]
        d=r["decisions"]
        a,b=d["B9"]["audit"],d["B10"]["audit"]
        terminals.append([int(key),r["causes"],r["budget"],refs[key]["reason"],a and a["heavy"],b and b["heavy"],
                          a and a["commands"]!=b["commands"]])
    scans=load("scans")
    choice={(r["key"],r["group"],r["step"]):r for r in load("guard")}
    for r in scans:
        b=choice[r["key"],r["group"],r["step"]]
        r["b11"]=b.get("heavy")
    root=OUT/("preview" if args.draft else "reports")
    root.mkdir(exist_ok=True)
    if args.draft:
        raw=receipt(OUT/"pilot/paired.json.gz")
    else:
        raw=receipt(OUT/"checks/paired.json.gz")
    paths=[track(r) for r in raw["rows"]]
    maps={r["key"]:sim.scene(r["key"],r["family"])[0].round(3).tolist() for r in paths[::8]}
    obj=dict(history=compact(history,"episode name split sr reason"),terminal=sorted(terminals),
             scans=compact(scans,"key group step split offset pre_type post_type B9_heavy B10_heavy b11 pre_free_m2 post_free_m2 sensor_only paid"),
             time=load("timing"),verify=[r for r in load("verification") if r["stratum"]=="all"],
             traces=paths,maps=maps,stats=[] if args.draft else [r for r in load("closed-stats") if r["family"]=="all"],
             edge=[] if args.draft else [r for r in load("edge-stats") if r["family"]=="all"],
             power=compact(load("discordant"),"wins losses exact_p"),draft=args.draft)
    template=Path(__file__).with_name("dashboard.html").read_text(encoding="utf8")
    encoded=json.dumps(obj,ensure_ascii=False,separators=(",",":"),allow_nan=False).replace("<",r"\u003c")
    html=template.replace("<!--DATA-->",encoded)
    (root/"index.html").write_text(html,encoding="utf8")
    print(root,len(html.encode()),len(paths))


if __name__=="__main__":
    main()
