"""Deterministic retrospective selection. Examples illustrate outcomes; inference uses all tasks."""
from pathlib import Path
import argparse
import base64
import json
from collections import defaultdict

from tools.experiments.ego_report.audit import read,require
from tools.experiments.ego_report.evidence import atomic, file_hash
from .figures import ARMS, label
from .measures import HEADS


def describe(a,b):
    def field(x):
        return (f'{ARMS[x["arm"]]}{label(x) if x["sr"] else "因"+label(x)+"结束"}，'
                f'最近距目标 {x["closest_m"]:.1f} 米，发生 {x["unknown_plans"]} 次未知空间拒绝')
    text=field(a)+"。"+field(b)+"。"
    if b["collision"]:
        return text+"对比组发生碰撞，即使规划拒绝更少，也不能据此认定更安全。"
    if b["planner_end"]<a["planner_end"] and not b["sr"]:
        return text+"原来的规划中止消失，但本次仍未完成任务。"
    if b["sr"] and b["start_inside"]:
        return text+"本次起点已在 20 米内，此例主要检验识别和停止。"
    if a["sr"] and not b["sr"]:
        return text+"本题丢失了原有成功，说明只报告新增成功会高估收益。"
    if not a["sr"] and b["sr"]:
        return text+"这是一次同题得分翻转，途中观察与决策也可能已发生变化。"
    if b["osr"] and not b["sr"]:
        return text+"到过范围内，但未满足成功条件。"
    return text+"两次轨迹来自独立运行，不能当作沿同一路线的单传感器回放。"


def choose(data):
    pairs={x["job_id"]:x for x in data["rows"]}
    def expand(types):
        return [(pairs["%s-%02d"%(l,i)],pairs["%s-%02d"%(r,i)])
                for i in sorted(map(int,data["subjects"])) for l,r in types]
    same=expand([("F1","L1"),("F3","L3")])
    earlier=expand([("P1","F1"),("P3","F3")])
    prompts=expand([("F1","F3"),("L1","L3")])
    out=[]
    selected={25,46}  # First two tasks in the frozen queue. Use their first decision as a matched example.
    def pick(title,options,condition,score):
        options=[(a,b) for a,b in options if a["episode"] not in selected and condition(a,b)]
        if not options:
            return
        a,b=max(options,key=lambda p:score(*p))
        selected.add(a["episode"])
        out.append(dict(episode=a["episode"],topic=title,a=a["arm"],b=b["arm"],
                        text=describe(a,b)))
    fewer=lambda a,b:a["unknown_plans"]-b["unknown_plans"]
    pick("雷达新增成功",same,lambda a,b:b["sr"]>a["sr"],fewer)
    pick("雷达丢失成功",same,lambda a,b:b["sr"]<a["sr"],lambda a,b:b["dts"]-a["dts"])
    pick("碰撞复核",same,lambda a,b:b["collision"] or a["collision"],lambda a,b:b["collision"])
    pick("修复后成功",earlier,lambda a,b:b["sr"]>a["sr"],lambda a,b:a["end_error_m"]-b["end_error_m"])
    pick("拒绝减少仍失败",same,lambda a,b:not b["sr"] and fewer(a,b)>0,fewer)
    pick("提示差异",prompts,lambda a,b:a["sr"]!=b["sr"],lambda a,b:abs(a["dts"]-b["dts"]))
    pick("中止原因改变",earlier,lambda a,b:a["planner_end"] and not b["planner_end"] and not b["sr"],
         lambda a,b:a["timeouts"]+a["outside_limits"])
    pick("进入却未成功",same,lambda a,b:b["missed"],lambda a,b:-b["closest_m"])
    pick("轨迹估计差异",earlier,lambda a,b:True,lambda a,b:a["end_error_m"]-b["end_error_m"])
    if len(out)<4:
        pick("探索距离差异",same,lambda a,b:True,lambda a,b:abs(a["path_m"]-b["path_m"]))
    anchor=dict(episode=25,topic="首选与探索方向",a="F1",b="L1",
                text="四组在第一个观察点都选了探索增益最高的 A。到第二次主观察时，均比起点离目标远约 5 米。四组都用完里程，未曾进入范围。")
    review=dict(episode=46,topic="相同提议，不同复核",a="F1",b="L1",
                text="四组首次提议都选了 A，都未报告篷布。只有 P1 加雷达组的独立复核在前视图中检出篷布，控制器随后改为接近目标，最终在距目标 10.82 米处成功停止。其余三组飞向探索点 A。模型没有看到点云，不能把这次复核差异解释成雷达识别了目标。")
    return [review]+out[:4]+[anchor]


def frame_requests(data,cases):
    """Retain a single, unmodified task view per illustrated new flight, at most twelve."""
    groups=defaultdict(list)
    for s in data["steps"]:
        if s["arm"] in HEADS and s["issued"]:
            groups[s["job_id"]].append(s)
    selected=[]
    for case in cases:
        for k in (case["a"],case["b"]):
            job="%s-%02d"%(k,case["episode"])
            if not groups[job]:
                continue
            ready=[x for x in groups[job] if x["verified"] and x.get("view") in range(4)]
            aligned=case["episode"] in (25,46)
            if aligned:
                step=next(x for x in groups[job] if x["step"]=="step-000")
                view=0 if case["episode"]==46 else 2
            else:
                step=(ready or groups[job])[-1]
                view=int(step["view"]) if ready else 0
            req="%s/%s/%d"%(job,step["step"].split("-")[1],view)
            selected.append(dict(request=req,job=job,episode=case["episode"],arm=k,view=view,
                                 step=step["step"],when=step["capture_s"],aligned=aligned,
                                 verified=bool(step["verified"] and step.get("view")==view),
                                 distance=step["d0_m"],action=step["action"]))
    require(1<=len(selected)<=12 and len({s["request"] for s in selected})==len(selected),
            "frame count or duplicates")
    return selected


def local_frames(root,items):
    folder=root/"cases"/"frames"
    checks=read(folder/"selected.json")
    require(set(checks)=={q["request"] for q in items},"unexpected photo count")
    result=[]
    for row in items:
        meta=checks[row["request"]]
        file=folder/meta["file"]
        require(file.resolve().parent==folder.resolve() and file_hash(file)==meta["sha256"],"image changed")
        photo="data:image/jpeg;base64,"+base64.b64encode(file.read_bytes()).decode()
        result.append(dict(row,src=photo))
    return result


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("dest",type=Path)
    args=p.parse_args()
    d=read(args.dest/"summary"/"dataset.json")
    examples=choose(d)
    frames=frame_requests(d,examples)
    atomic(args.dest/"summary"/"cases.json",examples)
    atomic(args.dest/"audit"/"frames.json",frames)
    print(" ".join(r["request"] for r in frames))
