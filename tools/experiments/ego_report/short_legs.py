"""Offline diagnosis of timeouts. A planner request is not a mission or an action."""
import math
from statistics import median
from .planner_trace import accepted, digest

BINS = ((0.,.20,"不足 20"),(.20,.30,"20 至不足 30"),(.30,.50,"30 至不足 50"),(.50,math.inf,"至少 50"))


def stable_slots(intervals, t):
    # Journal is opened just after attempt directory creation. Omit a one-second
    # margin around each change rather than guessing the order across clocks.
    return next((n for a,b,n in intervals if a+1 <= t < b-1),0)


def requests(row, folder, events, start, evidence, intervals):
    if evidence is not None:
        if (digest((folder/"events.jsonl").read_bytes()) != evidence["events"] or
             [g for g,_ in evidence["counted"]] != accepted(events) or
             any(type(n)!=int or n<0 for _,n in evidence["counted"])):
            raise ValueError("planner and controller logs disagree")
    hits = dict(evidence["counted"]) if evidence is not None else {}
    stamp = int(folder.name.split("-")[1])/1.e9
    results = []
    leg = None
    acknowledgements = set(accepted(events))
    for x in events:
        if x["event"]=="local_goal":
            leg=x
        if x["event"]!="plan":
            continue
        if not leg:
            raise ValueError("missing local goal")
        length=math.dist(leg["start"],leg["goal"])
        submit=stamp+x["s"]-x["ms"]/1000
        results.append(dict(job_id=row["job_id"],episode=row["episode"],arm=row["arm"],
            t=max(0.,x["s"]-start),goal=x["goal"],ok=int(x["ok"]),ms=x["ms"],reason=x.get("reason",""),
            local_leg_m=length,to_route_vertex=int(math.dist(leg["goal"],leg["destination"])<1.e-6),
            generation=leg["generation"],ack=int(x["goal"] in acknowledgements),
            close_messages=hits.get(x["goal"]),prior_ok=results[-1]["ok"] if results else None,
            stable_slots=stable_slots(intervals,submit),terminal_timeout=0))
    if len(results)!=len({q["goal"] for q in results}):
        raise ValueError("duplicate plan id")
    if row["detail"]=="planner_timeout":
        if not results or results[-1]["reason"]!="planner_timeout":
            raise ValueError("inconsistent timeout")
        results[-1]["terminal_timeout"]=1
    return results


def breakdown(plans, arms):
    def summary(arm,group,band,v):
        timeouts=[p for p in v if p["reason"]=="planner_timeout"]
        near=[p for p in v if p["close_messages"]]
        return dict(arm=arm,group=group,band=band,requests=len(v),ok=sum(p["ok"] for p in v),
            timed_out=len(timeouts),timeout_rate=len(timeouts)/len(v) if v else None,
            terminal=sum(p["terminal_timeout"] for p in v),affected=len({p["job_id"] for p in timeouts}),
            near=len(near),near_timeout=sum(bool(p["close_messages"]) for p in timeouts),
            checks=sum(p["ack"] for p in v),message_rows=sum(p["close_messages"] is not None for p in v))
    rows=[]
    for arm in ["all"]+list(arms):
        v=[p for p in plans if arm=="all" or p["arm"]==arm]
        rows.append(summary(arm,"overall","all",v))
        for a,b,name in BINS:
            rows.append(summary(arm,"length_cm",name,[p for p in v if a<=p["local_leg_m"]<b]))
        for slots in range(4):
            rows.append(summary(arm,"slots",slots,[p for p in v if p["stable_slots"]==slots]))
    return rows


def interpretation(plans, rows):
    timed=[p for p in plans if p["reason"]=="planner_timeout"]
    if not timed or not all(p["close_messages"] is not None for p in timed):
        return {}
    overall=rows[0]
    legs=[p["local_leg_m"]*100 for p in timed]
    min_log=min(p["close_messages"] for p in timed)
    prefix=[p for p in timed if p["prior_ok"] and p["to_route_vertex"]]
    other=overall["near"]-overall["near_timeout"]
    text=[
        f"五个连续组共发出 {len(plans):,} 次局部规划请求，{len(timed)} 次等首条样条超过 8 秒，涉及 {overall['affected']} 个回合。"
        f"其中 {overall['terminal']} 个回合以这项超时结束。每次超时不一定结束飞行。",
        f"这些超时请求在拆分航段时只剩 {min(legs):.2f} 至 {max(legs):.2f} 厘米，中位数为 {median(legs):.2f} 厘米。"
        f"其中 {len(prefix)} 次直接指向当前路线的一个折点或终点，且上一次规划已给出样条。这里的距离指本段还需移动多远，与距搜索目标多远无关。",
        f"导航层把 18 厘米以内视为到达。当前 EGO 实现在内部起点与局部目标相距不足 20 厘米时返回失败，状态机又会尝试生成轨迹。"
        f"按接收顺序匹配 C++ 日志，{overall['near_timeout']}/{len(timed)} 次超时都出现了 Close to goal，"
        f"每次超时至少记录 {min_log} 条。另有 {other} 次未以超时结束的请求也出现过该提示。",
        "上层拆段与 EGO 求解使用不同时刻的位置，前者略大于 20 厘米也可能触发内部保护。"
        "短段交接是优先排查项。只凭这批日志无法估计修复后会多成功几题。"
    ]
    return dict(text=text,overall=overall,bands=[r for r in rows if r["arm"]=="all" and r["group"]=="length_cm"],
                loads=[r for r in rows if r["arm"]=="all" and r["group"]=="slots"])
