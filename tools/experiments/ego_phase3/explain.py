"""Shared, unit-labelled summaries for the Chinese report and offline viewer."""
from collections import Counter

from tools.experiments.ego_report.audit import require
from .figures import ARMS, NAMES
from .measures import HEADS


def ids(v):
    return "、".join(f"#{x:02d}" for x in v) or "无"


def pct(v,n=1):
    return f"{100*v:.{n}f}%" if v is not None else "—"


def num(v,n=2):
    return f"{v:.{n}f}" if v is not None else "—"


def points(v):
    return f"{100*v:+.1f} 个百分点" if v else "0 个百分点"


def ci(values,factor=100,places=1):
    return "［"+", ".join(f"{v*factor:+.{places}f}" for v in values)+"］"


def join(g,field,keys=HEADS):
    return "、".join(str(g[k][field]) for k in keys)


def repairs(d):
    trial={x["run"]:x for x in d["diagnostics"]}
    proof=trial["s14"]
    laser=next(x for x in proof["events"] if x["event"]=="lidar_summary")
    fails=Counter(x["reason"] for x in trial.values() if not x["passed"])
    return [
      "原分支已修正模拟磁偏角和地图坐标配准，改用了带加减速段的短程轨迹，并区分普通到达与跟踪后停稳。复验中仍出现制动未完就要求再次规划不足 20 厘米的短段。",
      "本次保留 20 厘米最小请求距离、0.55 米跟踪上限、0.35 米障碍膨胀和未知空间检查。调整合格短段的制动起点。EGO 在已跟踪轨迹的末端最多留 0.30 秒观察制动，仍检查地图和占据，不能直接宣告到达。仅已跟踪到原端点且取得实际进展的航段可用 25 厘米停稳范围。其余沿用 18 厘米。",
      "四视图拍摄时若机体移动或转角过大，则丢弃该组并短暂等待后重新采集。补记了截短航段制动后已在普通到达范围内的顶点，清理逻辑只处理本次仿真目录下的遗留网关。",
      "雷达回波在传感器局部坐标系读取，按采样时间匹配里程计，再进入 EGO 地图。没有回波的方向不能直接判为空闲。每次移图后至少要有三帧独立融合回执，雷达失效不会静默改用纯深度。",
      "原雷达每秒 75,000 个方向的三路测试两次触发跟踪偏差保护，出错航段仿真时间比约为 0.72。将采样方向降到每秒 37,500，保留 25 线、每秒 10 转、近全周水平视野及上下各 24°。最终混合三路和全雷达三路均完成了两段轨迹与约 90° 转向。负载仍可能影响轨迹跟踪。",
      f'最终折返测试的仿真实测闭合误差为 {proof["world_return_m"]:.3f} 米，五次航向误差最大 {max(map(abs,proof["errors_deg"])):.2f}°，六个顶点停稳残差最大 {max(proof["gaps"]):.3f} 米。EGO 确认融合 {laser["fused"]:,} 帧。',
      f'联调共保留 {len(trial)} 条非计分启动记录，其中 {len(trial)-sum(fails.values())} 条通过，{sum(fails.values())} 条未通过。未通过项包括端口和隔离检查、飞行跟踪保护、采集不稳、冒烟判据未满足及 {fails["VK_ERROR_DEVICE_LOST"]} 次 Vulkan 设备丢失。没有调用模型，不参与成功率。']


def synopsis(d):
    g=d["groups"]
    tests=d["tests"]
    require(len(tests)==8 and all(t["n"]==15 for t in tests),"incomplete comparisons")
    outcomes=[t for t in tests if t["phase"]=="lidar"]
    p1,p3=outcomes
    strongest=max(g[k]["success"] for k in HEADS)
    leaders=[k for k in HEADS if g[k]["success"]==strongest]
    names="、".join(ARMS[k] for k in leaders)
    top=f'{names}'+("并列领先" if len(leaders)>1 else "领先")+f'，完成 {strongest}/15 题（{strongest/15:.2%}）。'
    changed=(f'加雷达后，P1 从 {g["F1"]["success"]} 题变为 {g["L1"]["success"]} 题，'
             f'P3 从 {g["F3"]["success"]} 题变为 {g["L3"]["success"]} 题。')
    evidence=("两项雷达比较经校正后均未达到 0.05 显著性水平。"
              if all(t["p_holm"]>=.05 for t in outcomes) else
              "至少一项雷达配对比较经校正后达到 0.05 显著性水平。结论限于入选任务。")
    def total(keys,k):
        return sum(g[a][k] for a in keys)
    hist=("P1","P3")
    depth=("F1","F3")
    laser=("L1","L3")
    if total(depth,"success")==total(laser,"success"):
        changed=f'合并两种提示统计，纯深度和加雷达各成功 {total(laser,"success")}/30 回合。'
    def rate(arms):
        return pct(total(arms,"unknown_plans_total")/total(arms,"plans_total"),2)
    first=(f'原 P1 与 P3 在同题上共 {total(hist,"planner_end")} 次因规划问题中止，'
           f'修复后纯深度组为 {total(depth,"planner_end")} 次。两次比较各含 30 次执行，对应 15 道题。')
    second=(f'纯深度组有 {total(depth,"unknown_plans_total")}/{total(depth,"plans_total")} 次未知空间拒绝，'
            f'加入雷达后为 {total(laser,"unknown_plans_total")}/{total(laser,"plans_total")} 次。'
            '每次请求包含不同位置与观察历史。')
    third=(f'P1 加雷达新增 {p1["wins"]} 题、丢失 {p1["losses"]} 题。'
           f'P3 新增 {p3["wins"]} 题、丢失 {p3["losses"]} 题。'+evidence)
    cards=[["修复前后的规划中止",f'{total(hist,"planner_end")} → {total(depth,"planner_end")} 次',first],
           ["雷达与未知拒绝率",rate(depth)+" → "+rate(laser),second],
           ["加入雷达的净成功变化",f'P1 {p1["wins"]-p1["losses"]:+d}　P3 {p3["wins"]-p3["losses"]:+d}',third]]
    outside={r["arm"]:r for r in d["subsets"] if r["subset"]=="initial_outside"}
    near=next(r["episodes"] for r in d["subsets"] if r["subset"]=="initial_near")
    sensitivity=(f'按规定的起点位置，{ids(near)} 已在 20 米内。去掉这两题后，剩余 {outside["F1"]["n"]} 题里，'
                 f'F1、L1、F3、L3 分别成功 {join(outside,"success")} 题。这里只检查结论对样本构成是否敏感，不改正式分数。')
    return dict(lead=top+changed,findings=cards,sensitivity=sensitivity,repairs=repairs(d),
                leaders=leaders,evidence=evidence)


def transitions(d,base,k):
    src={r["episode"]:r for r in d["rows"] if r["arm"]==base}
    dest={r["episode"]:r for r in d["rows"] if r["arm"]==k}
    return [dict(base=base,arm=k,episode=i,name=NAMES[i],previous=src[i]["failure"],
                 previous_detail=src[i]["detail"],new=dest[i]["failure"],new_detail=dest[i]["detail"],
                 entered=dest[i]["osr"],success=dest[i]["sr"],old_unknown=src[i]["unknown_plans"],
                 new_unknown=dest[i]["unknown_plans"]) for i in sorted(src)]


def resolution(d,base,k):
    t=transitions(d,base,k)
    lost=[x for x in t if x["previous"]=="planner" and x["new"]!="planner"]
    non=Counter(x["new"] for x in lost if not x["success"])
    label={"limit":"超限","wrong_stop":"区外停止","collision":"碰撞","no_site":"无选点",
           "invalid_reply":"回复无效","repeat":"重复","other":"其他"}
    text="、".join(f"{n} 题{label.get(c,c)}" for c,n in non.most_common())
    summary=f'{ARMS[base]}对照{ARMS[k]}，共有 {len(lost)} 题从规划中止变为其他终局，其中 {sum(x["success"] for x in lost)} 题成功'
    return summary+("，另有 "+text if text else "")+"。"
