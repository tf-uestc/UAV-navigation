"""Render the paired Gazebo flight results from saved independent grades."""
import argparse
import json
from pathlib import Path
from statistics import median


def load(path):
    return json.loads(path.read_text(encoding="utf-8"))


def metric(rows, field):
    values = [row[field] for row in rows if row.get(field) is not None]
    return ("%g" % round(median(values),2)) if values else "—"


def reason(folder, grade):
    flightfile = folder/"run"/"flight.json"
    flight = load(flightfile) if flightfile.exists() else {}
    why = []
    for step in flight.get("steps",[]):
        for _, phase, result in step.get("confirmations",[]):
            if phase=="FAILED" and result:
                why.append(result)
        if step.get("standoff_candidates")==[]:
            why.append("退让候选为零")
        for leg in step.get("transit",[]):
            if leg[1]=="FAILED":
                why.append(leg[2] or "航段失败")
    if grade["passed"]:
        details = "，".join(dict.fromkeys(str(x) for x in why if x))
        return "通过（曾出现 "+details+"）" if details else "通过"
    if grade["checks"].get("inspected_requested_room") is False:
        why.append("未从无遮挡位置查验指定房间")
    elif grade["checks"].get("correct_room") is False:
        why.append("未取得正确房间的有效观察")
    if grade["checks"].get("no_false_success") is False:
        why.append("误报找到目标")
    why.append(grade.get("failure") or grade["outcome"])
    labels={"observation_too_close":"识别时距离过近","no_reachable_unobserved_view":"可达待观察位置耗尽",
            "time_budget_unconfirmed":"时间预算用尽","view_budget_unconfirmed":"视点预算用尽",
            "initial_target_unconfirmed":"首次检测未确认目标","invalid_target_depth":"目标深度无效"}
    return "，".join(dict.fromkeys(str(labels.get(x,x)).replace("|","/").replace("\n"," ") for x in why if x))


def render(batch, audit):
    manifest=load(batch/"manifest.json")
    cases=manifest["cases"]
    result=[]
    for case in cases:
        folder=batch/case["id"]
        if (folder/"independent-grade.json").exists():
            grade=load(folder/"independent-grade.json")
            flight_file = folder / "run" / "flight.json"
            flight = load(flight_file) if flight_file.is_file() else {}
            matched = any(step.get("target_observed") for step in flight.get("steps", []))
            result.append(dict(**grade,case=case,explanation=reason(folder,grade),matched_at_station=matched))
    if len(result)!=audit["graded"] or audit["commit"]!=manifest["commit"]:
        raise ValueError("paired audit and independent grade inputs changed")
    state="全部完成" if len(result)==len(cases) else "进行中"
    kinds=dict(single="单门",dual="双门",absent="指定房间目标缺席")
    lines=["# 相邻房间成对飞行结果","",
           f"固定提交 `{manifest['commit'][:7]}`，{state}，已有 {len(result)}/{len(cases)} 轮独立评分。"
           f"指令预解析共发生 {audit['shared_instruction_api_attempts']} 次云端请求，由两组共享。",
           "","## 分场景结果","",
           "耗时和路程为该组已评分轮次的中位数。耗时取任务日志的 elapsed_s，涵盖搜索、等待及落地。仿真器启动另计。首门正确列给出已进入房间的轮次中第一次选对的数量。API 列使用每次飞行自身的请求总数。",
           "","| 场景 | 组别 | 完成任务/已评分 | 首门正确/已进门 | 飞行秒 | 路程米 | API 次数 |",
           "|---|---|---:|---:|---:|---:|---:|"]
    for kind in (*kinds,"all"):
        for arm in ("A","B"):
            rows=[g for g in result if (kind=="all" or g["kind"]==kind) and g["case"]["arm"]==arm]
            attempted=[g for g in rows if g["first_entry_correct"] is not None]
            passed=sum(g["passed"] for g in rows)
            first=sum(g["first_entry_correct"] is True for g in attempted)
            lines.append(f"| {kinds.get(kind,'合计')} | {arm} | {passed}/{len(rows)} | {first}/{len(attempted)} | "
                         f"{metric(rows,'seconds')} | {metric(rows,'path_m')} | {metric(rows,'api_attempts')} |")
    lines.extend([
        "", "## 正例从进门到停靠", "",
        "每列均以本组已评分的目标在场任务为分母。首次进对门取自 Gazebo 轨迹，"
        "观察站确认取自当站身份复核，终点完成取自任务状态，整轮通过还须满足独立评分的全部条件。",
        "", "| 组别 | 正例轮数 | 起飞 | 首次进对门 | 至少一个观察站确认目标 | 完成终点观测 | 安全落地 | 整轮通过 |",
        "|---|---:|---:|---:|---:|---:|---:|---:|",
    ])
    for arm in ("A", "B"):
        present = [g for g in result if g["kind"] != "absent" and g["case"]["arm"] == arm]
        checks = [g["checks"] for g in present]
        counts = [
            len(present), sum(bool(c["takeoff"]) for c in checks),
            sum(g["first_entry_correct"] is True for g in present),
            sum(g["matched_at_station"] for g in present),
            sum(bool(c["found"]) for c in checks),
            sum(bool(c["landed"] and c["no_collision"]) for c in checks),
            sum(g["passed"] for g in present),
        ]
        lines.append("| " + arm + " | " + " | ".join(map(str, counts)) + " |")
    short_moves = []
    for case_id, events in audit.get("planning_timeouts", {}).items():
        for event in events:
            if event.get("step_m", 1.) < .20 and event.get("matching_close_to_goal_lines", 0):
                short_moves.append(f"{case_id}（{event['step_m']:.3f} 米）")
    if short_moves:
        lines.extend(["", "以下终点或航段规划超时，同时留下了小于 0.20 米的授权位移和目标坐标匹配的 EGO 短距离拒绝日志。"
                      + "、".join(short_moves) + "。"])
    if audit["pairs"]:
        summary=audit["groups"]["all"]
        grouped=summary["outcomes"]
        lines+=["","## 同布局成对比较","",
                "已有 %d 对同时评分。两组都通过 %d 对，仅 A 通过 %d 对，仅 B 通过 %d 对，两组都未通过 %d 对。"
                %(len(audit["pairs"]),*(grouped.get(k,0) for k in ("both","A_only","B_only","neither")))]
        positions=[p["first_view_gazebo_body_separation_m"] for p in audit["pairs"]
                   if p.get("first_view_gazebo_body_separation_m") is not None]
        headings=[p["first_view_optical_yaw_difference_deg"] for p in audit["pairs"]
                  if p.get("first_view_optical_yaw_difference_deg") is not None]
        if positions and headings:
            lines.append("在可对齐首张图像与 Gazebo 轨迹的 %d 对中，首张采集时刻的机体三维位置差"
                         "中位数 %.3f 米、最大 %.3f 米，光轴航向差最大 %.2f°。全流程仿真配对固定布局与指令，"
                         "每次飞行独立采图。" % (len(positions),median(positions),max(positions),max(headings)))
        paired=summary["median_delta_when_both_passed"]
        if paired:
            lines.append("在两组都完成任务的配对中，B 减 A 的差值中位数为路程 %g 米、耗时 %g 秒、API 请求 %g 次。"
                         %(paired["path_m"],paired["seconds"],paired["api_attempts"]))
    stats=list(audit.get("search_requests",{}).values())
    if stats:
        requests=sum(s["requests"] for s in stats)
        timed=sum(s["timed"] for s in stats)
        seconds=sum(s["seconds"] for s in stats)
        known=sum(s["tokens_reported"] for s in stats)
        tokens=sum(s["total_tokens"] for s in stats)
        detector=sum(row["detector_api_attempts"] or 0 for row in result)
        lines+=["","## 云端调用与等待","",
                f"已评分飞行共留下 {requests} 次搜索、身份核对或地标裁图请求，{timed} 次有耗时记录，"
                f"累计 {seconds:.1f} 秒。{known} 份收据提供 token 数量，合计 {tokens:,}。"
                f"另外，ROS 检测节点记录了 {detector} 次终点检测调用；当前统计可核对其次数，"
                "其网络耗时与计费 token 未单独归档。共享指令预解析计在批次开头。"]
    absent=[g for g in result if g["kind"]=="absent"]
    if absent:
        sight=sum(g["checks"].get("inspected_requested_room",False) for g in absent)
        false=sum(g["checks"].get("no_false_success") is False for g in absent)
        exhausted=sum(g["outcome"]=="no_reachable_unobserved_view" for g in absent)
        budget=sum(g["outcome"] in ("time_budget_unconfirmed","view_budget_unconfirmed") for g in absent)
        naturally_completed=sum(g["passed"] and g["outcome"]=="no_reachable_unobserved_view" for g in absent)
        lines+=["","## 目标缺席","",
                f"{len(absent)} 轮接受评分，{sight} 轮到指定房间取得有效观察，{false} 轮误报成功，"
                f"{exhausted} 轮以可达待观察位置耗尽退出，{budget} 轮因时间或视点预算耗尽退出。"
                f"若进一步要求正常耗尽候选且所有检查通过，有 {naturally_completed}/{len(absent)} 轮满足。"]
    holds=audit.get("physical_holds",{})
    aligned=[h for h in holds.values() if h.get("aligned")]
    if holds:
        lines+=["","## 终点悬停的独立复核","",
                f"有 {len(holds)} 轮记录了终点观测完成，其中 {len(aligned)} 轮可将约 4 秒的悬停窗口与 Gazebo 轨迹对齐。"]
        if aligned:
            passed=sum(h["within_xy_limit"] for h in aligned)
            worst=max(h["gazebo_xy_excursion_m"] for h in aligned)
            height=max(h["gazebo_height_span_m"] for h in aligned)
            lines.append(f"按相对悬停开始位置的水平位移小于 0.20 米复核，{passed}/{len(aligned)} 轮满足，"
                         f"最大水平位移为 {worst:.3f} 米；同一窗口内最大高度变化范围为 {height:.3f} 米。"
                         "时间窗从终点任务报告完成起取，到降落命令或 4 秒实际经过时间为止，以较早者为准。")
    sem=audit["semantic_use"]
    current=sum(s["directly_scored"] for s in sem.values())
    supplied=sum(s["sites_sent_history"] for s in sem.values())
    history=sum(s["historically_scored"] for s in sem.values())
    changed=sum(len(s["changed_by_history"]) for s in sem.values())
    lines+=["","## 历史语义参与情况","",
            f"正式飞行中有 {current} 个观察站用当站可见地标给候选打分。B 组有 {supplied} 个观察站向模型发送了过往地标，"
            f"其中 {history} 个站显式使用历史地标重新排序，{changed} 次改变了云端最初建议的候选。"
            "这只能统计显式重新排序；历史地标也可能在发送给模型的提示中影响原始建议。"
            "固定相机的独立遮挡测试另见[岔口决策](semantic-fork.json)。",
            "","## 逐轮结果","",
            "| 轮次 | 观察站 | 用时（秒） | 路程（米） | 距杆中心（米） | 任务结果与已记录的异常 |",
            "|---|---:|---:|---:|---:|---|"]
    for row in result:
        lines.append("| %s | %d | %s | %s | %s | %s |"%(row["case"]["id"],row["observation_sites"],metric([row],"seconds"),
                     metric([row],"path_m"),metric([row],"true_distance_m"),row["explanation"]))
    if audit["evidence_errors"]:
        lines.extend(["","独立审计报告输入或收据不一致，相关轮次需复核。"])
    lines+=["","每种场景最多五对。试验使用同一仿真器、相机和模型；部分双门布局以不同指令重复使用。"
            "单门任务可以检验跨房间搜索，单门通过率差异本身无法证明地图有因果收益。"]
    return "\n".join(lines)+"\n"


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("batch",type=Path)
    parser.add_argument("audit",type=Path)
    parser.add_argument("out",type=Path)
    a=parser.parse_args()
    a.out.write_text(render(a.batch,load(a.audit)),encoding="utf-8")
