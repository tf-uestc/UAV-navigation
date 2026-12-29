"""Assemble the local, self-contained Chinese report and a media-free shareable copy."""
import argparse
import base64
import csv
import json
from pathlib import Path
from xml.etree import ElementTree

from .audit import require,write_csv
from .evidence import read,atomic,file_hash
from .insights import summarize,FAIL,SOURCES,CAUSES
from .explain import cases,narrative,COLORS,label,select_basis,show,pct
from .charts import render
from .breakdown import summary
from .screening import summarize as screen_actions

HERE=Path(__file__).resolve().parent

DEFINITIONS=[
    ("SR · 成功率 ↑","预算内主动停下且最终与任一评分目标相距不超过 20 米的回合比例。主指标。"),
    ("OSR · 进入率 ↑","轨迹至少有一个采样点进入上述范围，包括起点。它不要求主动停止。"),
    ("SPL · 路径效率 ↑","失败记零。成功时取参考最短路除以参考最短路和实际路长中较大的一个，再对全部任务取平均。"),
    ("碰撞率 ↓","飞行过程中出现碰撞的回合比例。模拟世界的碰撞记录只用于监测和终止。"),
    ("DTS · 结束距离 ↓","结束时到最近标注目标的三维欧氏距离。终点近仍可能没有发出停止指令。"),
    ("路径与成本 · 结合成功率","路径按采样点累加三维距离。越早失败也可能越短、越便宜，先在同题成功时比较。"),
    ("首次有效选点率 · 结合质量","有候选且发出提议请求时，首轮回复通过校验并给出有效候选编号的比例。后续可能转去复核或补看，程序回退不补计为模型选点。"),
    ("重试与恢复 · 看分母","重试合格只表示通过校验。拒选恢复另外区分派发航点、实际移动和最终成功。"),
    ("策略触发率 · 描述性","真正改变动作的观测数除以主观测数。按题统计时，只要有一次介入就记为触发。高频介入不一定更好。"),
    ("回访与覆盖 · 结合任务","水平 2.5 米内的再次观测记作回访，含主动复核。覆盖按二维网格并集估计，不能指示目标一定可见。"),
    ("停止精确率 ↑","主动停止的回合中有多少满足成功条件。没有主动停止时记为未定义。"),
    ("未定义值","破折号表示缺失、指标不适用或分母为零。仪表板只计算可用配对，不将缺失补为失败。")]


def method(d):
    w=d.get("winner")
    wlabel=w if w else "冻结方案"
    definitions=[
         ("A4-fixed","背景 · 51 份历史记录","离散 A4","四视角观测，按离散动作执行。沿用历史动作和回执，只在本地复算。"),
         ("A4","第一阶段 · 连续规划","A4-EGO 原始提示","同样使用前、左、右、下四个任务视图，交由 EGO 在局部地图上规划连续轨迹。"),
         ("P1","第一阶段 · 连续规划","P1-EGO 提示和纠错","要求区分未见目标和没有候选。回复校验失败后，针对具体错误重试一次。"),
         ("P3","第一阶段 · 连续规划","P3-EGO 评分和补看","沿用纠错机制，给每个候选独立评分。最高分至少 0.4 且非不确定时按分数选点，否则可申请补看。"),
         ("B1","第二阶段 · "+wlabel,"B1 拒选回退","主提议连续两次未通过校验时，在传感器支持的可行候选中尝试恢复。程序回退单独计数。"),
         ("B9","第二阶段 · "+wlabel,"B9 终止前接管","保留原有有效决策。在即将因缺少航点终止时，尝试安全候选、局部脱困或补看。不能直接挽救已经终止的规划失败。")]
    return [dict(arm=k,phase=p,title=t,body=b) for k,p,t,b in definitions]


def notes(d,info,out):
    a=d["audit"]
    o=d["ops"]
    w=d.get("winner")
    freeze=("B0 表示不启用附加回退。第一阶段三组都是 B0。" +
       ("本轮由"+select_basis(d["freeze"])+"决定选出 "+w+"，B1 与 B9 都在它的基础上运行。"
        if w else "第一阶段完整收齐前不启动第二阶段。")+
        "优先成功数，再依次比较碰撞数、SPL、模型费和调用数。完全相同时依 A4、P1、P3 的顺序。")
    limits=[
        "逐题配对。成功率使用双侧精确 McNemar 检验。第一阶段三个提示比较和第二阶段两个接管比较分开做 Holm 校正。历史 A4 只作跨协议参照。",
        "差值区间使用 20,000 次按任务配对的百分位自助抽样，固定种子 42。胜负对很少或两组完全同成同败时，区间可能退化，不能据此证明等效。",
        f"51 个题号涉及 {info['unique']} 个不同目标名称，补充按名称聚类的区间。相同名称不一定对应同一物体。只有一个场景，每种条件每题一次，区间不能量化场景间变化。",
        "用同一批任务选优并复用 B0，存在选择偏差。不同策略也会看到不同画面。触发子集、耗时和定位偏差用于诊断，无法单独证明因果关系。"]
    protocol=[
        "AirSim 的 CabinLake 场景连接 PX4 v1.14.0 软件在环、ROS Noetic、MAVROS 和 EGO-Planner。三个槽位隔离启动，动态补位。计分使用仿真轨迹和碰撞记录，控制使用里程计与相机。",
        "四个任务视图承担语义判断。额外的规划深度相机用于近处建图，不增加语言模型的视图。局部规划视距上限 2.4 米，实际运动沿带时间的 B 样条连续跟踪。",
        "三种提议均调用 qwen3.8-omni-flash。A4 沿用原始提示，P1 与 P3 使用上一轮定稿的 v3 配置。离线核验先前 230 个状态的 486 个请求，不重发历史调用。",
        "每题独立启动。开始计分前检查位置误差不超过 0.5 米、航向误差不超过 3° 且无碰撞。部分架高场地需要在计时前调整未解锁仿真机的放置高度。所有方案保留同一指定起点和检查标准。",
        "每回合限制 900 秒、200 米、24 次观测和 32 次模型调用。按约 10 Hz 的实测位置重算路径和三维距离。模型收到文字、现场观测和已知历史，目标真值及参考路长不提供给导航。",
        "目标接近与停止分开。收到复核位置后，离得远时先接近，进入 12 米范围后还需前后两次位置估计相差不超过 3.25 米。评分时则检查实际终点是否在 20 米内。这两种距离用途不同。"]
    audit=[
        f"共复算 {a['scores_recomputed']} 条结果，其中连续 {a['sealed']} 条、离散 {a['fixed']} 条。连续组有 {a['samples']:,} 个实测采样点，最大时间间隔 {show(a['max_gap_s'],3)} 秒，起点误差最大 {show(a['start_max_m'],3)} 米，航向误差最大 {show(a['start_max_deg'],2)}°。",
        f"核对了 {a['setup_checked']} 条启动记录。共 {len(a['setup_episodes'])} 道题按场地设置了起飞准备，所有已计分组的设置均与对应题目的预备位置一致。{a['setup_returns']} 回合在注册地图前归位。升空后有 {a['old_contacts']} 条旧接触记录，逐一核验了接触发生在检查前至少 2 秒且与起飞地面的高度差不超过 0.3 米。计分开始后发生的碰撞单独统计。",
        f"在 {info['with_spline']} 个正式回合中实际收到 {a['bsplines']:,} 条 B 样条，规划相机共接受 {a['depth_frames']:,} 帧。部分任务会在移动之前结束，单独保留这些结果。",
        f"逐条核对 {a['calls_verified']:,} 个正式模型回执。计价按每百万输入、命中缓存输入、输出分别为 0.8、0.1、2.7 元折算，最终以服务商账单为准。"]
    if o:
        audit.extend([
            "将正式回执的请求摘要、请求编号和 token 消耗与独立账本核对。每条提议和复核的存档提示都包含从名称、大小和描述重建的任务文字，未发现直接写入的目标坐标向量或标注字段。此检查针对文字，图像来源与导航输入边界另由代码和采集记录核对。",
            f"新增模型请求共 {o['requests']:,} 次，其中 {o['extra_calls']} 次来自未计分的异常尝试。已回执估算合计 {show(o['actual_cny'],6)} 元，另保守保留 {show(o['held_cny'],6)} 元，共用上限 10 元。历史离散回执不占用本轮额度。",
            f"单独核对了未计分尝试的 {o['extra_verified']} 条计费回执，合计 {show(o['extra_cny'],6)} 元。"
            +("涉及 "+ "、".join(f"{k}（{n} 次）" for k,n in o["extra_by_job"].items())+"。"
              if o["extra_by_job"] else "")+"上述费用已计入本轮总额，未并入各方案的正式回合均值。",
            f"有 {info['over']} 条实测结果超过单回合预算，均保留在分母且成功与 SPL 归零。超限可能来自估计里程与计分轨迹不同，或最后一次采样略晚于上限。"])
    smoke=out/"audit"/"smoke-proof.json"
    if smoke.is_file():
        stages=read(smoke)
        require([g["workers"] for g in stages]==[1,2,3],"smoke tests incomplete")
        audit.append("正式实验前已逐级完成单路、双路与三路联调。三路共同在线 "
            +show(stages[-1]["overlap_s"],2)+" 秒，不调用模型。联调与模拟起飞失败不计入 255 个正式任务。")
    return dict(statistics=limits,freezeNote=freeze,protocol=protocol,auditNotes=audit)


def media(out,d):
    pictures=[]
    steps={(s["job_id"],s["step"]):s for s in d["steps"]}
    picks=set()
    for meta in sorted((out/"cases/frames").glob("case*.json")):
        for key,r in read(meta).items():
            if key in picks:
                continue
            picks.add(key)
            path=out/"cases"/"frames"/r["file"]
            require(path.parent.resolve()==(out/"cases"/"frames").resolve() and
                    path.suffix==".jpg" and file_hash(path)==r["sha256"],"case digest")
            s=steps[r["id"],r["step"]]
            box=s["box"] if s.get("view")==r["view"] else None
            caption=("模型复核位置误差 "+show(s["prediction_error_m"])+" 米。" if box and s["verified"]
                     else "此视图未叠加已复核的目标框。")
            if s["reject"]:
                caption+="同一观测的两次提议都未通过校验。"
                if len(s["invalid_fields"])==2 and all(x["empty_landmarks_passes"] for x in s["invalid_fields"]):
                    caption+="两次均漏填地标列表，原始提议未被采纳。"
            pictures.append(dict(episode=s["episode"],arm=s["arm"],step=s["step"],orientation=["前视","左视","右视","下视"][r["view"]],
               src="data:image/jpeg;base64,"+base64.b64encode(path.read_bytes()).decode("ascii"),box=box,caption=caption))
    return pictures


def compact(data,fields):
    return dict(fields=fields.split(),rows=[[r.get(k) for k in fields.split()] for r in data])


def assemble(d,i,selection,folder,out):
    projected=compact(d["rows"],"episode job_id arm name sr spl osr dts collision closest_m path_m wall_s vlm_calls cost_cny "
      "reason failure detail xy_revisit triggered start_error_m yaw_error_deg first_valid opportunity retry reject repair repair_move "
      "plans accepted bsplines coverage_m2 added_m2 net_progress_m end_error_m")
    events=compact(d["steps"],"episode job_id arm step t capture_s telemetry x y z source first_site model_site site n_choices "
      "first_valid retry retry_valid reject invalid_first triggered policy_move moved step_distance_m net_progress_m "
      "prediction_error_m proposal_calls plans splines predicted options scores reason")
    packet={k:d[k] for k in ("totals","tests","winner","ops","subjects","tracks","contacts")}
    packet["audit"]={k:v for k,v in d["audit"].items() if k!="evidence"}
    # Do not pass filenames, absolute paths, raw prompts, replies or account identifiers to the viewer.
    packet.update(rows=projected,steps=events,story=narrative(d,i),cases=selection,insights=i,
       names={k:label(k,d["winner"]) for k in COLORS},colors=COLORS,ink="#163438",fail=FAIL,
       sources=SOURCES,causes=CAUSES,dictionary=DEFINITIONS,schemes=method(d),
       plots={f.stem:f.read_text(encoding="utf-8") for f in folder.glob("*.svg")
              if f.stem in ("paired","failures","slots","alignment","screening","collisions")},**notes(d,i,out))
    return packet


def viewer(packet,dest):
    template=(HERE/"viewer.html").read_text(encoding="utf8")
    source="\n".join((HERE/name).read_text(encoding="utf8") for name in ("viewer.js","track.js","interactions.js"))
    require("</script" not in source.lower(),"script boundary")
    data=json.dumps(packet,separators=(",",":"),allow_nan=False,ensure_ascii=False)
    data=data.replace("<",r"\u003c").replace(">",r"\u003e").replace("&",r"\u0026")
    content=template.replace("/*THEME*/",(HERE/"viewer.css").read_text(encoding="utf8"))
    content=content.replace("/*APP*/",source).replace("__DATA__",data)
    dest.write_text(content,encoding="utf8")


def run(out,preview=False,public=None):
    source=out/("audit/preview" if preview else "summary")
    dest=source if preview else out
    plots=dest/"plots"
    data=read(source/"dataset.json")
    require(data["audit"]["final"]!=preview,"unexpected status")
    details=summarize(data,source)
    details["near"]=data.get("near",{})
    details.update(summary(data,source))
    details.update(screen_actions(data["steps"],source))
    atomic(source/"insights.json",details)
    selection=cases(data)
    atomic(source/"cases.json",selection)
    render(data,details,selection,source,plots)
    for p in plots.glob("*.svg"):
        ElementTree.parse(p)
    packet=assemble(data,details,selection,plots,out)
    packet["photos"]=media(out,data)
    path=dest/"交互式报告.html"
    viewer(packet,path)
    if public:
        require(not preview,"no preliminary publication")
        public.mkdir(exist_ok=True,parents=True)
        viewer(dict(packet,photos=[]),public/"index.html")
    print(json.dumps(dict(trials=data["audit"]["sealed"],cases=len(selection),photos=len(packet["photos"]),
          html_bytes=path.stat().st_size,public_bytes=(public/"index.html").stat().st_size if public else None)))
    return data,details,selection,packet


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("out",type=Path)
    p.add_argument("--preview",action="store_true")
    p.add_argument("--public",type=Path)
    args=p.parse_args()
    run(args.out,args.preview,args.public)
