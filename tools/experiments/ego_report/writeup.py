"""Chinese paper-style synthesis from the same dataset as the interactive report."""
import argparse
from collections import Counter
import csv
from pathlib import Path
import shutil
from statistics import mean,median
from .audit import require
from .explain import pct,show,diff,interval,pp,label,stop_reason,select_basis
from .insights import FAIL,SOURCES,CAUSES,ORDER
from .evidence import read
from .publish import run

TITLE="CabinLake 无人机连续导航全量对比实验"


def table(headers,rows):
    if not rows:
        return "该比较暂时没有完整配对。"
    def line(values):
        return "| "+" | ".join(str(x).replace("|","／").replace("\n"," ") for x in values)+" |"
    require(all(len(r)==len(headers) for r in rows),"table alignment")
    return "\n".join([line(headers),line(["---"]*len(headers)),*(line(r) for r in rows)])


def frac(x,y):
    return f"{x}/{y}（{pct(x/y)}）" if y else "—"


def ids(items):
    return "、".join("%02d"%i for i in sorted(items)) or "无"


def top(counter,limit=3):
    return "、".join(f"{CAUSES.get(k,FAIL.get(k,k))} {n} 次" for k,n in list(counter.items())[:limit]) or "无"


def leading(d,ins,p):
    story=p["story"]
    result=["## 先看结论",*story["brief"]]
    if d["winner"]:
        k=d["winner"]
        base=d["totals"][k]
        result.append(f"{label(k)} 有 {base['entered']} 题进入过目标范围，其中 {base['missed']} 题未取得成功。"
                      "将“曾经靠近”和“主动停对”分开，可以判断瓶颈在搜索还是在识别、复核与停止。")
    result.extend(t for t in story["readout"] if "校正后" in t or "18 厘米" in t)
    return result


def design(d,ins,p):
    rows=[[v["phase"],v["title"],v["body"]] for v in p["schemes"]]
    return ["## 1　如何读这份实验",
        "A4 指四个任务视角的原始方案。EGO 表示用局部三维地图做连续运动规划。P1、P3 改变模型如何给出下一步建议。B1、B9 改变在原有决策即将无法继续时程序如何处理。**B0 表示关闭附加回退**。",
        table(["角色","方案","改变的环节"],rows),p["freezeNote"],
        "两阶段分别比较提示机制和终止前恢复。没有为 B0 额外启动一组，也没有另跑离散或可变步长组。历史 A4 来自以前的任务档案。",
        "### 固定的执行链路",*p["protocol"],
        "提议和独立复核使用同一个模型服务。初始提议未看见目标，仍可能在复核时获得目标报告。P3 的候选分值相互独立，分数无须相加为 1。若模型不确定或最高分过低，且预算允许，执行转向补看。补看最多两次且不可连续。"]


def outcome(d,ins,p):
    t=d["totals"]
    w=d["winner"]
    arm=lambda k:label(k,w)
    base=[
      "## 2　整体表现",
      "主指标计入所有正式回合，包括失败回合。SR 为预算内主动停在 20 米范围内的比例，OSR 为曾进入范围的比例，SPL 衡量成功且路径高效的程度，三者越高越好。碰撞率和结束距离越低越好。区间为单组成功率的 Wilson 95% 区间。",
      "![成功率、进入目标范围比例、SPL 和碰撞数](plots/outcomes.svg)",
      table(["方案","成功 / 总数","SR ↑","95% 区间（%）","OSR ↑","SPL ↑","碰撞 ↓","平均结束距离 ↓"],
        [[arm(k),f"{g['success']}/{g['n']}",pct(g["sr"],2),interval(g["sr_ci"]),pct(g["osr"],2),
          pct(g["spl"],2),frac(g["collisions"],g["n"]),show(g["dts"])+" m"] for k,g in t.items()]),
      "SPL 的单题得分为成功标志乘以参考最短路长，再除以参考最短路长和实测轨迹长中的较大值。未成功记 0。允许在 20 米范围内停止，部分成功路线会短于参考路长，SPL 因而封顶为 1。",
      "### 任务成本和路径",
      table(["方案","平均路径 m","中位路径 m","成功题平均路径 m","平均用时 s","平均观测","调用总数","估算元","每成功一题元"],
       [[arm(k),show(g["path_m"]),show(g["median_path_m"]),show(g["path_success_m"]),show(g["wall_s"]),
          show(g["surveys"]),g["calls_total"],show(g["cost_total"],5),show(g["cost_total"]/g["success"],4) if g["success"] else "—"]
          for k,g in t.items()]),
      "用时为单次任务记录的耗时，计分从起点验收后开始。实飞路径包括悬停微动和采样噪声。平均路径、平均探索次数和费用需要结合成功率解释。单独缩短路径也可能是提前失败。成功题均值所含任务不完全相同，下节另列同题均成功时的差值。",
      "### 不把起点已经接近目标的任务误作远距离探索",
      table(["方案","起点已在范围","范围外起飞的成功率","进入未成","范围内结束却未成功","主动停止","停止精确率"],
         [[arm(k),x["start_inside"],frac(x["outside_sr"],x["outside_n"]),t[k]["missed"],x["ended_inside"],
           t[k]["stopped"],pct(t[k]["stop_precision"])] for k,x in ins["arms"].items()])]
    base.extend(z for z in p["story"]["readout"] if z.startswith("只看"))
    return base


def comparisons(d,ins,p):
    w=d["winner"]
    tests=d["tests"]
    name=lambda x:label(x["arm"],w)+" 对 "+label(x["base"],w)
    return ["## 3　逐题配对比较",
       "两侧都跑过的任务才进入配对。新增指原来失败、比较组成功。失去指原来成功、比较组失败。差值为比较组减去对照，区间单位为百分点。",
       "![按任务配对的成功率变化](plots/paired.svg)",
       table(["比较组 对 对照","题数","均成功","新增","失去","均失败","Δ SR","配对 95% 区间","原始 p","校正 p"],
        [[name(x),x["n"],x["both_success"],x["wins"],x["losses"],x["both_fail"],diff(100*x["delta_sr"]),
         interval(x["sr_ci"]),show(x["p_exact"],4),show(x.get("p_holm"),4)] for x in tests]),
       table(["比较","保留原有成功","新增题号","失去题号","聚类 95% 区间"],
          [[name(x),pct(x["retention"]),ids(x["gained"]),ids(x["lost"]),interval(x["cluster_sr_ci"])] for x in tests]),
       "### 成功率差主要出现在哪个环节",
       table(["比较","对照进入数","新方案进入数","进入后成功率变化","进入率分量","进入后成功分量","总变化"],
         [[name(x),x["entered0"],x["entered1"],pct(x["conversion0"])+" → "+pct(x["conversion1"]),
            "—" if x["entry_component"] is None else diff(100*x["entry_component"],2),
            "—" if x["conversion_component"] is None else diff(100*x["conversion_component"],2),
            diff(100*x["delta_sr"],2)] for x in ins["decomposition"]]),
       "成功率等于进入率乘以进入后的成功比例。将进入率的变化乘以两组进入后成功比例的平均值，将进入后成功比例的变化乘以两组进入率的平均值，两个分量相加恰为成功率差。后三列单位为百分点。该分解只描述差异出现的环节，物体识别、运动和时间预算都可能影响两个分量。",
       "### 效率、风险与代价的变化",
       table(["比较","Δ SPL 百分点","Δ 碰撞百分点","均成功题 Δ 路程 m","均成功题 Δ 用时 s","每题 Δ 请求","每题 Δ 元"],
          [[name(x),diff(100*x["delta_spl"]),diff(100*x["delta_collision"]),diff(x["both_path_m"]),
            diff(x["both_wall_s"]),diff(x["delta_vlm_calls"]),diff(x["delta_cost_cny"],5)] for x in tests]),
       *p["statistics"]]


def mechanism(d,ins,p):
    t=d["totals"]
    data={k:v for k,v in t.items() if k!="A4-fixed"}
    name=lambda k:label(k,d["winner"])
    result=["## 4　提示词改进和拒选恢复",
       "### 首次选点、纠错和补看",
       table(["方案","有候选的提议","首次有效选点","首次双空","纠错合格","重试选中","两次均无效","主动补看","复核动作"],
        [[name(k),v["opportunity_total"],frac(v["first_valid_total"],v["opportunity_total"]),
          v["first_null_total"],frac(v["retry_valid_total"],v["retry_total"]),v["retry_pick_total"],
          v["reject_total"],v["look_total"],v["check_total"]] for k,v in data.items()]),
       "首次双空指存在候选但回复中航点和目标都显式为 null。两次均无效要求提议请求都收到 HTTP 200 且回复未通过校验，可能是格式或内容问题。服务不可用另做基础设施调查。纠错合格只表示重试通过校验，不能当作已经移动。",
       table(["方案","模型直接派发","评分排序派发","评分改选","既有几何回退","接近目标","触发接管","有样条且移动"],
          [[name(k),v["model_move_total"],v["score_move_total"],v["score_changed_total"],v["geometric_move_total"],
           v["approach_total"],v["triggered_total"],v["moved_total"]] for k,v in data.items()]),
       "首次有效选点只算模型给出的有效候选编号。评分派发由确定的分数排序产生，报告目标后接近目标、程序回退和补看各有独立计数。动作表中的有效移动要求已产生实际样条，且从本次首帧到下次首帧或任务结束至少移动 0.5 米。每行描述一个方案，列不一定互斥。"]
    for k in ("P1","P3"):
        if k not in t or "A4" not in t:
            continue
        a,b=t[k],t["A4"]
        if a["first_pick_rate"] is not None and b["first_pick_rate"] is not None:
            result.append(f"{name(k)} 相对 A4-EGO 的首次选点率变化 {pp(a['first_pick_rate']-b['first_pick_rate'])}，"
                f"实际成功率变化 {pp(a['sr']-b['sr'])}。各方案的观测数与候选组成可能不同，首次选点率是条件描述。")
    if ins["contracts"]:
        result.extend(["### 回复不合格时，模型到底有没有给出航点",
            table(["方案","无效提议回执","仅补空地标列表即合格","其中写出有效编号","其中带目标框","连续两次仅漏地标的观测"],
                [[name(x["arm"]),x["n"],x["only_landmarks"],x["named"],x["target"],x["double"]]
                 for x in ins["contracts"]]),
            "对使用 v3 的无效提议回执逐条核查，首次与重试各算一条。只对缺少 landmarks 的副本补入空列表，再用原校验函数检查其他字段。"
            "有效编号与目标框可以同时出现。表中最后一列按观测计。原始 A4 使用不同的校验器，未纳入此项。",
            "这项离线检查只判断格式，不能证明目标框正确、路线可行或任务会成功。没有向模型重发请求，也没有把补齐的副本交给导航。"
            "正式回执、回退触发和评分保持原状。[回执字段检查表](summary/response_fields.csv) 保留每条失败记录的任务号和观测序号。"])
    if ins["first_observations"]:
        starts=ins["first_observations"]
        result.extend(["### 从相同起点看第一次决策",
            "为了减小后续路线不同带来的影响，只比较第一阶段三组的第一轮观测。先取三组都有候选且都发出了提议请求的任务。再要求三组候选编号集合相同，同编号航点的平面坐标两两相差不超过 0.5 米。后一项是事后敏感性分析，独立启动的三组画面仍可能有差异。",
            table(["子集","方案","首次有效选点","首次双空","纠错","派发候选","派发且移动","几何回退","接近目标","补看"],
                [["均有候选" if x["subset"]=="offered" else "候选位置相近",name(x["arm"]),
                  frac(x["first_valid"],x["n"]),x["first_null"],x["retry"],x["model_move"]+x["score_move"],
                  x["picked_moved"],x["geometric_move"],x["approach"],x["look"]] for x in starts]),
            "派发候选包含按有效编号或按分数发出移动指令。复核后改为接近目标、请求补看或采用几何回退均单列。"
            "模型第一次填对候选编号后仍可能执行其他动作。[首观测配对表](summary/first_observations.csv) 列出了与 A4 相比首次有效选点发生变化的题号。"])
        near=[x for x in starts if x["subset"]=="near"]
        if near:
            a,b,c=near
            result.append(f"在候选位置相近的 {a['n']} 题中，P1 相对 A4 首次有效选点增加 {len(b['gained'])} 题，减少 {len(b['lost'])} 题。"
                f"最终向候选航点派发指令的次数为 A4 {a['model_move']+a['score_move']} 次、P1 {b['model_move']+b['score_move']} 次、P3 {c['model_move']+c['score_move']} 次。"
                "有效回复、实际派发和最终成功应分开判断。")
    if ins.get("scores"):
        groups={"scored":"有分数","throttled":"补看","selected":"评分派发","changed":"评分改选"}
        result.extend(["### P3 的分数能否带来实际接近",
            "P3 对每个候选给出 0 到 1 的语义分数。检测框先进入目标复核。需要选点时，模型没有声明不确定且最高分至少为 0.4 才按分数选点，同分按候选编号排序。其余情况在允许时补看。分数不是经过校准的成功概率。",
            table(["方案","子集","观测次数","平均最高分","至少两项","前两名分差中位数","并列最高","移动后更近 / 实际移动","平均净接近 m"],
               [[name(x["arm"]),groups[x["subset"]],x["n"],show(x["mean_max"],2),x["n_at_least_two"],
                 show(x["median_gap"],2),x["ties"],frac(x["n_closer"],x["motion"]),show(x["avg_closer_m"],2)]
                for x in ins["scores"]]),
            "评分改选指派发的编号与模型在同一回复里直接写出的编号不同。子集可重叠。净接近为本次观测到下一次观测或任务结束时的目标距离缩短量，只统计实际移动。负值表示暂时远离，绕障和探索也可能产生这种现象。未采用的候选没有实飞结果，因此不能由此推断改选必然更优。"])
    subset=[k for k in ("B1","B9") if k in data]
    if subset:
        result.extend(["### B1 与 B9 的实际作用",
          table(["附加机制","触发题 / 任务","触发 / 主观测","拒选后派发 / 拒选","拒选后移动 / 拒选","脱困","候选改选","终止前补看","触发题成功"],
           [[name(k),frac(v["hit_policy_total"],v["n"]),frac(v["triggered_total"],v["scans_total"]),
              frac(v["repair_total"],v["reject_total"]),frac(v["repair_move_total"],v["reject_total"]),
              v["escape_total"],v["terminal_alternative_total"],v["terminal_look_total"],
              frac(ins["arms"][k]["hit_and_stop"],v["hit_policy_total"])] for k in subset for v in [data[k]]]),
          "只有实际改变动作才算触发。拒选后派发和局部脱困可能对应同一个动作，触发总数按观测去重。没有双次无效回复时，恢复率记为未定义。附加机制只介入决策终止，不能消除所有局部规划失败。"])
        result.extend(v for v in p["story"]["readout"] if v.startswith(("B1 ","B9 ")))
        if ins.get("screening"):
            result.extend(["### 检查候选和实际接管之间还差什么",
                table(["机制","检查题数","检查次数","可行 / 检查路线","其中脱困可行 / 脱困路线","改变动作","接管后移动"],
                    [[name(x["arm"]),x["jobs"],x["n"],frac(x["passed"],x["candidates"]),
                      frac(x["extra_passed"],x["extra"]),x["intervention"],x["move"]] for x in ins["screening"]]),
                "检查次数按主观测计。一轮检查可包含多条原候选或脱困路线。B1 在两次回复都不合格时尝试恢复。B9 在决策即将中止时还可沿 16 个方向检查两个半径的脱困路线。"
                "上层用已观测空间和障碍间距筛查，即使通过也还需由 EGO 在三维地图上规划。详见[逐次筛查表](summary/screening.csv)。"])
            for v in ins["screening"]:
                if v["blocked"]:
                    reasons="、".join(f"{ins['screening_names'].get(key,key)} {n} 条" for key,n in v["blocked"].items())
                    result.append(v["arm"]+" 筛查未通过的原因包括"+reasons+"。")
                if v["constraints"]:
                    cn={"limit":"已达补看次数上限","consecutive":"上一轮已补看","calls":"剩余请求不足"}
                    reasons="、".join(f"{cn[key]} {n} 次" for key,n in v["constraints"].items())
                    result.append("B9 无航点且不能继续补看的限制包括"+reasons+"。多项可能重叠。首次提示触发的补看与 B9 共享每题两次的上限，且不能连续补看。")
            if ins["screening_examples"]:
                result.append("![B9 脱困路线在观测位置周围的分布与检查结果](plots/screening.svg)")
            if ins["origin_checks"]:
                result.extend(["### 起始格是否允许移动",*ins["origin_notes"],
                    table(["回合","观测序号","二维栅格净距 m","起始格标障碍","起始格通行","通过 / 全部路线"],
                          [[q["job_id"],int(q["step"].split("-")[1])+1,show(q["center_clear_m"],2),
                            "是" if q["center_wall"] else "否","否" if q["center_blocked"] else "是",
                            frac(q["passed"],q["candidates"])] for q in ins["origin_checks"]]),
                    "净距为原观测栅格中心到最近障碍像素的距离变换值。候选生成后，回退的额外观测约束只能进一步缩小通行范围。"
                    "通过起始格检查不保证路线可行。该栅格也不能证明机体已经接触障碍。"])
        result.append("序列按主观测次数对齐，比较是否派发、动作类型、原因、候选编号和候选数量。即使这些字段相同，画面或编号所指的位置也可能不同。接管表还记录首次介入时两次飞行的实际位置差，供逐题复核。")
        result.append(table(["方案","子集","题数","新增成功","失去成功","平均 Δ 路径 m","平均 Δ 调用"],
           [[name(k),title,m["n"],ids(m["gained"]),ids(m["lost"]),diff(m["path"]),diff(m["calls"])]
             for k in subset for key,title in [("active","实际触发"),("inactive","未触发")] for m in [ins["arms"][k][key]]]))
    return result


def search(d,ins,p):
    t={k:v for k,v in d["totals"].items() if k!="A4-fixed"}
    arm=lambda k:label(k,d["winner"])
    return ["## 5　探索、识别和局部规划",
      "### 模型调用与实际运动",
      table(["方案","提议请求","复核请求","平均请求耗时 s","模型耗时占比","用时第 90 百分位 s","有样条的回合","实测减估计里程 m"],
         [[arm(x["arm"]),x["proposal_calls"],x["verifier_calls"],show(x["latency_per_call_s"],2),
           pct(x["model_share"]),show(x["q90_wall_s"]),x["motion_trials"],show(x["path_delta_m"],2)] for x in ins["efficiency"]]),
      "实测减估计里程为按 AirSim 仿真世界位置累加的路程减去按机载估计里程计累加的路程，再对回合取平均。两种轨迹的噪声和采样方式不同，实际计分始终采用前者。",
      "### 观察新空间与重复访问",
      table(["方案","平均新增面积 m²","新增 m² / m","最近接近量 / m","回访率","连续原地复看","回环","平均净接近 m"],
       [[arm(k),show(g.get("added_m2")),show(g.get("area_per_m"),2),show(g.get("progress_per_m"),3),pct(g["repeat_rate"]),
         g["consecutive_repeat_total"],g["cycle_total"],show(g["net_progress_m"])] for k,g in t.items()]),
      "以每次观测的已见网格投到同一水平坐标，合并后扣除首帧面积，跨回合面积总和除以总实飞长度。地图估计误差会影响覆盖统计。单位里程最近接近量为起点距离减全程最近距离的总和除以总路长。净接近量为起点距离减最终距离，可能为负。",
      "水平位置与任一更早观测相距不超过 2.5 米记作回访，分母为各题首观测之后的观测数。与紧邻上次的距离在阈值内记作连续复看。回到更早位置且最近两次中至少有一次离开阈值记作回环。这里包括有意目标复核。",
      "### 报告目标之后",
      table(["方案","报告目标的任务","已复核位置数","误差中位 m","误差 >20 m","进入未成","其中无报告","进入后成功"],
        [[arm(k),frac(g["has_report_total"],g["n"]),g["target_reports_total"],show(ins["arms"][k]["prediction_m"]),
           frac(g["far_reports_total"],g["target_reports_total"]),g["missed"],ins["arms"][k]["no_report"],
           pct(g["stop_given_enter"])] for k,g in t.items()]),
      "定位误差使用已进入决策的三维预测与最近标注位置的距离。误差大可能涉及语义身份、深度投影、定位或标注范围。没有人工逐帧标注，不能将其解释成视觉检测的准确率或召回率。",
      "### 指令真正被执行了吗",
      table(["方案","局部规划次数","通过率","收到样条","未知区拒绝","补看后下一次规划成功","深度帧通过","深度帧丢弃"],
        [[arm(k),g["plans_total"],pct(g["plan_rate"]),g["bsplines_total"],g["unknown_plans_total"],
          g["unknown_recovered_total"],g["depth_frames_total"],g["dropped_total"]] for k,g in t.items()]),
      "规划通过率的分母是局部规划尝试次数。跟踪时可继续收到新样条，因此样条条数可以多于通过的规划请求。局部规划的换角度观测只为完善近场地图，区别于提示或接管触发的任务相机补看。"]


def failure_notes(d,ins,p):
    w=d["winner"]
    points=ins["alignment"]
    fig=["## 6　失败分析和坐标核对","![按最终终止原因统计失败回合](plots/failures.svg)",
      table(["方案","未成功数","最常见的终止细节","进入过范围后的失败环节"],
         [[label(k,w),d["totals"][k]["n"]-d["totals"][k]["success"],top(a["detail"]),top(a["missed_reason"])]
          for k,a in ins["arms"].items()]),
      "最后的终止码只能说明程序在哪里停下。目标预测偏离、候选质量不佳或局部地图不完整，可能早于最后一次规划失败。单题重放时，先核对指令和第一处行为分叉，再看是否实际产生了可跟踪轨迹。"]
    if ins["planner"]:
        fig.append("局部规划类失败的主要细节包括"+top(ins["planner"],5)+"。可用逐次规划表确认失败前是否已有成功轨迹和重新规划。")
        fig.extend(["### 最后一次规划在做什么",
            table(["动作","规划中止 / 动作数","其中已移动","曾进范围","等待超时","穿过未知区","样条超限","其余中止"],
                [[q["name"],frac(q["ended"],q["n"]),q["earlier_motion"],q["ever_entered"],q["timeout"],
                  q["unknown"],q["limits"],q["other_end"]] for q in ins["planning_actions"] if q["arm"]=="all"]),
            "合并五组统计。分母是上层发出的动作，每次动作可能连续申请多段局部轨迹。每个规划中止的回合只记最后一个动作。"
            "“其中已移动”要求该动作收到了样条并产生至少 0.5 米位移，“曾进范围”检查整个回合，二者可以重叠。右边四列按最后一次失败原因互斥计数。",
            "等待超时表示最后一段局部规划在规定时间内未收到可执行的首条样条。此前向同一航点飞行的其他段可能已经成功。穿过未知区表示规划轨迹没有通过已知空间检查。"
            "样条超限涵盖局部位置、速度和加速度的检查。这些记录不能单独确定是算力、地图还是航点造成中止。"
            "各类动作在不同情形下触发，比例适合排查故障，不宜据此比较动作优劣。详见[分组明细](summary/planning_actions.csv)。"])
    near=ins.get("near")
    if near:
        fig.extend(["### 为什么在航点前二十厘米反复等待",*near["text"][:2],
            table(["上层分段长度（厘米）","请求","收到样条","超时 / 请求","出现过近提示","其中超时","最后一次超时导致终止"],
                [[v["band"],v["requests"],v["ok"],frac(v["timed_out"],v["requests"]),v["near"],
                  v["near_timeout"],v["terminal"]] for v in near["bands"]]),
            *near["text"][2:]])
        if d["audit"]["final"]:
            fig.extend([table(["发出请求时的槽位数","请求","超时 / 请求","这些超时中见到过近提示","终止回合"],
                [[v["band"] or "切换附近",v["requests"],frac(v["timed_out"],v["requests"]),
                  v["near_timeout"],v["terminal"]] for v in near["loads"]]),
                "按尝试目录的起始时刻、事件时刻与等待时长估计提交时间。距调度队列槽位切换不足 1 秒的请求单列。"
                "一个回合可以贡献多次请求，位置、任务与并发不独立。该表只用于排查，不能推断改变并发会产生多少收益。"])
        fig.append("每个回合内按请求序号匹配控制器的 ACCEPTED 和规划器的 TRIG 记录，逐回合确认序号唯一、顺序与数量一致。"
                   "拒绝接收的请求不作配对。重复打印同一条提示只算一次受影响的请求。详见[短航段核查](summary/short_legs.csv)。")
    if d["contacts"]:
        fig.extend(["### 碰撞前的最后三秒",
            table(["回合","碰撞时刻 s","末次动作","接管次数","距末次任务观测 s","最近距目标 m","路径 m","末段最大偏离 cm"],
                 [[q["job_id"],show(q["sample_s"]),SOURCES.get(q["source"],q["source"]),q["triggered"],
                   show(q["last_survey_delay_s"]),show(q["closest_m"]),show(q["path_m"]),
                   show(100*q["max_m"]) if q["usable"] else "—"] for q in d["contacts"]]),
            "AirSim 碰撞标记首次出现即终止。任务相机按决策轮次观测，和连续供给局部地图的规划深度相机各自工作。"
            "表中的观测间隔不代表避障断流时长。所有碰撞都保留在失败分母中。[逐条碰撞核对](summary/collisions.csv)。"])
        if any(q["usable"] for q in d["contacts"]):
            fig.extend(["![碰撞前里程计与规划折线的三维距离](plots/collisions.svg)",
                "用最近一次地图重置的局部原点将 EGO 样条采样点还原到里程计坐标。要求最后一条样条在结束事件前至少 3.25 秒收到，其后没有切换目标、主观测或重置地图。"
                "对最后 3 秒内的每个里程计位置计算到样条采样折线的最短三维距离。没有将仿真时钟与 ROS 的时间戳直接相减。",
                "位置靠近规划曲线也可能碰撞。上述检查没有估计同时刻跟踪误差或机体净空。档案只记录了碰撞标志，缺少接触对象和接触点，无法区分地图漏检、机体包络、坐标偏差等可能原因。"])
    if points["n"]:
        fig.extend(["### 相对位移与航向注册",*[z for z in p["story"]["readout"] if "拟合角" in z],
          "![同一轨迹在两种坐标处理下的实测误差](plots/alignment.svg)",
          "如果只有旋转误差，偏离起点的水平距离为 r，旋转角为 θ，两种坐标下的位置就相差 2r × sin(|θ|/2)。图中用注册角绝对值的中位数画出参考线。对比点只把里程计位移的首帧与实际起点对齐。",
          "对每条有效轨迹，先在同一起点对齐，按水平位置最小二乘拟合单个旋转角。"
          f"初始航向注册角中位数为 {show(points['reg'],2)}°，按位置拟合的尺度比中位数为 {show(points['scale'],4)}，"
          f"注册角与拟合角相加后的残余角中位数为 {show(points['scale_delta'],2)}°。校正旋转后的水平误差中位数为 {show(points['fit_error'],3)} 米。",
          f"末端位置误差中位数为 {show(points['median_error'],2)} 米。按导航估计坐标和仿真实测坐标分别检查终点是否在 20 米内，"
          f"两者在 {points['switches']}/{ins['all_n']} 个回合上不同。所有主评分均以实测位置为准。"
          "该偏差提示需要分开核对姿态航向、里程计位移和图像投影。它无法单独证明某个传感器或模型是根因。"])
    return fig


def casebook(d,selection):
    rows={(r["episode"],r["arm"]):r for r in d["rows"]}
    text=["## 7　典型任务回放",
          "第 29、4、16、11、23、22、25、45 题在第一阶段核查时选取。第二阶段选取第 3、39 题展示实际回退和未触发时的差异，第 28、41 题用于核查碰撞。其余例子按触发、胜负变化和最近距离等规则选取，已出现的题号只展示一次。总体影响以全量配对为准。下图均为实测轨迹的水平投影。"]
    for c in selection:
        ep=c["episode"]
        sub=d["subjects"][str(ep)]
        text.extend([f"### 第 {ep:02d} 题　{sub['name']} · {c['title']}",c["why"],
                     f"![任务 {ep} 的路线对照](plots/case-{ep:02d}.svg)"])
        block=[]
        for k in c["arms"]:
            r=rows[ep,k]
            block.append([label(k,d["winner"]),stop_reason(r),show(r["path_m"]),show(r["closest_m"]),show(r["dts"]),
                          r["vlm_calls"],pct(r["spl"])])
        text.append(table(["组别","结果","路径 m","最近 m","最终 m","调用","SPL"],block))
        for k in c["arms"]:
            marks=[s for s in d["steps"] if s["arm"]==k and s["episode"]==ep and s["triggered"]]
            if marks:
                a=marks[0]
                desc="拒选恢复" if a["repair"] else "局部脱困" if a["escape"] else "补看" if a["terminal_look"] else "改选"
                text.append(f"{label(k,d['winner'])} 的首次介入发生在 {a['step']}，动作为{desc}。"
                    f"到下次观测或终点时位移 {show(a['step_distance_m'])} 米，距目标的净变化为 {diff(-a['net_progress_m'])} 米，负数代表更近。")
    return text


def record(d,ins,p,out):
    costs=d["ops"]
    text=["## 8　执行完整性与费用",*p["auditNotes"]]
    if costs:
        text.extend(["![三路动态并发的实际占用](plots/slots.svg)",
            f"独立任务启动 {costs['launches']} 次，包括 {costs['completed']} 个计分回合和 {costs['infra']} 次基础设施异常。"
            f"首个正式任务到最后一个任务结束共 {show(costs['run_hours'],2)} 小时，累计占用 {show(costs['slot_hours'],2)} 个槽位小时。"
            "这段墙钟跨度不包含部署和最后数据核验。异常尝试费用也纳入总预算。",
            table(["实际同时运行数","重叠时长 h","CPU 中位 %","GPU 中位 %","显存中位 MiB","温度中位 ℃"],
             [[n,show(costs["by_slots_s"].get(str(n),0)/3600,2),*(show(costs["load_by_slots"][k].get(str(n))) for k in
                  ("cpu_pct","gpu_pct","vram_mib","temp_c"))] for n in (1,2,3)]),
            "槽位由队列动态分配。持续资源压力或重复基础设施故障触发降档，满足稳定和余量要求后逐档回升。前期增加了对再降档的保护，待上次并发下降生效后再判断 CPU 压力。起飞前还检查端口能否复用，避免把上一个进程的端口等待计成一次导航尝试。"])
        if ins.get("overlap"):
            names={"none":"没有重叠","minority":"不足一半","majority":"至少一半"}
            text.extend(["### 三路并发期间的表现",
                table(["与三路重叠时长","回合数","成功数","规划类终止","超时 / 请求","未知区域 / 请求","深度拒收率","最大控制间隔 P90（秒）"],
                    [[names[r["share"]],r["n"],r["success"],r["planner_end"],frac(r["timeout"],r["plans"]),
                      frac(r["unknown"],r["plans"]),pct(r["drop_rate"]),show(r["control_gap_p90_s"],3)]
                     for r in ins["overlap"] if r["arm"]=="all"]),
                "每个计分回合从启动到进程结束，计算同时占用三个槽位的时长比例。规划超时和未知区域拦截按请求计，一个回合可能出现多次。最大控制间隔取各回合最大值再算第 90 百分位。长任务更容易与其他任务重叠，调度器又会按负载降档。该分层不能证明并发导致失败。详见[按方案分层的负载表](summary/overlap.csv)。"])
    text.extend(["第 23 题曾因模拟高度估计未稳定而被拒绝解锁，在接入观测和计分前增加地面等待。另按历史首帧下视深度中心检查架高表面，按同一题的固定启动配置放置未解锁仿真机。第 11 题有上方遮挡，先从侧方净空位置上升，再在启动阶段按里程计回到原定位置。没有改变场景、关闭碰撞、放宽起点检查或重置计分中的位置。",
       "第 22 题正下方为斜屋面，未解锁放置不稳。根据历史起点下视深度，在北侧 2.25 米处从屋脊起飞，升到指定高度后按里程计归位。第 41 题在斜岩上起飞后，首次三组航向检查均失败。改为在地图注册前单次测量仿真机自身相对规定起点的偏移，用本地里程计归位。上述题目仍要通过相同的位置、朝向和碰撞检查。同一题的各组采用相同的起点归位规则，计分轨迹不作事后纠偏。并发统计按正式队列中的尝试计算，少数无模型联调同时占用过空闲槽位。",
       "第 48 题在解锁前无法稳定静置，在起点南侧 0.8 米、东侧 2.4 米找到平整的模拟起飞面。第 6 题在岩石旁静置不稳，改从起点东侧 0.7 米处升空。两者都在登记前按里程计归位。历史深度仅用于这些启动准备，未注入在线地图或模型请求。",
       "初始化调整发生在计分开始前。封存的飞行程序标识为 `"+d["audit"]["revision"]+"`。启动和调度辅助代码另记版本。已完成的有效失败从不因得分低而重跑。"])
    if (out/"audit/instance.json").is_file():
        instance=read(out/"audit/instance.json")
        text.append(instance["summary"])
    return text


def save(out,dest,data,details,selection,packet,public=False):
    completed=data["audit"]["complete_matrix"]
    heading=TITLE if completed else "CabinLake 连续导航阶段核查"
    viewer="index.html" if public else "交互式报告.html"
    txt=["# "+heading,"[打开交互式报告]("+viewer+")　·　[逐题比较表](summary/trials.csv)　·　[统计检验](summary/contrasts.csv)"]
    txt+=leading(data,details,packet)+design(data,details,packet)+outcome(data,details,packet)
    txt+=comparisons(data,details,packet)+mechanism(data,details,packet)+search(data,details,packet)
    txt+=failure_notes(data,details,packet)+casebook(data,selection)+record(data,details,packet,out)
    txt+=["## 9　下一次验证优先级",*(str(i+1)+". "+v for i,v in enumerate(packet["story"]["advice"]))]
    txt.append("### 证据入口")
    txt.extend(["- [六组对照汇总](summary/groups.csv)　[历史离散明细](summary/historical.csv)　[失败频数](summary/failures.csv)",
                "- [按题配对](summary/pairs.csv)　[接管子集](summary/interventions.csv)　[坐标诊断](summary/alignment.csv)"])
    if public:
        txt.append("- [实验协议](实验协议.md)　[复现说明](复现说明.md)　[语义评分](summary/semantic_scores.csv)")
        txt.append("公开版保留了计分表和脱敏轨迹。原始图像、模型回执、完整执行日志和数据库仅在受控存档中保留。")
    else:
        txt+=["- [逐次观测](summary/observations.csv)　[规划请求](summary/plans.csv)　[费用明细](summary/invoices.csv)",
              "- [阅读指南](阅读指南.md)　[实验协议](protocol/实验协议.md)　[复现说明](protocol/复现说明.md)　[语义评分](summary/semantic_scores.csv)",
              "- [核验记录](summary/validation.json)　[压缩分卷目录](bundles/parts.json)　[研究过程](status/progress.md)"]
    output=dest/("README.md" if public else "综合研究报告.md")
    output.write_text("\n\n".join(txt).strip()+"\n",encoding="utf8")


def build(out,preview=False,public=None):
    d,i,cases,p=run(out,preview,public)
    dest=out/("audit/preview" if preview else "")
    save(out,dest,d,i,cases,p)
    if public:
        (public/"plots").mkdir(exist_ok=True)
        (public/"summary").mkdir(exist_ok=True)
        for name in ["outcomes","paired","slots","failures","alignment","screening","collisions",*(f"case-{v['episode']:02d}" for v in cases)]:
            src=dest/"plots"/(name+".svg")
            if src.exists():
                shutil.copyfile(src,public/"plots"/src.name)
        for name in ("groups","contrasts","trials","historical","failures","pairs","interventions","alignment",
                     "action_sources","candidate_counts","strata","validation_errors","decomposition",
                     "efficiency","entry_pairs","prior_outcomes","semantic_scores","overlap","planning_actions",
                     "first_observations","screening","response_fields","collisions","short_legs"):
            src=dest/"summary"/(name+".csv")
            if src.exists():
                shutil.copyfile(src,public/"summary"/src.name)
        save(out,public,d,i,cases,p,True)


if __name__=="__main__":
    a=argparse.ArgumentParser(description=__doc__)
    a.add_argument("out",type=Path)
    a.add_argument("--preview",action="store_true")
    a.add_argument("--public",type=Path)
    x=a.parse_args()
    build(x.out,x.preview,x.public)
