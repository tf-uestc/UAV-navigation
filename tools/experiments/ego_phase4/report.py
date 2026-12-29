"""Generate an auditable Chinese report and a small no-image publication."""
from collections import Counter
from pathlib import Path
import argparse
import json
import shutil

from tools.experiments.ego_report.audit import read, require, write_csv
from tools.experiments.ego_report.evidence import file_hash
from .compare import ARMS, SPLITS
from .figures import NAME, REASONS, chart, plot, reason
from .viewer import ROWS, publish

LABEL = {"new36":"新增 36 题", "old15":"第三阶段 15 题", "mixed51":"混合版本 51 题"}
PUBLIC_TABLES = ("trials", "groups", "contrasts", "pairs", "contract_totals", "parent_contract_totals",
                 "failures", "history", "sensors", "responses")


def put(path, text):
    path.parent.mkdir(exist_ok=True, parents=True)
    path.write_bytes((text.rstrip()+"\n").encode("utf8"))


def fmt(v, n=1):
    return "—" if v is None else ("%.*f" % (n,v))


def pct(x):
    return "—" if x is None else "%.2f%%" % (100*x)


def delta(x):
    return "%+.2f" % (100*x)


def interval(pair):
    return "至".join(delta(v) for v in pair)


def listing(items):
    return "、".join("%02d"%x for x in items) or "无"


def table(head, rows):
    def line(values):
        return "| " + " | ".join(str(x).replace("|","／") for x in values) + " |"
    return "\n".join([line(head),line(["---"]+[":---:"]*(len(head)-1))]+[line(r) for r in rows])


def joined(d, scope):
    return d["groups"][scope]


def find(d, scope, a, b):
    t, = (x for x in d["tests"] if (x["phase"], x["base"], x["arm"]) == (scope, a, b))
    return t


def rank(d, scope):
    g = joined(d, scope)
    a, b = g["F3"], g["L1"]
    if a["success"] == b["success"]:
        return f'两组都成功 {a["success"]} 题，成功数持平。'
    high, low = sorted([a, b],key=lambda x:-x["success"])
    return f'{NAME[high["arm"]]} 多成功 {high["success"]-low["success"]} 题。'


def totals(d, scope):
    groups = joined(d, scope)
    return table(["配置","成功","SR ↑","SPL ↑","进圈 ↑","进圈未成 ↓","碰撞 ↓","平均路径 m","平均时间 s","调用","计分费 ¥"],
                 [[NAME[k],f'{g["success"]}/{g["n"]}',pct(g["sr"]),pct(g["spl"]),g["entered"],g["missed"],
                   g["collisions"],fmt(g["path_m"]),fmt(g["wall_s"]),g["calls_total"],fmt(g["cost_total"],5)]
                  for k in ARMS for g in [groups[k]]])


def paired_changes(d):
    """Show all changes in success, not a hand-picked subset of the wins."""
    index = {(x["episode"],x["arm"]):x for x in d["rows"]}
    rows = []
    for parent,arm in (("P3","F3"),("P1","L1")):
        t = find(d,"new36",parent,arm)
        for label,ids in (("由胜转败",t["lost"]),("由败转胜",t["gained"])):
            for i in ids:
                left,right = index[i,parent],index[i,arm]
                require((right["sr"]-left["sr"]) == (1 if label=="由败转胜" else -1),
                        "wrong direction of paired change")
                lost = left if left["sr"]==0 else right
                cause = {"empty_list":"末次候选为空","uncertain":"有候选，声明不确定",
                         "low_score":"有候选，评分偏低"}.get(lost.get("no_site_origin"),reason(lost))
                rows.append([NAME[arm],f'[{i:02d}](plots/case-{i:02d}.svg)',right["name"],label,
                             cause,fmt(lost["closest_m"]),fmt(lost["dts"]),fmt(lost["path_m"])])
    if not rows:
        return "两组与原版本相比，每道题的成败都保持一致。"
    return table(["修复组","题号","目标","相对原版","失败侧终局","最近距 m","终距 m","航程 m"],rows)


def planner_followup(d,base,arm):
    study = find(d,"new36",base,arm)
    avoided = set(study["avoided_planner_end"])
    subset = [x for x in d["rows"] if x["episode"] in avoided and x["arm"]==arm]
    require(len(subset)==len(avoided) and not any(x["planner_end"] for x in subset),
            "unmatched planner outcome")
    if not subset:
        return "本次没有从规划终止转为其他终局的任务。"
    reasons = Counter(reason(x) for x in subset)
    summary = "、".join(f'{label} {n} 题' for label,n in sorted(reasons.items(),key=lambda x:(-x[1],x[0])))
    return f'原先因规划而结束、本次避开该终局的有 {len(avoided)} 题。按本次终局分为{summary}。'


def interruptions(d):
    op=d["ops"]
    labels={"heading_gate":"航向校准未通过","link":"仿真连接断开","sampler":"轨迹采样停滞",
            "vulkan_device_lost":"渲染设备丢失","preflight":"起飞检查未通过","depth_timeout":"规划深度过期",
            "depth_failure":"规划相机异常","telemetry":"遥测异常","lidar":"激光雷达数据异常",
            "clock":"时钟异常","preflight_hold":"起飞前悬停不稳","stationary":"静止校准异常",
            "takeoff":"起飞异常","process":"仿真进程异常","port":"端口等待","motion":"运动异常",
            "odometry":"里程计异常","survey_unavailable":"观察不可用","other":"其他","rpc":"仿真通信异常"}
    counts="、".join(f'{labels.get(key,key)} {value} 次' for key,value in op["interruption_categories"].items())
    text=f'未计分尝试包括{counts}。' if counts else "无未计分尝试。"
    for key in sorted({r["job"] for r in op["heading_recoveries"]}):
        job = next(x for x in d["rows"] if x["job_id"]==key)
        attempts = "、".join(f'第 {r["n"]} 次 {abs(r["residual_deg"]):.2f}°'
                            for r in op["heading_recoveries"] if r["job"]==key)
        text += (f'{NAME[job["arm"]]}第 {job["episode"]:02d} 题在预检时航向偏差超出 3°，'
                 f'需要单独恢复的记录为{attempts}。这些尝试未进入计分，且无模型费用。')
        if key=="F3-41" and op["settling_attempts"]:
            text += ('在最后一个待计分任务上，沿用第一阶段已有的地面静置设置，解锁前从等待 10 秒改为 36 秒。'
                     '两组启动准备时长不同，导航和计分从原定起点检查通过后开始。')
        text += f'实际计分回合的航向偏差为 {abs(job["heading_residual_deg"]):.2f}°。'
    return text


def report(d, cases, public):
    g = joined(d, "new36")
    f, l = g["F3"], g["L1"]
    all51 = joined(d, "mixed51")
    op, audit = d["ops"], d["verification"]
    t = find(d, "new36", "F3", "L1")
    decision = ("本次样本不足以确认其中一种组合有稳定优势。" if t["p_exact"] >= .05 else
                "两组在这批样本中有配对差异，仍需要独立场景和重复种子验证。")
    dest = "tables" if public else "summary"
    html = "index.html" if public else "交互式报告.html"
    points = [
        "# CabinLake 连续导航第四阶段研究报告",
        f'[交互对照与轨迹]({html})　·　[逐回合结果]({dest}/trials.csv)　·　[同题配对]({dest}/pairs.csv)　·　[回复校验]({dest}/responses.csv)',
        "## 先读结论",
        f'在剩余 36 个任务上，**P3 修复版成功 {f["success"]}/36，P1 修复加雷达成功 {l["success"]}/36**。'
        f'{rank(d,"new36")}两组 SPL 分别为 {pct(f["spl"])} 和 {pct(l["spl"])}，碰撞分别为 {f["collisions"]} 和 {l["collisions"]} 次。',
        f'与第一阶段同题比较，P3 从 {g["P3"]["success"]} 题变为 {f["success"]} 题，P1 从 {g["P1"]["success"]} 题变为 {l["success"]} 题。'
        f'P3 的规划终止从 {g["P3"]["planner_end"]} 题变为 {f["planner_end"]} 题，里程耗尽从 {g["P3"]["distance_end_total"]} 题变为 {f["distance_end_total"]} 题。'
        "评估修复效果时，还要追踪避开规划失败后能否找到目标并及时停止。",
        f'把第三阶段已经飞过的 15 题合进来，P3 修复版为 {all51["F3"]["success"]}/51，P1 修复加雷达为 {all51["L1"]["success"]}/51。'
        f'{rank(d,"mixed51")}合计混用了两版回复校验。主要对照仍看新增 36 题。',
        f'两组共同成功 {t["both_success"]} 题、共同失败 {t["both_fail"]} 题。P3 修复版独赢 {t["losses"]} 题，P1 修复加雷达独赢 {t["wins"]} 题。'
        f'双侧精确 McNemar 检验 p = {t["p_exact"]:.4f}。{decision}',
        "![按题集分开的对照图](plots/comparison.svg)",
        "## 1　实验与版本",
        "第一阶段已比较原始 A4、P1 和 P3。第二阶段基于胜出的 P1 测试 B1、B9。第三阶段用 15 道规划困难题做修复和雷达开关对照。第四阶段只补齐其余 36 道，每题计分两次。",
        "本轮从 feat/refactor 的提交 2eea9b7 分出。运行链路为 AirSim、PX4 SITL、MAVROS 与修复版 EGO-Planner，使用 official4 四视角、种子 42 和 B0。F3 是 P3 v3 评分与不确定性决策加深度规划相机。L1 是 P1 v3 优化提示与纠错重试加同一相机和激光雷达。没有启用 B1、B9 或可变步长策略。",
        "两组都采用最新回复校验规则。提示仍请求 landmarks，模型只省略这个列表时可以继续处理，其余格式、目标框、候选编号和独立评分检查照常。旧回执按当时规则复算，不改写结果。",
        "评分采用 900 秒、200 米、24 次观察、32 次模型调用的预算。SR 要求预算内主动停止、三维终距不超过 20 米且未碰撞。OSR 为轨迹曾进入 20 米的比例，含从范围内起飞的情形。SPL 对失败记零，成功按参考距离与实际路径比计分，上限为 1。较短的失败路径不代表更高效率。",
        "实际停止依据来自机载估计。当前确认目标的估距需在 12 米内，且与上一次连续确认的位置相差不超过 3.25 米。评分采用目标真值，控制器只使用观测。评测的 20 米范围没有传入决策或规划。",
        "## 2　新增 36 题",
        totals(d, "new36"),
        f'以 P1 修复加雷达减去 P3 修复版，SR 差 {delta(t["delta_sr"])} 个百分点，同题自助法 95% 区间为 {interval(t["sr_ci"])} 个百分点。'
        f'按目标类别整组重抽样时为 {interval(t["cluster_sr_ci"])} 个百分点。SPL 差 {delta(t["delta_spl"])} 个百分点，区间为 {interval(t["spl_ci"])} 个百分点。',
        "自助法固定种子 42，重抽样 20,000 次。区间描述这组任务的取样波动，没有估计同一任务反复飞行的随机性。只对新增 36 题的主比较给出显著性检验。跨阶段与合计差值仅作描述。",
        f'仅 P3 修复版成功的题号为 {listing(t["lost"])}。仅 P1 修复加雷达成功的题号为 {listing(t["gained"])}。',
        f'首帧存在可比复核请求的同题共有 {t["verifier_available"]} 对，其中四幅输入图逐字节相同的有 {t["identical_views"]} 对。'
        "同题与同种子能约束任务条件，无法让全部感知、生成和控制时序保持一致。",
        "### 与原策略的同题变化",
        table(["范围","历史对照 → 新方案","由败转胜","由胜转败","维持成功","均失败","SR 差，百分点","SPL 差，百分点","原成功保持率"],
             [[LABEL[s], NAME[a]+" → "+NAME[b], r["wins"], r["losses"], r["both_success"], r["both_fail"],
               delta(r["delta_sr"]),delta(r["delta_spl"]),pct(r["retention"])]
              for s in SPLITS for a,b in (("P3","F3"),("P1","L1")) for r in [find(d,s,a,b)]]),
        "历史对照中，P3 到修复版同时包含 EGO 修复和回复校验变化，P1 到修复加雷达还包含传感器变化。单独估计某个模块需要固定其他因素。"
    ]
    for a, b in (("P3","F3"),("P1","L1")):
        q = find(d,"new36",a,b)
        points.append(f'**{NAME[a]} → {NAME[b]}**　新增成功题号为 {listing(q["gained"])}，原本成功而本次未成的题号为 {listing(q["lost"])}。'
                      +planner_followup(d,a,b))
    points.extend([
        "### 新增 36 题中所有成败互换的任务",
        "点题号查看四条实际轨迹。距离列只展示失败的那一次，便于区分全程未接近目标、进入后离开和停止位置偏差。由胜转败时看修复组，由败转胜时看原版。",
        paired_changes(d),
        "### 第一次观察时，差异已经出现了吗？",
        table(["同题对照","两侧有首帧","首帧复核通过","首个动作类型不同","复核四图全同 / 可比","选点完整输入相同 / 可比"],
              [[NAME[a]+" → "+NAME[b],q["initial_n"],
                f'{q["base_first_verified"]} → {q["arm_first_verified"]}',q["first_action_diff"],
                f'{q["identical_views"]}/{q["verifier_available"]}',
                f'{q["proposal_identical_input"]}/{q["proposal_available"]}']
               for a,b in (("P3","F3"),("P1","L1"),("F3","L1"))
               for q in [find(d,"new36",a,b)]]),
        "首帧指起飞校准后、第一段任务航迹下发前的首次观察。复核通过表示系统确认了一个目标估计，仍可能认错物体。"
        "接近目标、前往候选点、补看和停止等动作分开统计。同属前往候选点时不比较字母，因为两次生成的位置可能不同。"
        "完整输入包括当前估计位置、候选信息和图像。相同模板与随机种子不能保证输入相同。",
        "在原版成功、修复组失败，且首帧由通过复核变为未通过的任务中，"
        + "，".join(f'{NAME[b]}涉及 {listing(find(d,"new36",a,b)["lost_both_verification_and_success"])}'
                     for a,b in (("P3","F3"),("P1","L1"))) +
        "。这些题在首段规划前就出现感知差异。仅凭最终成败无法把差异单独归因于 EGO 修复。",
        "## 3　拆开看失败原因",
        table(["方案","起点在圈内","圈外起飞成功","全程未进圈","进圈未成功","规划终止","里程耗尽","格式终止","预算超限"],
             [[NAME[k], z["start_inside"], f'{z["outside_success"]}/{z["outside_starts"]}',z["unreached"],
               z["missed"],z["planner_end"],z["distance_end_total"],z["schema_end_total"],z["over_total"]]
              for k in ARMS for z in [g[k]]]),
        "起点、进入情况与终止原因是不同维度，不宜逐列相加。下面将每次失败只计入一个终止类别。",
        table(["最终原因","P3 修复版","P1 修复加雷达","原 P3","原 P1"],
              [[REASONS.get(k,k)]+[g[arm]["failure_details"].get(k,0) for arm in ARMS] for k in
               sorted(set().union(*(g[a]["failure_details"] for a in ARMS)))]),
        "### 进了范围却没有得分",
        table(["方案","进圈未成","无主决策","未确认目标","只接近","复看未停","已停未得分"],
              [[NAME[k],g[k]["missed"]]+[g[k]["miss_"+v] for v in ("no_decision","no_confirmation",
                "approach_only","recheck","stop_issued")] for k in ARMS]),
        "进圈状态由真实轨迹事后重算。拍摄与指令发出之间可能有延迟，按已发出的动作区分接近与复看。无法据此直接推算放宽停止距离后的成功率。",
        "## 4　规划与探索",
        table(["配置","请求通过 / 总请求","通过率","未知区拒绝","未知拒绝率","补看后通过 / 补看","规划终止","新增覆盖 m²/m","重复访问率"],
              [[NAME[k],f'{z["accepted_total"]}/{z["plans_total"]}',pct(z["plan_rate"]),z["unknown_plans_total"],
                pct(z["unknown_rate"]),f'{z["unknown_retry_pass"]}/{z["unknown_observe"]}',z["planner_end"],
                fmt(z["area_per_m"],2),pct(z["repeat_rate"])] for k in ARMS for z in [g[k]]]),
        f'雷达组 {l["n"]} 回合共发布 {l["published"]:,} 次扫描，实际融合 {l["fused"]:,} 次，融合点数 {l["points_fused"]:,}。'
        "点云更新 EGO 局部障碍地图，参与轨迹检查和重规划。上层候选生成仍由视觉栅格驱动，VLM 不直接读取点云。",
        f'上层检查到 P3 修复版 {f.get("empty_lists",0)} 次、P1 修复加雷达 {l.get("empty_lists",0)} 次候选列表为空，其中当前位置上下左右均无可走邻格的分别为 {f.get("empty_isolated",0)}、{l.get("empty_isolated",0)} 次。'
        "没有候选与有候选却未选出是两类问题。重复访问以水平 2.5 米内再次观察计，新增覆盖为首帧后新增面积除以飞行里程。",
        f'其中四个邻格都有覆盖标记、却都被净空条件排除的观察分别为 {f.get("empty_clearance_block",0)}、{l.get("empty_clearance_block",0)} 次。'
        "候选程序在 0.5 米栅格上按上下左右搜索，第一步要求邻格有覆盖标记，且与障碍相距至少 7 格。覆盖标记包含起点附近的初始化区域，不能视作传感器对空旷程度的保证。若没有一个邻格通过，上层就无法向外搜索。"
        "这些数字按观察计数，包含同一回合里的补看。交互报告中点开“未完成的原因”下方的题号，可以查看每次列表为空时的局部栅格和对应的飞行时刻。",
        "单独看雷达，应回到第三阶段同提示配对。P1 修复从 1/15 变为 3/15，P3 修复从 4/15 变为 2/15。P3 的未知区拒绝由 71/894 降到 30/726，成功数仍下降。局部可规划与任务最终成功需要分开评估。",
        "## 5　选点、纠错与地标字段",
        table(["方案","有候选观察","首次有效率","重试次数","重试有效率","最终有效率","直接移动","评分移动","补看","目标复核调用"],
              [[NAME[k],z["opportunity_total"],pct(z["first_pick_rate"]),z["retry_total"],pct(z["retry_rate"]),
                pct(z["final_pick_rate"]),z["direct_motion_total"],z["rank_motion_total"],z["look_total"],z["verifier_calls_total"]]
               for k in ARMS for z in [g[k]]]),
        "选点率只用有候选且发起提议请求的观察作分母。直接移动与评分移动都要求发出对应指令、存在样条轨迹且观察间实际位移至少 0.5 米。目标框通过格式校验并不确保目标复核通过。",
        table(["配置","无选点终止","末次候选为空","有候选且声明不确定","其余最高分低于 0.4","其他","几何回退后移动"],
              [[NAME[k],sum(q.values()),q.get("empty_list",0),q.get("uncertain",0),q.get("low_score",0),
                q.get("no_proposal",0)+q.get("other",0),g[k]["geometry_motion_total"]]
               for k in ARMS for q in [g[k]["no_site_origins"]]]),
        "无选点终止按最后一次提议的证据分类。先检查候选列表，再检查模型是否显式声明不确定，最后看最高分。模型可以给出合法编号，但仍触发不确定性策略。该表描述当时的状态，不能据此推断强制执行该选点会成功。",
        table(["第四阶段","提议回执","首答新通过","重试新通过","涉及回合","关联动作","直接移动","评分移动","省略但仍无效"],
              [[NAME[k],v["requests"],v["first"],v["second"],v["cases"],v["linked"],v["model_move"],
                v["score_move"],v["still_invalid"]] for k in ("F3","L1") for v in [g[k]["schema"]]]),
        "这里对同一条原始回复分别应用两版校验。旧版会拒绝而新版接纳的回复计为新通过。首次回复被接纳后，旧规则本可能调用第二次模型，无法用现有航迹反推旧规则的最终结果。"
    ])

    for k in ("F3","L1"):
        v = g[k]["schema"]
        moves = "、".join(f"{key} {value} 次" for key,value in v["actions"].items()) or "无"
        points.append(f'{NAME[k]} 的新通过回复涉及任务 {listing(v["episodes"])}。关联动作记录为 {moves}。'
                      f'这些任务中最终成功 {v["successful_cases"]} 题，无法将其全部归因于字段变化。')
    points.extend([
        "基于 725 条旧提议回执单独复核，只有 18 条会由旧规则拒绝转为通过，全部来自 P1 系列。其中 8 条提出移动航点、10 条要求复核目标。原 P1 的 08 与 14、第三阶段 P1 修复加雷达的 02 曾在同一步连续两次只缺地标列表。第四阶段没有重复跑第 02 题。",
        "## 6　第三阶段对应 15 题",
        totals(d, "old15"),
        "这批任务按第一阶段的规划问题筛选，地标列表为必填。与新 36 题的难度和协议均不同，两批之间的成功率之差不能解释为改校验规则的净收益。",
        "## 7　合并 51 题与原有方案",
        totals(d, "mixed51"),
        table(["历史配置","成功数","SR","SPL","OSR","碰撞"],
              [[q["label"],q["success"],pct(q["sr"]),pct(q["spl"]),pct(q["osr"]),q["collisions"]]
               for q in d["history"]]),
        "每一行覆盖同一组 51 个题号。第三阶段重复出现在历史对照和这里的 15 题只计一次。离散 A4、第一阶段三组和第二阶段 B1、B9 全部复用旧记录。离散和连续评测的运动与预算口径有差别，离散成绩只供背景参考。",
        "## 8　典型任务",
        "示例按发生碰撞、地标列表省略、两侧各自独赢、共同成功、进圈后失败等类型自动挑选，用来定位过程。主统计始终使用全部配对任务。"
    ])
    for case in cases:
        i = case["episode"]
        points.append(f'### 第 {i:02d} 题 · {case["name"]} · {case["label"]}')
        rows = {r["arm"]:r for r in d["rows"] if r["episode"] == i}
        points.append("".join(f'{NAME[k]}{reason(r)}，最近距目标 {r["closest_m"]:.1f} 米，'
                              f'终点距目标 {r["dts"]:.1f} 米，航程 {r["path_m"]:.1f} 米，'
                              f'成功通过 {r["accepted"]}/{r["plans"]} 次规划请求。'
                              for k in ("F3","L1") for r in [rows[k]]))
        if i == 14:
            p3 = sorted([s for s in d["steps"] if s["job_id"] == "F3-14"], key=lambda s:s["step"])
            p1 = sorted([s for s in d["steps"] if s["job_id"] == "L1-14"], key=lambda s:s["step"])
            require(len(p3)==2 and all(s["n_choices"]==4 for s in p3) and
                    [s["max_score"] for s in p3]==[.1,.2] and p3[-1]["uncertain"] is True and
                    p1[-1]["stop"] and p1[-1]["verified"] and any(q["job_id"]=="L1-14" and
                    q["changed"] and q["action"]=="stop" for q in d["changes"]), "case 14 changed")
            points.append("第一阶段 P1 在本题因连续两次省略地标列表而退出。本轮 P1 雷达组最后一次主观察也省略了该字段，但目标框通过复核，控制器发出停止。P3 修复版前两次观察各有 4 个候选，先后给出 A 和 D，最高分为 0.1 和 0.2。首次因低分补看，第二次还明确表示不确定，最终没有前往候选点。两个模型回复都含有效编号。")
            points.append("这个案例展示了字段校验与移动门槛的区别。两次 P1 飞行走过的轨迹不同，无法据此把成功全部归给字段放宽或点云融合。")
        points.append(f'![第 {i:02d} 题航迹](plots/case-{i:02d}.svg)')
    sec = op["seconds_by_concurrency"]
    points.extend([
        "## 9　运行审计和费用",
        f'实际计分 72 回合，总尝试 {op["attempts"]} 次，另有 {op["attempts"]-72} 次未计分。'
        f'队列自首次尝试起至末次完成共 {op["hours"]:.2f} 小时。三路、两路、一路并发分别持续 {sec["3"]/3600:.2f}、{sec["2"]/3600:.2f}、{sec["1"]/3600:.2f} 小时。'
        "动态上限为三路，资源压力或基础设施异常时允许降级。未重复计分。",
        interruptions(d),
        f'Windows 复算 {audit["samples"]:,} 条飞行采样，核对 {audit["bsplines"]:,} 条样条事件和 {audit["depth_frames"]:,} 帧深度。'
        f'最长采样间隔 {audit["max_gap_s"]:.3f} 秒。逐条重建 {audit["proposal_texts"]} 次提议文本，含 {audit["corrective_texts"]} 次纠错，另核对 {audit["verification_calls"]} 次目标复核。',
        table(["项目","实际调用","回执估算费用，元"],[
            ["前三阶段",op["previous_calls"],fmt(op["previous_cny"],7)],
            ["本轮已计分回合",audit["calls"],fmt(audit["finished_cny"],7)],
            ["本轮未计分尝试",op["extra_calls"],fmt(op["extra_cny"],7)],
            ["本轮合计",op["requests"],fmt(op["actual_cny"],7)],
            ["累计",op["total_calls"],fmt(op["total_cny"],7)]]),
        "费用按模型回执的输入、缓存和生成用量与原定单价核算，不含 GPU 租用费用。账本包含此前用量，汇总 51 题没有二次计费。"
        f'飞行代码 SHA-256 为 `{audit["revision"]}`。原始回执、账本、采样与案例图保存在独立本地结果目录。公开版只含筛选后的数值记录、图表和方法。',
        "## 10　下一步如何验证",
        "1. 先复核本次成功转失败的配对，区分候选为空、模型决策变化、先进入后离开和规划终止。仅在同一版本重复独赢样本能更好估计单次波动。",
        "2. 要检验地标列表规则的净效应，优先针对 08、14 和 02 固定同一模型、传感器与 EGO 版本，仅切换是否必填。记录首答、重试和最终动作，避免把旧回复复核当成新飞行。",
        "3. 要检验雷达，保持 P1 或 P3 不变，只切换点云融合，并比较每百次规划拒绝、可执行距离、碰撞和成功。若主要失败发生在上层候选生成，应独立研究候选栅格更新。",
        "4. 只有在校验版本统一、重复观察一致后，再考虑复现实验或其他场景。以上均为后续建议，本轮未追加这些飞行。"
    ])
    return "\n\n".join(points)


def write_reports(dest, public):
    data = read(dest/"summary/dataset.json")
    require(file_hash(public/"queue.csv") == file_hash(dest/"protocol/queue.csv"), "published schedule")
    put(dest/"protocol/实验协议.md", (public/"protocol.md").read_text(encoding="utf8"))
    put(dest/"protocol/补测前对照.md", (public/"history.md").read_text(
        encoding="utf8").replace("](protocol.md)", "](实验协议.md)"))

    cases = read(dest/"summary/cases.json")
    require(len(data["rows"]) == 204 and data["ops"]["completed"] == 72, "unsealed study")
    plotdir = dest/"plots"
    plotdir.mkdir(exist_ok=True)
    chart(data,plotdir/"comparison.svg")
    for i in range(51):
        plot(data,i,plotdir)
    (public/"plots").mkdir(parents=True, exist_ok=True)
    for name in ["comparison.svg"]+["case-%02d.svg"%i for i in range(51)]:
        shutil.copyfile(plotdir/name,public/"plots"/name)
    (public/"tables").mkdir(exist_ok=True)
    for name in PUBLIC_TABLES:
        target = public/"tables"/(name+".csv")
        if name == "trials":
            write_csv(target,[{k:r.get(k) for k in ROWS} for r in data["rows"]])
        else:
            shutil.copyfile(dest/"summary"/(name+".csv"),target)
    for local in (False,True):
        folder, html = (dest,"交互式报告.html") if local else (public,"index.html")
        study = "综合研究报告.md" if local else "研究报告.md"
        put(folder/study,report(data,cases,not local))
        subset = joined(data,"new36")
        body = [
            "# 第四阶段 · 连续导航补测",
            f'**新增 36 题**　P3 修复版 {subset["F3"]["success"]}/36，P1 修复加雷达 {subset["L1"]["success"]}/36。{rank(data,"new36")}',
            f'先看 [交互式报告]({html})，选择同一题即可同步回放两条路径、距离曲线和决策过程。详细指标、配对变化和费用见 [研究报告]({study})。',
            "先比较第四阶段的 36 题，再查看第三阶段的 15 题。修复版本合计覆盖 51 题，其中旧 15 题地标字段必填，新增 36 题允许省略。原 P1 与原 P3 全部复用第一阶段。",
            "![配置对照](plots/comparison.svg)",
            "## 分题航迹",
            "　".join(f'[{i:02d}](plots/case-{i:02d}.svg)' for i in range(51))]
        if local:
            body.extend(["## 复核文件",
                         "[协议](protocol/实验协议.md)　·　[排队顺序](protocol/queue.csv)　·　[逐题数据](summary/trials.csv)　·　[回执校验](summary/responses.csv)　·　[配对表](summary/pairs.csv)　·　[复核说明](复核说明.md)"])
        else:
            body.extend(["## 数据与复核",
                         "[协议](protocol.md)　·　[排队顺序](queue.csv)　·　[历史依据](history.md)　·　[逐题结果](tables/trials.csv)　·　[配对表](tables/pairs.csv)　·　[回执校验](tables/responses.csv)",
                         "下载 index.html 可离线运行。公开版不含原始图像、云端回执、私有访问配置或运行账本。"])
        put(folder/("阅读指南.md" if local else "README.md"),"\n\n".join(body))
    put(dest/"复核说明.md", """# 离线复核

从本轮工作树根目录使用原测试环境运行。三个位置参数依次为第四阶段、前两阶段、第三阶段本地结果目录。需保留最初下载的 CabinLake 验证集。不要将旧 15 题与新 36 题视为单次统一版本实验。

1. 用 `python -m tools.experiments.ego_report.evidence verify ../ego-phase4-results/raw ../ego-phase4-results/bundles` 检查分片、恢复证据。
2. 用 `python -m tools.experiments.ego_phase4.analysis ../ego-phase4-results ../ego-full-results ../ego-phase3-results` 从原始回合重新计算指标。保留 `protocol/queue.csv`、`audit/interruptions.json` 和 `bundles/masks.xz`。
3. `tools.experiments.ego_phase4.cases` 从完整统计结果选择实例，`tools.experiments.ego_phase4.report` 生成本地与公开报告。单视角图像另由受控导出器校验。
4. 本地归档仅保留可复核的日志、轨迹、计费回执、位图和必要案例图。不会存入长效凭据、完整场景、依赖目录或全部原始图像。原 15 题和第一阶段仍用原归档核验。分片号与压缩包 SHA-256 均只用于完整性校验。

## 关机与费用

按用户最后的关机要求，先确认全部成绩、压缩分片、账本和选取的图像已经同步且校验通过，再清理临时授权并从 SSH 调用实例自带的关机命令。关机后进行命令行连通性复查，保留实例和数据盘，详见 [关机记录](audit/instance.json)。连接状态和服务商账单是两种证据。若记录中未单独核验账单，不能将断联时间当作账单结算时间。

命令用法可查阅 [AutoDL 的关机说明](https://api.autodl.com/docs/save_money/)。平台关机与数据保留规则见 [官方快速入门](https://www.autodl.com/docs/quick_start)。
""")
    publish(dest,public)
    print("report", file_hash(dest/"综合研究报告.md"))


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("dest", type=Path)
    p.add_argument("--public", type=Path, default=Path("docs/ego-phase4"))
    write_reports(**vars(p.parse_args()))
