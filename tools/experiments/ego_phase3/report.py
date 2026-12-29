"""Chinese study report. Requires all 60 paired scores and post-run interpretation."""
from datetime import datetime,timedelta,timezone
from statistics import mean

from .cases import choose
from .explain import ids, pct, ci, num, resolution, synopsis
from .figures import ARMS,NAMES,label
from .measures import HEADS,ORDER

ZONE=timezone(timedelta(hours=8))


def moment(t):
    return datetime.fromtimestamp(t,tz=ZONE).strftime("%Y-%m-%d %H:%M:%S")


def table(headers,rows):
    def line(items):
        return "| "+" | ".join(str(x).replace("|","/").replace("\n"," ") for x in items)+" |"
    return "\n".join([line(headers),line(["---"]+["---:"]*(len(headers)-1)),*[line(r) for r in rows]])


def arm(k):
    return f"{k} · {ARMS[k]}" if k[0]!="P" else ARMS[k]


def arm_table(g,cols,func,order=ORDER):
    return table(["方案",*cols],([arm(k),*func(g[k])] for k in order))


def context_table(d):
    return table(["范围","方案","成功","成功率 ↑","进入率 ↑","SPL ↑","碰撞 ↓"],
                 [[r["stage"],r["label"],str(r["success"])+"/51",pct(r["sr"],2),pct(r["osr"],2),
                   pct(r["spl"],2),r["collisions"]] for r in d["history"]])


def pairs(d):
    tests=d["tests"]
    return table(["变更方向","新增","丢失","均成功","均失败","成功率差 / 百分点","95% 配对区间 / 百分点",
                  "原始 p","校正 p","SPL 差 / 百分点","碰撞数差"],[
        [t["base"]+" → "+t["arm"],t["wins"],t["losses"],t["both_success"],t["both_fail"],
         f'{100*t["delta_sr"]:+.1f}',ci(t["sr_ci"]),num(t.get("p_exact"),4),num(t.get("p_holm"),4),
         f'{100*t["delta_spl"]:+.1f}',f'{round(t["delta_collision"]*15):+d}'] for t in tests])


def operation_text(d):
    v=d["verification"]
    o=d["ops"]
    by=o["seconds_by_concurrency"]
    notes=[
        f'正式队列从北京时间 {moment(o["began"])} 运行至 {moment(o["ended"])}，历时 {o["hours"]:.2f} 小时。三槽同时占用 {by["3"]/60:.1f} 分钟、两槽 {by["2"]/60:.1f} 分钟、一槽 {by["1"]/60:.1f} 分钟。槽位占用包含启动与退出。'
        f'调度器降档 {o["admission_events"].get("decrease",0)} 次、升档 {o["admission_events"].get("increase",0)} 次。显存观测峰值 {o["max_vram_mib"]:,} MiB，GPU 观测最高 {o["max_temp_c"]} °C。',
        f'一共启动 {o["attempts"]} 次，完成 60 次正式计分，另有 {o["attempts"]-60} 次为没有封存成绩的中断。已计分的失败从未重跑。中断不进成功率分母，其费用和耗时计入总消耗。'
        f'其中 {o["preflight_interruptions"]} 次发生在通过起点检查之前，{o["interruption_categories"].get("vulkan_device_lost",0)} 次在渲染日志中查到 Vulkan 设备丢失。中断合计占用 {o["interrupted_s"]/60:.1f} 槽位分钟，并行时会有重叠。'
        '恢复可能改变当次视觉输入与模型回复。若中断与负载或场景相关，重启幸存的回合仍可能带有偏差。',
        f'正式成绩合计 {v["calls"]} 条计量回执，其中主策略 {v["proposal_texts"]} 次，包含纠错 {v["repeat_texts"]} 次，独立目标复核 {v["verification_calls"]} 次。未计分中断另有 {o["extra_calls"]} 次。'
        f'第三阶段约 {o["actual_cny"]:.7f} 元，分为计分 {v["finished_cny"]:.7f} 元和中断 {o["extra_cny"]:.7f} 元。前两阶段 {o["previous_calls"]:,} 次请求共 {o["previous_cny"]:.6f} 元。'
        f'合计 {o["total_calls"]:,} 次、{o["total_cny"]:.7f} 元，低于共同的 10 元上限。按输入、缓存及输出用量核算，实际金额以服务商账单为准。模型费用不包含租用 GPU，实例按用户后续要求保持开机。',
        f'本地逐回合核对 {v["samples"]:,} 个采样点，最大间隔 {v["max_gap_s"]:.3f} 秒。最大起点偏差 {v["max_initial_m"]:.3f} 米、航向误差 {v["max_initial_deg"]:.2f}°。'
        f'累积记录 {v["bsplines"]:,} 条样条、{v["depth_frames"]:,} 帧有效规划深度、{v["grid_count"]:,} 张上层可见网格。'
        f'检查 30 条同题旧记录的事件和轨迹，按初始提示及具体纠错原因重建旧提议文本 {v["previous_texts"]} 条和本轮提议文本 {v["proposal_texts"]} 条。'
        '另外筛查请求中的标注字段和目标坐标字面量。该核验针对记录的文本与数据接口，无法从压缩摘要证明每个输入像素的内容。',
        f'飞行代码指纹为 `{v["revision"]}`。每个回合都有独立目录和证据摘要。每个活动槽位使用独立场景进程、PX4 系统编号、MAVROS 端口、ROS 主节点与地图。分片校验后在 Windows 重新计算结果。']
    return "\n\n".join(notes)


def guide(d,public):
    f=synopsis(d)
    html="index.html" if public else "交互式报告.html"
    md="研究报告.md" if public else "综合研究报告.md"
    root="tables" if public else "summary"
    prefix="" if public else "protocol/"
    parts=["# 第三阶段 · 从哪里开始",
      "本次只做 CabinLake 的 15 道历史故障题。先看同一提示下加雷达的变化，再看修复前后的差异。",
      "**"+f["lead"]+"** "+f["evidence"],
      f'1. 用浏览器打开[交互式报告]({html})。先看“结论”，再到“同题对照”切换两组。点击题号或成绩可查看轨迹和观察记录。',
      f'2. 阅读[中文研究报告]({md})，查看失败原因、原始与校正后的统计量、终点误差及研究建议。',
      f'3. [选题依据]({prefix}selection.csv)和[实验协议]({prefix}实验协议.md)说明为什么选这 15 题，为什么不直接外推到全量。',
      f'4. 使用[分组汇总]({root}/groups.csv)、[逐题结果]({root}/trials.csv)、[配对比较]({root}/contrasts.csv)及[雷达验收]({root}/sensors.csv)核对数字。',
      "## 方案对照",
      table(["编号","提示机制","规划版本","输入传感器","数据来源"],[
            [k,"纠错重试" if k.endswith("1") else "评分与不确定性",
             "第一阶段" if k[0]=="P" else "修复版","深度 + 雷达" if k[0]=="L" else "深度",
             "历史同题记录" if k[0]=="P" else "第三阶段新运行"] for k in ORDER]),
      "只比较雷达时看 F1 对 L1、F3 对 L3。只比较提示时看 F1 对 F3、L1 对 L3。旧 P1 与 F1、旧 P3 与 F3 的差别还包含选题、场景运行波动和多项工程改动。",
      "![六组概览](plots/comparison.svg)",
      "## 前两阶段回顾",
      "下面只列每组完整的 51 题。第一阶段 P1 在连续规划三组中成功最多，直接作为第二阶段的 B0。离散 A4 和 B0 都没有另跑。两阶段共 255 个计分回合，第三阶段只在其中选出的 15 道题上新增 60 个回合。",
      context_table(d),
      "## 看懂容易混淆的数字",
      "进入表示飞行途中曾到达距真实目标 20 米内，成功还需要在范围内主动停止、无碰撞且未超预算。无人机看不到真实距离。它按机载估距 12 米和连续两次确认位置相差最多 3.25 米来决定是否停止。",
      "里程从规定起点累计，绕行和折返也计算在内。机载里程计达到 200 米时结束，仿真器记录的累计路程可能略有差别。单次规划通过只说明轨迹被接受，无法保证飞完，更不保证任务成功。",
      "## 对应代码与复核",
      "从 feat/ego-fix 的 `b1007be` 继续开发，第三阶段飞行版本为 `584888b`。实验后续提交用于离线分析。原始控制与停止规则可查看 `navigation_core/continuous.py`。短段制动和末端停稳分别见 `adapters/airsim/ego.py` 与 `external/ego-planner/end-settle.patch`。雷达配置见 `adapters/airsim/lidar_profile.py`。",
      "第三阶段调度入口为 `tools.experiments.ego_support.dispatch`，使用 `--phase3 --schedule dynamic --workers 3 --limit 60`。这是调度参数摘要。选题、组别和上轮账本校验见 `tools/experiments/ego_phase3/cohort.py`。核验、指标和统计位于同目录的 `verify.py`、`analysis.py` 和 `measures.py`。",
      "拿到本地归档与前两阶段数据后，可用 `tools.experiments.ego_phase3.archive reproduce` 在临时目录还原证据并对照复算结果。公开表格包含成绩和诊断，无法代替原始证据完成这一步。"]
    if public:
        parts.extend(["GitHub 会显示 HTML 源码。下载单个 index.html 后用浏览器打开即可离线交互。公开版不含实验原图、完整模型回执、系统路径或鉴权信息。",
                     "[前两阶段 255 回合报告](https://github.com/tf-uestc/UAV-navigation/tree/feat/ego-full/docs/ego-full)"])
    else:
        parts.extend(["[本地校验记录](audit/verification.json)和[复核说明](复核说明.md)解释了账本、原始证据与恢复方法。",
                      "前两阶段结果保留在并列目录 ego-full-results。正式评分使用全部轨迹点。浏览器只显示抽稀轨迹和少量真实任务视图。"])
    return "\n\n".join(parts)+"\n"


def report(d,discussion,public):
    g=d["groups"]
    v=d["verification"]
    s=synopsis(d)
    prefix="" if public else "protocol/"
    page="index.html" if public else "交互式报告.html"
    tables="tables" if public else "summary"
    rows=d["rows"]
    term=[r for r in d["effects"] if r["metric"] in ("sr","collision","unknown_plans","planner_end")]
    terms={"lidar":"雷达平均效应","P3_minus_P1":"P3 相对 P1","difference_of_differences":"两种提示下的雷达变化之差"}
    measures={"sr":"成功率 / 百分点","collision":"碰撞率 / 百分点","planner_end":"规划中止率 / 百分点",
              "unknown_plans":"每题未知拒绝次数"}
    def fx(a,k):
        scale=1 if k=="unknown_plans" else 100
        return f"{scale*a:+.2f}"
    parts=["# CabinLake 连续导航第三阶段研究报告",
           f'[交互式报告]({page})　·　[实验协议]({prefix}实验协议.md)　·　[选题清单]({prefix}selection.csv)　·　[对照表]({tables}/groups.csv)',
           "**"+s["lead"]+"** "+s["evidence"],
           "## 1　先读结果",
           "15 个任务各执行四次，合计 60 个正式回合。旧 P1、P3 各取第一阶段的同题记录，没有再次运行。选出的任务集中暴露过规划问题，不能把本轮成功率当成 51 题的全量成功率。",
           "![按组对比成功、进入、规划拒绝与碰撞](plots/comparison.svg)",
           "P1 v3 使用改写后的首次提示，若返回格式或字段有误，按具体原因再请求一次。P3 v3 还要求对每个候选观测位置独立打分。需要选取下一视点时，若最高分至少为 0.4 且模型未声明不确定，则按分数排序。否则进入补看或停止搜索的逻辑。所有组均关闭 B1、B9，使用相同的目标复核流程。",
           "F1、F3 为同一修复版规划器，使用独立前向深度相机。L1、L3 在相应 F 组上增加 3D 激光雷达，编号的数字表示所用提示。语义模型仍接收相同类型的四路任务图像和上层地图。新组没有引入可变步长模式。",
           arm_table(g,["成功 ↑","成功率 ↑","SPL ↑","进入 ↑","进入未成功","碰撞 ↓","均程 m","均时 s","终距 m ↓"],
              lambda x:[f'{x["success"]}/15',pct(x["sr"],2),pct(x["spl"],2),x["entered"],x["missed"],x["collisions"],
                        num(x["path_m"],1),num(x["wall_s"],1),num(x["dts"],1)]),
           "成功需要在目标三维 20 米内主动停止，且未碰撞、未超预算。进入率计算全程曾到达该范围的比例。单题 SPL 等于成功指示量乘以参考路径长度与实际长度之比，最高为 1。路径短或耗时少也可能是提前失败，宜和成功情况一起看。",
           *[x[2] for x in s["findings"][:2]],
           "### 研究判断与后续建议",discussion.strip(),
           "### 附表　此前在全场景 51 题上做到了什么",
           "这张表单独列出完整场景。第一阶段完成三个连续方案各 51 题，按成功率选出 P1。第二阶段复用它作为 B0。B1 在拒选时尝试回退，B9 在终止前尝试接管。两者的成功数均少于 B0。离散 A4 来自更早的存档，没有再次调用模型。不要用下表的 51 题与本次 15 题计算提升幅度。",
           context_table(d),
           "## 2　同一任务上哪些结果翻转",
           "差值均为右组减左组。前两行比较是否加雷达，随后两行比较提示。后四行使用历史对照，只作描述。表内区间以任务为单位，使用 20,000 次配对自助抽样，种子 42。",
           pairs(d),
           table(["变更方向","新增成功题号","丢失成功题号","原成功保留率","规划中止减少的题","新出现规划中止的题"],[
               [t["base"]+" → "+t["arm"],ids(t["gained"]),ids(t["lost"]),pct(t["retention"]),
                ids(t["planner_end_fewer"]),ids(t["planner_end_more"])] for t in d["tests"]]),
           "两组比较只有一侧成功的任务才进入双侧精确 McNemar 检验。雷达与提示分别构成两项比较的检验族，在各族内做 Holm 校正。15 道题中每 1 题对应 6.67 个百分点。没有显著差异不能证明等效。若同题成功指示完全一致，百分位自助区间会退化到零，不能据此认为总体差异的误差为零。",
           "### 同一题是否给模型看了完全相同的输入",
           "按首次观察的首个请求核对。每项是满足条件的配对题数。完整输入按发送前记录的请求摘要比较，图像按复核模块实际发送的四幅编码图逐幅比较。没有请求的样本不计入相应分母。",
           table(["对照","均有提议","提议文本相同","提议输入相同","均有复核","复核文本相同","四图完全相同","复核输入相同"],[
                [q["base"]+" → "+q["arm"],q["proposal_available"],q["proposal_identical_text"],
                 q["proposal_identical_input"],q["verifier_available"],q["verifier_identical_text"],
                 q["all_views_identical"],q["verifier_identical_input"]] for q in d["tests"]]),
           "冻结的是提示模板，当前位置和候选列表会随采集更新。编码图不同也可能只有少量像素变化。一次同题配对能检验这次实际运行的差异，无法单独估计完全相同输入下模型的随机波动，或同一配置重飞的成功概率。",
           "第 24 题的旧 P1 和纯深度修复版第一次都选 A，第二次候选位置已有差别。旧版选 A，最后在距目标 12.14 米处成功停止。修复版选 D，随后连续选 B，最近为 24.30 米，最终耗尽里程。该题水平定位误差从 4.16 米降到 0.16 米，后续路线却没有把飞机带进目标范围。这里的里程指累计飞行距离，折返也累计。该次里程计记录 200.07 米，仿真器复算 208.06 米。",
           "### 两个提示一起看",
           "在每道题内先计算两种提示下的雷达差，再取平均。提示效应同理。交互项按 (L3 − F3) − (L1 − F1) 计算。每个效应都只有 15 个独立抽样单位。最后一列给出每次删除一道题后的最小和最大均值。",
           table(["对比","指标","差值","95% 配对区间","逐题删除范围"],[
                 [terms[r["term"]],measures[r["metric"]],fx(r["delta"],r["metric"]),
                  ci(r["ci"],1 if r["metric"]=="unknown_plans" else 100,2),
                  fx(min(r["leave_one_out"]),r["metric"])+" 到 "+fx(max(r["leave_one_out"]),r["metric"])] for r in term]),
           "## 3　规划器和雷达实际改变了什么",
           "### 请求层",
           arm_table(g,["规划通过 / 请求","通过率 ↑","未知拒绝","未知占比","等待超时","样条超限","占用或终点无效","补看重试通过 / 补看"],
             lambda x:[f'{x["accepted_total"]}/{x["plans_total"]}',pct(x["plan_rate"],2),x["unknown_plans_total"],
                       pct(x["unknown_rate"],2),x["timeouts"],x["outside_limits"],x["occupied"],
                       f'{x["unknown_retry_pass"]}/{x["unknown_observe"]}']),
           "一条上层导航指令可能分成多个局部航段。请求通过表示收到可跟踪样条。之后的控制失败、占据变化或错停仍可导致任务失败。未知拒绝率的分母包含补看重试，补看后只在同一局部航段内追踪下一次规划结果。不同策略飞行距离不同，拒绝总数和比例都受实际路线影响。",
           "### 终局层",
           arm_table(g,["规划中止","其中未知","其中超时","其中超限","其中跟踪偏差","达到资源限制","区外停止","进入后成功率"],
            lambda x:[x["planner_end"],x["unknown_end"],x["timeout_end"],x["limit_end"],x["tracking_end"],
                      x["categories"].get("limit",0),x["stopped_outside"],pct(x["stop_given_enter"])]),
           *[resolution(d,b,k) for b,k in (("P1","F1"),("P3","F3"),("F1","L1"),("F3","L3"))],
           "每个失败回合依据最后一次终止原因分类，不能反推唯一根因。详细数据见[失败分解]("+tables+"/failures.csv)。",
           "### 进入 20 米后为什么还会失败",
           "评测使用真实位置与最近目标标注之间的 20 米半径。控制器不知道这个距离，只比较机载位置与自己估计的目标点。要发出停止指令，当前估计距离最多为 12 米，且连续两次确认的位置相差最多 3.25 米。若估计距离仍大于 12 米，就继续接近。四组与旧对照沿用相同门槛。",
           arm_table(g,["进入未成功","范围内无决策","未确认","仅接近","已复看","已发停止","另计稳定仍接近"],
            lambda x:[x["missed"],x["miss_no_decision"],x["miss_no_confirmation"],x["miss_approach_only"],
                      x["miss_recheck"],x["miss_stop_issued"],x["miss_stable_approach"]]),
           "这是对进入未成功回合的事后分解。发出停止仍未成功的先单列。其余按 20 米内拍摄且实际发出了动作的主观察，依次区分无决策、无确认目标、确认后只有接近动作、进入近距复看但未停止。中间五列互斥。末列额外标出两次连续确认相差不超过 3.25 米、第二次在范围内仍被要求接近的回合，可与前面重叠。这里只描述记录，无法据此推算放宽门槛后的得分。",
           "例如[第 24 题](plots/case-24.svg)，P1 加雷达组末两次垃圾桶位置报告仅相差 0.37 米。最后一次拍摄时，离最近标注 12.87 米，机载估距仍约 12.24 米。控制器发出接近指令，随后因未知空间拒绝耗尽重规划机会。P3 纯深度组曾到达 11.12 米，但范围内没有确认目标。两组都进入过 20 米，问题分别出在接近动作和目标确认。采集与实际派发有时差，动作分类以控制器回执为准。",
           "### 定位、短段和实测融合",
           arm_table(g,["水平误差 m ↓","终点位置误差 m ↓","内外判断不一致","仿真时间比","跟踪偏差次数","平均里程计 m"],
            lambda x:[num(x["rms_xy_m"]),num(x["end_error_m"]),x["gap_disagreement"],num(x["rtf"],3),x["tracking_faults"],
                      num(mean(r["odometry_path_m"]for r in rows if r["arm"]==x["arm"]),1)]),
           "水平误差先对每次飞行求平面位置均方根，再做组平均。终点位置误差是机载估计与仿真器位置间的三维差，和距任务目标的终距含义不同。内外不一致指两个位置分别对照同一目标时，对是否位于 20 米内判断不同。仿真时间比是记录段中仿真时间增量与实际耗时之比，接近 1 表示接近实时。",
           arm_table(g,["深度帧","地图次数","发布帧","融合帧","确认帧回波点","融合占比","20–36 cm 短规划","宽限停稳","初始近点拒绝"],
            lambda x:[f'{x["depth_frames_total"]:,}',x["map_resets_total"],f'{x["published"]:,}',f'{x["fused"]:,}',
                      f'{x["points_fused"]:,}',pct(x["fused_share"]),x["short_plans"],x["settled_wide"],x["skipped"]],HEADS),
           f'全部 {v["lidar_runs"]} 个雷达回合均通过传感器预检、地图预热和终局融合计数核验。纯深度组未出现雷达事件。共 {v["fused"]:,} 个扫描回执，携带 {v["points"]:,} 个有效回波点。'
           '同一障碍会被反复扫描，这些计数不代表独立体素数。短规划只计已接收且初始请求在 20 厘米至不足 36 厘米的轨迹。宽限停稳只计在 18 厘米外至 25 厘米内确认的原航段端点。',
           "## 4　探索与模型决策",
           arm_table(g,["新增面积 / 路程 m²/m","最接近时净推进 / 路程","重复访问率","首次选点率","纠错有效 / 重试","直接选点","评分派发","评分改选","补看"],
             lambda x:[num(x["area_per_m"]),num(x["progress_per_m"],3),pct(x["repeat_rate"]),pct(x["first_pick_rate"]),
                       f'{x["retry_valid_total"]}/{x["retry_total"]}',x["model_move_total"],x["score_move_total"],
                       x["score_changed_total"],x["look_total"]]),
           "新增面积来自上层观察网格去重后的并集，扣除第一张网格覆盖，按总路程归一。这不是三维雷达地图的空间覆盖率。推进量只作离线诊断，使用起点到任务目标的距离减去全程最近距离。重复访问按距离以往任一主观察位置不超过 2.5 米统计，分母不含首帧，也会计入原地补看。",
           "首次选点率只在有候选且发起请求的观察中统计。纠错有效表示第二次回复符合格式。直接选点、评分派发、几何回退按派发动作区分，均不表示已经完成航段。评分改选是 P3 的程序排序结果不同于模型另报的首选。模型给出的分值没有经过置信度校准。",
           arm_table(g,["复核有目标的回合","复核位置超 20 m / 报告","主动停止","几何回退","主请求","复核请求","总调用","估算元","每成功估算元"],
             lambda x:[x["has_report_total"],f'{x["far_reports_total"]}/{x["target_reports_total"]}',x["stopped"],
                       x["geometric_move_total"],x["proposal_calls_total"],x["verifier_calls_total"],x["calls_total"],
                       num(x["cost_total"],5),num(x["cost_per_success"],4)]),
           "目标位置报告与最近标注相距超过 20 米只提示定位或识别存在风险。没有逐帧人工标注，无法从中分离实例误认、深度投影误差和定位误差。每成功估算费用用全部计分回合的费用除以成功数，未包括未计分中断。",
           "### 模型未选点，还是程序没有接收选点",
           arm_table(g,["未通过提议","其中已写合法选点编号","只缺地标数组","其中含目标","同一步两次只缺地标","格式终止回合"],
            lambda x:[x["invalid_replies"],x["invalid_with_candidate"],x["only_landmarks"],
                      x["only_landmarks_with_target"],x["double_missing_landmarks"],x["schema_ends"]]),
           "前四列按模型回复计数，第五列按观察计数，末列按回合计数。只缺地标数组表示原回复通过不了校验，但只补上 `landmarks: []` 后通过相同的字段检查。它不表示目标框正确，也不代表规划能通过。",
           "[第 02 题](plots/case-02.svg)的 P1 加雷达组在距最近标注 5.80 米处因格式问题终止。最后两条提议都写了合法选点和目标框，仍缺少地标数组。若仅看有效选点率，会把这种返回和模型主动拒选混在一起。正式计分保留原结果。",
           "### 连候选点都没有时，先看上层地图",
           arm_table(g,["检查的主观察","空候选列表","起点无路可出","空列表且无路可出","其中净空不足","空列表且中心标为障碍"],
            lambda x:[x["grids_checked"],x["empty_lists"],x["isolated"],x["empty_isolated"],
                      x["empty_clearance_block"],x["empty_center_wall"]],HEADS),
           "只查有模型提议请求的主观察。上层候选生成器在 0.5 米网格上从中心向上下左右四个相邻格搜索。邻格要有可见标志，且到障碍的距离变换值至少为 7 格，折合 3.5 米。这是上层筛选条件，与 EGO 的 0.35 米障碍膨胀属于不同层。此处无路可出只表示四邻格均不能作为搜索的第一步。",
           "[第 37 题](plots/case-37.svg)四组共 12 次主观察都没有候选点。四邻格都有可见标志，却全部未通过净空筛选。首次观察时四组中心格都被标为障碍，但这个标记不能证明真的撞上了障碍。原算法还会在机体附近预置可见标志。应复查近距离深度投影、栅格对齐和净空尺度，避免把起点周围直接改成自由空间。交互式报告的故障分析页展示四组局部网格。",
           "### 首次选择是否向目标靠近",
           "看到第 25 题四组都走到里程上限后，增加了一项探索性离线分析。仅使用第三阶段每题第一次主要观察。把候选相对位移加到实测观察位置，保持高度，算出三维直线距离变化。至少减少 1 米计为靠近，至少增加 1 米计为远离。未派发候选的观察不计为选中，未用于修改导航或计分。",
           arm_table(d["initial"]["totals"],["主观察","有靠近候选","派发候选","选最大探索增益","选靠近方向","选远离方向","有近选远"],
               lambda x:[x[k] for k in ("n","exists_closer","compared","highest_gain","chosen_closer","chosen_farther","candidate_gap")],HEADS),
           "为减少候选变化带来的混淆，还筛选了两组都派发候选、候选编号完全相同且对应相对位置相差不超过 0.75 米的题目。"+
           "。".join(f'{q["a"]} 与 {q["b"]} 首次同选 {q["same"]}/{q["applicable"]} 题'for q in d["initial"]["paired"])+"。",
           table(["对照","成功状态翻转","首次目标确认不同","首次动作类别不同","翻转且首次已分歧"],[
               [q["a"]+" → "+q["b"],ids(q["flipped"]),ids(q["verification_changed"]),ids(q["action_changed"]),ids(q["flipped_and_changed"])]
               for q in d["initial"]["paired"]]),
           f'首次分歧包括两组派发了不同类别的动作，或在可比的候选集上派发了不同选点。接近已核实的目标与前往探索点分别计数。两组若都选择探索但候选布局不同，就无法按编号判断。未发现首次分歧也不表示整条路线相同。详见[首次动作配对]({tables}/first_actions.csv)。',
           f'第 25 题中，四组第一次都选了探索增益最高的 A 点。按位置估算，A 点会远离目标约 5.2 米，C 点会靠近约 4.9 米。四条轨迹在下一次主要观察时均已远离目标约 5 米。绕行有时是必要的，不能据此认定改选 C 就会成功。详见[首帧对照]({tables}/first_view.csv)。',
           "## 5　选题与敏感性",
           "选题只读取第一阶段 A4、P1、P3 的失败类型及未知空间拒绝次数。9 题来自任一组因未知区域终止，另外 6 题要求 P1 与 P3 均因规划失败，分层覆盖超时、超限和无效终点。不同方案在同题上可能成功。样本有意富集旧失败，历史对照存在回归均值和选择偏差。四组顺序使用种子 42 打乱任务后轮换，实际的运行顺序受动态补位影响。",
           s["sensitivity"],
           table(["子集","题号",*ORDER],[
               [name,ids(next(x["episodes"] for x in d["subsets"] if x["subset"]==k)),
                *[next(x["success"] for x in d["subsets"] if x["subset"]==k and x["arm"]==a) for a in ORDER]]
               for k,name in (("unknown","未知区域"),("other_planning","其他规划"),("initial_near","初始已进入"),
                              ("initial_outside","初始在外"))]),
           "表中各方案列为该子集成功题数。前两行与后两行是两种不同切分，不能纵向加总。每题每组只有一次得分，模型随机性、仿真速度、重启和不同轨迹均影响结论。",
           "## 6　逐题轨迹与典型案例",
           table(["编号","目标",*ORDER],[[f"[#{i:02d}](plots/case-{i:02d}.svg)",NAMES[i],
                  *[label(next(r for r in rows if r["episode"]==i and r["arm"]==k)) for k in ORDER]]
                  for i in sorted(map(int,d["subjects"]))]),
           "保留队列中最早的两题，分别说明初选一致时的目标复核分歧及探索方向。其他案例依次查找同题增益、同题损失、碰撞、历史修复、拒绝下降但未成功及提示差异等现象，最多再取四题，每题展示一次。案例用于解释，统计保留全部样本。下图按每题统一比例展示，红叉是未知空间拒绝时的近似观察位置。"]
    for e in choose(d):
        i=e["episode"]
        parts.extend([f'### #{i:02d} {NAMES[i]} · {e["topic"]}',e["text"],
                      f'![第 {i:02d} 题六组轨迹](plots/case-{i:02d}.svg)'])
    parts.extend(["## 7　修复和联调记录",*s["repairs"],
        "## 8　执行与复核",
        operation_text(d),
        arm_table(g,["重启题数","其中最终成功","未计分中断","起点检查后中断","渲染设备丢失","中断分钟","计分启动中三槽共用时间占比"],
            lambda x:[x["restarted_tasks"],x["wins_after_restart"],x["unscored"],x["unscored_after_start"],
                      x["unscored_vk"],num(x["unscored_seconds"]/60,1),pct(x["three_slot_fraction"])],HEADS),
        "同一题可能多次中断，按题与按次分别统计。最后一列用各组产生成绩的启动记录计算，三路同时运行的槽位秒数除以该组总槽位秒数，含启动与退出。给各组的计算资源未按时间配平，此列用于识别负载差异。",
        f'计分从规定起点通过检查后开始。执行中按里程计约束 200 米，评分按模拟器的完整三维位置采样复核 200 米、900 秒、24 次观测、32 次调用限制。因此表中可能出现超过 200 米的记录。共 {v["beyond_limit"]} 条超限，全部保留并将成功及 SPL 记零。'
        '模拟器目标坐标、参考路长和真实距目标值不参与选点、地图构造、航向修复或目标复核。机载初始位姿来自规定起点和飞控估计。真实位姿用于起飞检查、计分及离线分析。',
        f'查看[分组表]({tables}/groups.csv)、[逐题表]({tables}/trials.csv)、[配对差值]({tables}/pairs.csv)、[传感器记录]({tables}/sensors.csv)和[复验顺序]({prefix}queue.csv)。'])
    return "\n\n".join(parts)+"\n"
