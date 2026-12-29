"""Render the portable Chinese report from audited metrics, without external assets."""
import argparse
import csv
import json
from pathlib import Path
import shutil

from . import figures


HERE = Path(__file__).resolve().parent
PUBLISH = HERE.parents[2]/"docs"/"ego-fix"
TABLES = ["grid.csv","lengths.csv","yaw.csv","drift.csv","concurrency.csv","sensitivity.csv","validation.csv"]
REASONS = dict(completed="完成",planner_timeout="超时",spline_outside_limits="轨迹超限",
               arrival_drift="停稳偏差过大",goal_too_close="过近，拒绝")


def overview(d):
    h,g,b,l,y,m = (d[k] for k in ("history","grid","drift","lengths","heading","minimum"))
    rows = [
        ["证据来源","观察量","方向","原版","修复版","适用范围"],
        ["机载单例","19 cm 新请求处理时间（ms）","低",round(m[0]["ms"],3),round(m[2]["ms"],3),
         "修复后在发送前拒绝，没有移动"],
        ["受控制动","完成航段（组）","高",b["before"]["completed"],b["after"]["completed"],
         "每轮 9 组，两轮一致，36.5 cm 预期拒绝"],
        ["距离扫描","生成并通过检查的轨迹（条）","高",g["before"]["counts"]["ok"],g["after"]["counts"]["ok"],
         "136 组含一组 19 cm，拒绝不算通过"],
        ["距离扫描","加速度峰值（m/s²）","低于上限 1.20",round(g["before"]["peak_acceleration"],4),
         round(g["after"]["peak_acceleration"],4),"按结点复算，不放宽阈值"],
        ["距离扫描","规划调用总耗时中位数（ms）","低",round(g["before"]["latency_ms"],2),
         round(g["after"]["latency_ms"],2),"含软件处理，单次扫描，不代表三路吞吐"],
        ["距离扫描","样条持续时间中位数（s）","参考",round(g["before"]["duration_s"],3),
         round(g["after"]["duration_s"],3),"包含被拒曲线的设计时长，不是飞行用时"],
        ["历史估计距离","通过检查的轨迹（条）","高",l["before"]["counts"]["ok"],l["after"]["counts"]["ok"],
         "24 个长度按 3 种初速度组合，未重建原障碍物"],
        ["历史估计距离","按结点复算后满足加速度上限（条）","高",0,72,
         "原版仅通过的两条曲线均有采样间超限"],
        ["PX4 SITL","五个稳态窗口绝对偏差中位数（°）","低",round(y["old"]["median_abs_deg"],5),
         round(y["new"]["median_abs_deg"],5),"同一套合成传感器输入"],
        ["历史重映射","各回合水平位置 RMS 的中位数（m）","低",round(h["rms_m"]["old_xy_rms_m"],5),
         round(h["rms_m"]["translated_xy_rms_m"],5),"最大水平位移至少 5 m 的 130 个回合，轨迹不变"],
        ["渲染仿真","CabinLake 修复后任务成功率","高","未配对","未运行","不能从上述数据推算"],
    ]
    return rows


def markdown(d):
    h,g,b,l,y,m = (d[k] for k in ("history","grid","drift","lengths","heading","minimum"))
    lines = ["| 停稳残差 | 原版 | 修复版 | 新版发起的规划次数 | 新版最终残差 |",
             "|---:|---|---|---:|---:|"]
    for row in b["rows"]:
        lines.append(f'| {row["first_hold_m"]*100:.1f} cm | {REASONS[row["before_result"]]} | '
                     f'{REASONS[row["after_result"]]} | {row["after_local_goals"]} | {100*row["after_end_gap_m"]:.1f} cm |')
    drift_table = "\n".join(lines)
    headings = "\n".join(f'| {i+1} | {r["reference_deg"]:.0f}° | {r["old_signed_deg"]:+.4f}° | '
                         f'{r["new_signed_deg"]:+.4f}° | {r["requested_m"]:.2f} m | {r["plan_deg"]:+.4f}° |'
                         for i,r in enumerate(y["rows"]))
    slots = "\n".join(f'| {r["slots"]} | {r["n"]} | {r["timeout"]} | {r["timeout"]/r["n"]:.2%} | '
                      f'{r["median_ms"]:.1f} ms | {r["p95_ms"]:.1f} ms |'
                      for r in h["concurrency"] if not r["stable"])
    suites = "、".join(f'{r["suite"]} {r["n"]}' for r in d["suites"])
    return f"""# UAV-ON 连续导航修复验证

[打开交互报告](index.html) · [实验对照表](comparison.csv) · [汇总数据](metrics.json) · [复现及后续渲染验证](验证步骤.md)

基线为 `feat/ego-full` 的 `{d["base"][:12]}`，修复分支为 `feat/ego-fix`。日期为 2026 年 12 月 29 日。交互报告可下载后在本地打开。

## 结论和使用范围

无人机已经接近航段终点，旧版仍有可能重复提交一条 EGO 无法规划的短请求。对可规划的短段，旧版分给加速和制动的时间又偏短。约 7.4° 的航向偏差还会让旧程序把整条位置轨迹旋转。三个问题现已分别处理。

| 现象 | 验证结果 | 解读 |
|---|---|---|
| 靠近终点后等待约 8 秒 | 每轮 9 组制动偏差中，完成数从 {b["before"]["completed"]} 增至 {b["after"]["completed"]}，两轮结果相同 | 36.5 cm 的超大偏差在两版都被拒绝 |
| 轨迹超限 | 136 组扫描中，满足最小距离的 135 组由 64 组通过变成 135 组通过 | 剩余 1 组 19 cm 在发送前明确拒绝，没有计为移动 |
| 初始航向偏差 | 五个稳态窗口的绝对偏差中位数从 {y["old"]["median_abs_deg"]:.3f}° 降至 {y["new"]["median_abs_deg"]:.3f}° | 同一份传感器输入，真实 PX4 SITL 和 MAVROS 软件栈 |

**这些结果支持进入渲染仿真的小规模复验。尚无修复版在 CabinLake 的成功率、碰撞率、SPL 或三路并发吞吐数据。** 本轮未启动 AutoDL，未运行新增正式任务，未调用 VLM，未接入真机飞控。原 255 回合的程序、输出及评分保持独立。

## 一、为什么会等八秒

第一阶段既有的 153 回合来自 A4、P1、P3 三组，每组 51 个任务。A4 使用原始提示词，P1 优化首次提问并按错误类型重试，P3 还评估每个候选航点的语义得分和不确定性。三组使用相同的连续运动链路。本轮只调整运动规划和坐标处理。

这里把一次从起点寻找指定目标的完整任务称为一回合。模型选择下一站后，EGO 可能需要规划多个局部航段。规划通过仅表示曲线可供跟踪，航段完成还要检查实际进展和停稳位置。目标识别与最终任务成功另行判定。本轮对齐了 {h["requests"]:,} 次局部规划请求与 {h["samples"]:,} 帧轨迹记录。

| 原始结果 | 请求数 | 作为连续失败最后一次的回合数 | 上一段停稳后可免发的请求数 |
|---|---:|---:|---:|
| 通过 | 3,491 | — | 14 |
| 规划超时 | 167 | 36 | 167 |
| 轨迹超限 | 71 | 16 | 47 |
| 轨迹经过未观测空间 | 431 | 10 | 0 |
| 终点无效或占据 | 13 | 3 | 0 |
| 轨迹经过占据空间 | 1 | 1 | 0 |

旧版在剩余 18 cm 时开始制动。停稳后只要距离又大于 18 cm，外层就可能再次提交相同终点。EGO 内部拒绝小于 20 cm 的初始化，旧循环仍会重试。167 次超时均发生在已通过规划、已取得进展、再次请求同一终点的场景。作出重复请求时残差约 {h["timeout_gap_m"][0]*100:.2f} 至 {h["timeout_gap_m"][2]*100:.2f} cm，转向和等待期间距离还会变化。日志记录了 {h["timeout_iterations"]:,} 次距离过近的尝试，原始等待合计 {h["timeout_wait_s"]:.1f} 秒。不能把这些等待直接当成整批实验可省的时间。

| 请求时并发路数 | 全部请求 | 超时 | 超时比例 | 通过请求的中位耗时 | 第 95 百分位 |
|---:|---:|---:|---:|---:|---:|
{slots}

单路也会超时，正常请求通常在几十毫秒返回。并发配置与任务难度、阶段顺序相互关联。以上观察没有排除并发造成的额外延迟，也没有证明并发导致近距离重试。[按并发分层的明细](offline/concurrency.csv) 同时保留了排除邻近冒烟和并发切换时段的统计。

### 修改后的判断顺序

1. 新航点仍用原来的 18 cm 到达判定。转向后和地图准备后复测距离。小于 20 cm 的新请求返回 `goal_too_close`，不成功记账。若发布后才变近，EGO 状态机也可立即拒绝。原 8 秒超时仍用于真正无响应的请求。
2. 只有完成已验证样条的跟踪和悬停、同一段实际前进超过 5 cm、所发点与最终端点一致时，才允许以 25 cm 的停稳容差结束当前段。裁切的中间点、未执行的请求、没有前进的请求均不享受这个判断。目标停止仍经过独立的视觉复核。
3. 短段提前制动距离取 18 cm 和请求长度一半中的较小者，为实际跟踪留出空间。35 cm 的最大停稳偏差限制保留。

25 cm 是结合本批日志选取的工程值。改用 22、24、25 cm 对应覆盖 153、166、167 次历史超时，同时会省略原本通过的 0、8、14 次微调。实际导航可能需要其中部分微调。[容差敏感性表](offline/sensitivity.csv) 给出了 18 至 35 cm 的复算结果。原最后一次失败中，36 次超时和 15 次超限符合上述免发条件。**这些回合之后还能否找到目标未知，不能相加得到新增成功任务数。**

### 受控制动对照

机载电脑在本地私有 ROS 会话中运行 EGO 和真实的导航主循环。两版都收到一条 1.2 m 的固定局部指令。第一段轨迹跟踪结束后，给合成运动模型的停稳位置施加一次规定的残差。后续有无重发、能否再完成以及是否触发偏差保护均由被测代码决定。残差是测试输入，不是自然出现的概率分布。

{drift_table}

同一组条件完整重复两轮，逐项一致。以上列出第二轮，[两轮明细](offline/drift.csv) 保留耗时和实际距离。单独新发一个 19 cm 请求时，原版耗时 {m[0]["ms"]:.1f} ms 后超时，只启用 C++ 改动时约 {m[1]["ms"]:.1f} ms 后返回拒绝，完整修复时约 {m[2]["ms"]:.2f} ms 就在适配器拦下。后两种都没有执行移动。
""" + details(d, headings, suites)


def details(d, headings, suites):
    h,g,l,y = (d[k] for k in ("history","grid","lengths","heading"))
    mag, ex, loop = h["magnetic"], h["example"], d["motion"]["loop"]
    return f"""
## 二、为什么短段轨迹容易超限

EGO 根据路程和最大速度、加速度估计初始多项式时间。固定版本短段分支使用 `√(d/a)`，按先加速再制动的对称三角速度曲线，从静止到静止的参考时间为 `2√(d/a)`。当前配置的最大速度和加速度均为 0.52，分界点 `v²/a` 为 0.52 m，旧公式的左极限为 1 秒，右侧为 2 秒。[EGO 固定版本的初始时间计算](https://github.com/ZJU-FAST-Lab/ego-planner/blob/bfda51284c8c1b476043255a8145ef925a3778a5/src/planner/plan_manage/src/planner_manager.cpp#L54-L90)

修复仅在 AirSim 连续规划的启动配置中开启。它改变优化器的初始时间估计，保留实测边界速度、优化器、时间戳和控制点。旧版 EGO 二进制缺少补丁标记时会拒绝启动。这样可防止只更新 Python 后误用旧版规划器。

| 测试 | 原版 | 修复版 |
|---|---:|---:|
| 满足最小距离的 135 组中通过检查 | 64 | 135 |
| 扫描中轨迹因超限被拒绝 | 71 | 0 |
| 三次 B 样条加速度峰值 | {g["before"]["peak_acceleration"]:.3f} m/s² | {g["after"]["peak_acceleration"]:.3f} m/s² |
| 扫描中规划调用耗时中位数 | {g["before"]["latency_ms"]:.2f} ms | {g["after"]["latency_ms"]:.2f} ms |
| 生成曲线的设计时长中位数 | {g["before"]["duration_s"]:.3f} s | {g["after"]["duration_s"]:.3f} s |
| 按历史剩余 24 个长度构造的 72 组中通过检查 | {l["before"]["counts"]["ok"]} | {l["after"]["counts"]["ok"]} |
| 这 72 组的加速度峰值 | {l["before"]["peak_acceleration"]:.3f} m/s² | {l["after"]["peak_acceleration"]:.3f} m/s² |

在同一局部平坦环境中，扫描 0.19 至 2.4 m，初速度沿目标轴取 −0.05、0、+0.05 m/s。19 cm 只测零初速。记录到第一条通过检查的轨迹即停止，未向飞控输出跟踪命令。修复后的轨迹留出了更多制动时间，短段设计时长有所增加。耗时包含软件开销，未做随机化计时实验。

- 保留原适配器阈值。局部坐标每个水平轴绝对值 ≤19 m，竖直轴绝对值 ≤3.5 m，速度 ≤0.95 m/s，加速度 ≤1.2 m/s²。跟踪命令仍限 0.65 m/s。原有 50 ms 采样之外增加结点检查。三次样条在每个简单结点区间的加速度是线性的，检查区间端点即可覆盖加速度范数峰值。
- 重新读取新旧样条的控制点和结点，以速度控制点凸包核查区间速度上界。扫描中两版上界都不超过 {g["after"]["velocity_bound"]:.4f} m/s。旧版扫描的 71 条超限曲线均为加速度超限。修复后被拒的曲线将另外保存具体超限项、峰值、时间和原曲线。
- **两处 71 的数值碰巧相等。** 历史日志的 71 条超限请求缺少被拒原曲线，无法逐条证明是哪一维超限。历史中有 47 条符合停稳后免发的条件。其余 24 条仅复用按时间对齐估出的长度，再各测三档速度。障碍物、姿态和传感器噪声未逐帧重现。[距离扫描](offline/grid.csv) · [历史长度对照](offline/lengths.csv)

### 原版还有两条被采样漏掉的超限曲线

![28.019 厘米请求在制动段漏检的峰值](figures/acceleration.svg)

72 组历史长度对照中，旧检查放行了 2 条。二者初速度均为 +0.05 m/s。请求 28.337 cm 时，50 ms 采样峰值为 1.179 m/s²，结点峰值为 1.208 m/s²。请求 28.019 cm 时，采样为 1.199 m/s²，约 0.942 秒处的结点峰值为 1.231 m/s²。两次峰值都落在采样时刻之间。对原曲线分别等分 5,000 个时间间隔复算也能看到超限。**按两版当时的检查结果是 2/72 与 72/72，统一按结点复核后符合加速度上限的是 0/72 与 72/72。** 新版同两组曲线的峰值分别为 0.555 和 0.554 m/s²。

## 三、约 7.4° 的偏差从何而来

12 份历史飞行日志的摘要显示，PX4 地理查表的磁偏角中位数约 {mag["lookup_deg"]:.3f}°，模拟器磁场测量值约 {mag["measured_deg"]:.3f}°，记录到的航向偏差约 {mag["previous_bias_deg"]:.3f}°。AirSim 默认磁力计用模拟磁场模型。按本场景地理原点计算，磁偏角为 {mag["model_deg"]:.6f}°。[AirSim 磁力计](https://github.com/microsoft/AirSim/blob/main/AirLib/include/sensors/magnetometer/MagnetometerSimple.hpp) · [磁场模型与常量](https://github.com/microsoft/AirSim/blob/main/AirLib/include/common/EarthUtils.hpp#L208-L284) · [地理原点](https://github.com/microsoft/AirSim/blob/main/AirLib/include/common/AirSimSettings.hpp#L374)

AirSim EGO 每次启动均复制独立的 PX4 SITL 配置。根据场景的 `OriginGeopoint` 计算磁偏角，在该副本中设定 `EKF2_MAG_DECL` 和 `EKF2_DECL_TYPE=4`，保留偏角融合，关闭地理查表和持久化。实际代码没有减去一个固定的 7.4°。这一配置仅适用于配套的模拟磁场，不能移植到真实硬件。[PX4 v1.14 参数位定义](https://github.com/PX4/PX4-Autopilot/blob/b8c541dd7277ed735139d7d1bfb829d61fbe29fb/src/modules/ekf2/ekf2_params.c#L479-L487) · [PX4 磁偏角选择](https://github.com/PX4/PX4-Autopilot/blob/b8c541dd7277ed735139d7d1bfb829d61fbe29fb/src/modules/ekf2/EKF/mag_control.cpp#L529-L548)

### 先检验航向，再检验规划方向

同一个固定种子生成带噪声的 IMU、磁力计、气压和 GPS 输入。三次软件在环测试都使用 {y["sensor_frames"]:,} 帧相同输入，输入 SHA-256 为 `{y["input_sha256"]}`。磁场参考取自上游示例向量，独立于参数函数。前两次比较原始和修复配置，第三次把修复后的 MAVROS 实际输出接入 EGO，合成深度只表示前方空旷。航向是北东地坐标系下的顺时针角度，带符号误差按最短角差计算。

| 稳态窗口 | 参考航向 | 原版中位偏差 | 修复版中位偏差 | 联合测试请求长度 | 样条方向偏差 |
|---:|---:|---:|---:|---:|---:|
{headings}

五个稳态窗口分别取第 19、27、35、43、52 秒起的 3 秒。各窗口有符号中位数取绝对值再求中位数，原版 {y["old"]["median_abs_deg"]:.5f}°，修复版 {y["new"]["median_abs_deg"]:.5f}°。修复后的稳态单样本最坏值 {y["new"]["max_abs_deg"]:.5f}°。联合测试的五条样条全部通过，方向最大误差 {y["peak_plan_deg"]:.5f}°，首末点距离相对请求的最大差为 {y["max_length_error_m"]*100:.2f} cm。三次测试中 SITL 均未解锁，未出现传感器过期或轮询超时。联合测试在下发运动前截止。[稳态航向与样条方向](offline/yaw.csv)

### 为什么位置也要修

旧版将起飞时的偏航差用作整个位置坐标系的旋转角。MAVROS 的局部位移和任务位移已使用东、北、天坐标，额外旋转 7.4° 时，离原点 40 m 的几何错位约为 5.16 m。修复后位置只用原规定起点与局部起点之间的平移，航向单独检查。若起始航向偏差大于 3°，则拒绝继续。

保持旧里程计、规定起点及飞行轨迹不变，按回合计算每帧水平位置误差的均方根，再取回合中位数。在最大水平位移 ≥5 m 的 {h["moving"]} 个回合中，原映射为 {h["rms_m"]["old_xy_rms_m"]:.4f} m，仅平移为 {h["rms_m"]["translated_xy_rms_m"]:.4f} m。独立的相对位移复算为 {h["rms_m"]["displacement_only_rms_m"]:.4f} m。仿真器世界位姿只用于事后计算误差。

交互轨迹取原映射误差最接近该组中位数的 `{ex["job"]}`。其最大位移 {ex["max_displacement_m"]:.2f} m，旧映射终点误差 {ex["old_end_xy_m"]:.2f} m，仅平移后 {ex["translated_end_xy_m"]:.2f} m。这个反事实只改变坐标变换，没有重飞任务。

![同一历史轨迹的水平位移与定位误差](figures/registration.svg)

## 四、保护是否仍然生效

- 使用 EGO、连续跟踪器和含 0.20 秒一阶速度响应时间常数的合成运动模型。6 个航段覆盖两段短程、航程裁切、转向和回到原点。实际生成 {loop["successful_plans"]} 条通过检查的轨迹，{loop["observations"]:,} 个运动样本，峰值速度 {loop["max_speed_mps"]:.3f} m/s，最大停稳残差 {100*max(loop["leg_gaps_m"]):.2f} cm，转回原朝向后闭合误差 {100*loop["closure_m"]:.2f} cm。
- 平飞与爬升共完成 5 个可行航点。各测试分别向障碍及障碍后方发起请求，4 次均拒绝，拒绝阶段位移为 0。爬升期间遇到两次未知空间，仍需补看后重新规划。0.35 m 障碍膨胀和已知空间约束保持启用。历史 431 次未知轨迹拒绝不在本次修复的消除目标内。
- Windows 本地 {len(d["suites"])} 组共 {d["unit_count"]} 项测试通过，失败和跳过均为 0。覆盖 {suites}。测试数量与任务回合数无关。
- 机载电脑负责 ARM64 的 ROS Noetic、EGO 和 PX4 SITL 软件验证。完整 AirSim 渲染包需要 x86_64 Linux。没有执行无人机硬件控制，没有模型调用，也未改动原评分策略、目标判断与正式实验队列。

## 五、下一步如何验证

先做一次不计分、无模型调用的 CabinLake 渲染冒烟。再用历史编号 A4-12、A4-10、A4-39、A4-24 和 P1-48 分别检查近点超时、重复超限、仍需真实规划的短段、未知区域保护和长距离定位。14 次被免发的原有效微调中，P1-02、P1-30 所在的任务原本成功，优先验证这两题是否退步。另用 A4-31 作短任务成功对照。保留相同起点、提示词、时间和距离上限。以上是针对性故障排查，无法估计全场景总体成功率。后续若要声称任务表现提升，应冻结版本，再做完整配对评估。见[八例清单](offline/validation.csv)及[验证步骤](验证步骤.md)。
"""


def render(data, target, title):
    if data.get("schema")!=1 or data["executed_airsim"] is not False:
        raise ValueError("expected the non-rendered EGO fix study")
    history, grid, lengths = data["history"], data["grid"], data["lengths"]
    # Narrative and trial counts belong to this frozen snapshot. Do not reuse
    # them if the evidence, controller, suite status or run scope changes.
    if not (history["jobs"]==153 and history["requests"]==4174 and history["moving"]==130
            and history["counts"]==dict(ok=3491, planner_timeout=167, spline_outside_limits=71,
                invalid_or_occupied_goal=13, occupied_trajectory=1, unknown_trajectory=431)
            and history["terminal"]==dict(planner_timeout=36,spline_outside_limits=16,
                invalid_or_occupied_goal=3,occupied_trajectory=1,unknown_trajectory=10)
            and history["would_settle"]==dict(ok=14,planner_timeout=167,spline_outside_limits=47)
            and history["terminal_settled"]==dict(planner_timeout=36, spline_outside_limits=15)
            and grid["before"]["over_accel_only"]==71 and grid["before"]["counts"]["ok"]==64
            and grid["after"]["counts"]==dict(ok=135,goal_too_close=1)
            and lengths["before"]["counts"]["ok"]==2 and lengths["after"]["counts"]==dict(ok=72)
            and len(lengths["before"]["between_samples"])==2 and not lengths["after"]["between_samples"]
            and data["drift"]["after"]==dict(completed=8, arrival_drift=1)
            and len(data["cases"])==8 and all(s["passed"] and not s["skipped"] for s in data["suites"])):
        raise ValueError("update the interpretation for any new data")
    template = (HERE/"template.html").read_text(encoding="utf-8")
    payload = json.dumps(data,ensure_ascii=False,allow_nan=False,separators=(",",":")).replace("<",r"\u003c")
    if template.count("__EVIDENCE__")!=1:
        raise ValueError("invalid report template")
    target.mkdir(parents=True,exist_ok=True)
    figures.render(data, target/"figures")
    (target/"index.html").write_bytes(template.replace("__EVIDENCE__",payload).encode("utf-8"))
    (target/title).write_bytes(markdown(data).encode("utf-8"))
    (target/"验证步骤.md").write_bytes((HERE/"validation.md").read_bytes())
    with (target/"comparison.csv").open("w",encoding="utf-8-sig",newline="") as handle:
        csv.writer(handle,lineterminator="\n").writerows(overview(data))


def main(root, publish):
    data = json.loads((root/"metrics.json").read_bytes())
    if root==PUBLISH:
        if publish:
            raise ValueError("use --publish with a separate results root")
        render(data,root,"README.md")
    else:
        render(data,root,"综合研究报告.md")
        if publish:
            # Strict allow list. Never copy raw telemetry, screenshots, address
            # books, source bundles or machine logs into the repository.
            (PUBLISH/"offline").mkdir(parents=True,exist_ok=True)
            for name in TABLES:
                shutil.copyfile(root/"offline"/name,PUBLISH/"offline"/name)
            (PUBLISH/"metrics.json").write_bytes(
                (json.dumps(data,ensure_ascii=False,allow_nan=False,separators=(",",":"))+"\n").encode("utf-8"))
            render(data,PUBLISH,"README.md")


if __name__=="__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--results",type=Path,default=PUBLISH)
    p.add_argument("--publish",action="store_true",help="write only the allowed report files to docs/ego-fix")
    args = p.parse_args()
    main(args.results.resolve(),args.publish)
