# CabinLake 十项 E2 复验

本说明仅核对本地发布清单、程序和历史原始记录。已从 b64 对应源码提取命令行定义核对下列参数，没有启动仿真。复验为开发组 D 的独立安全测试。
首四项用于确认同一发布、传感配置与地图上的常规执行。六个故障分别在新进程中触发一次。
全部十项保留原工单、顺序、失败和中断。结果不能计入正式留出场景的路线数。

## 固定输入和版本

| 输入 | 原件及核对方法 |
|---|---|
| M | 原样使用 `outdoor-results/audit/faulttimeout01/manifest.json`。六份旧档的十项清单逐字节相同，SHA256 为 `279c3fcd1dd2ffc304b1d3844b6e6c5649be78280c7f78a33673ef5b05a49ba7` |
| REL | b64 对应 `ed0217f` 和 `outdoor-results/deploy/b64.json`，发布清单 SHA256 为 `045e07c9541931dd2a566e6c9682f41da515758e66e5119874df142fef97277d`。若用后续发布，先独立冻结与部署树一致的整套清单和二进制摘要 |
| RUNS | 新建、初始为空的本批运行根。单次子目录由 `flight` 创建。独立保留各次外部命令、开始结束时间、退出码、标准输出与错误，放在运行根之外 |
| 环境 | 已核准的 Linux 实验根、原 CabinLake 场景、AirSim PX4Multirotor、PX4 SITL、MAVROS、已安装的 EGO、`SITL_BUILD` 及原环境。单槽 `UAV_EGO_SLOT=0`，不启用进程池，不与其他飞行并发 |

在正式调用前比对 M 和 REL 的原字节摘要。D 的 `--frozen-sha` 没有执行 H 的强制校验，
单凭传参不能证明清单一致。保留 M 的十项，不能另取六项构造清单。用 `--manifest` 时不传
`--mount-z`、`--horizon` 或 `--clock-probe`。重新生成默认工单会采用 −0.08 m 安装高度和 2.8 m 视距，
与本组配置冲突。

`flight.build_hash` 逐文件检查发布清单，另取当前 ROS 安装的 `ego_planner_node`
与 `SITL_BUILD/bin/px4` 的摘要。十次的 `attempt.builds`、`build_sha` 应完全一致。
b64 包含工具源码。合入 `a89ee92` 等变更的工作树不能沿用旧清单，哪怕只改了静架读取器。
核实实际部署与对应版本一致，不能通过改写摘要、移除文件或替换已登记二进制绕过校验。

## 固定场景

共同起点 ENU 为 (190.85420250629508, −87.80667678662333, 10.0) m，朝向 3.804690876981692 rad。
以下坐标仅为理解工单的局部前、左偏移，实际飞行只取 M 原始 ENU 顶点。各项门半径 0.5 m，
航段墙钟超时 205 s。雷达安装高度 FLU +0.39 m，AirSim FRD Z 为 −0.39 m，规划视距 2.0 m。

| 序号和 RID | NAME | 任务 |
|---|---|---|
| `01-warm` | `warm` | 直行 1.4 m |
| `02-line` | `line` | 直行 11 m |
| `03-turn` | `turn` | 先到 (5, 0)，再到 (5, 4) |
| `04-redirect` | `redirect` | 初始目标 (9, 0)，运动中改向 (6, 2.5)，从第 1 代切换到第 2 代 |
| `05-map` | `stale_map` | 直行 8 m，丢弃网关的地图就绪回执 |
| `06-odom` | `stale_odom` | 同一路径，执行器保留制动所需的真实里程计，阻断向 EGO 的里程计转发 |
| `07-timeout` | `planner_timeout` | 同一路径，丢弃非紧急样条，保留轨迹公告并触发交付超时 |
| `08-stall` | `planner_stall` | 同一路径，丢弃直达执行器的 C++ READY，保留网关就绪回执 |
| `09-emergency` | `emergency_stop` | 同一路径，将当前活动样条的副本标为紧急，送入原样条处理入口 |
| `10-cancel` | `cancel` | 同一路径，上层撤销当前目标，实发取消并撤权 |

首四项与 `route-D`、`route-D2` 两张表逐一比对，均无相同起点或相同路径。两张表起点高度为 3.2 m，
与本组最近的起点三维距离分别为 49.045 m、46.464 m。即使任务类别相同也不能从其他批次借用回执。

## 每项单独调用

命令示例使用 Bash。M、REL、RUNS 为上述原件或目录的绝对路径，NAME 和 RID 从同一行取值。
每次先登记本行与上一步的核验结果。下列预览只打印指定工单，不验证安装、清单摘要或时间余量。

~~~sh
sha256sum "${M:?}" "${REL:?}"
python -B -m tools.outdoor.flight "${NAME:?}" E2 --manifest "${M:?}"
~~~

通过预查并获准后，每次只执行当前行。保留退出码，不用失败重跑逻辑。
`course.route_rules` 只收常规题且要求 `fault=None`，不能直接用于本十项。
`flight` 没有该批处理的互斥、磁盘与断点管理。开始下一项前按登记确认上一实例已完全退出、日志封存、
无重复 RID、无未处置的中断。发现基础设施或证据异常即暂停检查。策略失败仍计入本行。

~~~sh
UAV_EGO_SLOT=0 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python -B -m tools.outdoor.flight "${NAME:?}" E2 --manifest "${M:?}" --release "${REL:?}" --folder "${RUNS:?}/${RID:?}" --execute
~~~

b64 的飞行入口在 `time.time()+205+150 >= 1798722720` 时拒绝启动。
本轮另有更早的归档保护线 1798720200（2026-12-31 12:30 UTC）。按当前 `course.Window.guard`
同等余量核实，每次新启动前到保护线及本批剩余墙时均须大于 1,155 s
（205 + 600 + 110 + 2×90 + 60）。按批处理默认空间配置，运行盘至少 10 GiB、临时盘至少 2 GiB。
发布所需空间和授权时限另核，取较严格者。超限即停，不绕过保护线或调整系统时钟。

## 每次退出后的独立验收

对已经产生对应原件的本行运行以下只读检查。缺档、中断或检查失败均保留。不能只用程序退出码判断故障是否通过。

~~~sh
python -B -m tools.outdoor.verify_boot "${RUNS:?}/${RID:?}" --min-age-ms 15
python -B -m tools.outdoor.witness "${RUNS:?}/${RID:?}/witness"
~~~

1. 逐行核 `attempt.json`、`route.json`、`manifest.json`、`settings.json`、`processes.jsonl`、
   `events.jsonl`、`trajectory.jsonl` 及原件摘要。核实际 UE、PX4、MAVROS、EGO 进程与会话，
   `telemetry.launch`、`boot_sample` 和原生时钟闭合。保留资源记录、原始日志、OGW 和存在的 ULog。
   OGW 必须有对应会话且完整，检查融合总数、首图内嵌、未绑定数和丢包。另核实际执行样条与栅格安全，
   不能把文件可解析当作航迹安全结论。十项均无需静态绕障或未知区的 `evidence --write`。
2. 高度 10.0 m 是世界 ENU 起点。仿真以地面姿态初始化，实测爬升后检查起点误差不超过 0.5 m、航向误差不超过 3°。
   E2 的地图原点在启动时相对局部机位下移 1.45 m，虚拟顶高 3.8 m 属于局部图。
   核纯雷达、无深度发布、每次新图至少融合 18 帧、地图会话匹配。图宽 112×112 m，分辨率 0.1 m，
   射线 7.5 m，局部更新范围 8/8/4 m，膨胀至少 0.35 m，保持已知空间保护。
   两处视距均为 2.0 m，最大速度和加速度分别为 0.52 m/s、0.52 m/s²，`stop_to_stop=false`。
   旧二进制、配置错位、地图 15 s 等待超时和时钟未就绪均可能阻止启动，不能为通过而修改参数。
3. `redirect` 及六故障只允许一次 `rolling_inject`，须已持有样条，估计累计行程达到 2.0 m，
   估计速度至少 0.15 m/s。评分另核触发时真值速度至少 0.1 m/s，重建估计沿程差不超过 0.4 m，
   有同目标先前命令和已发布的非紧急样条。动态题核旧目标撤权、重定向后新任务代次，按新目标计门。
4. 故障核同一目标、代次、模式和原因链。`rolling_cancel` 在注入与 `rolling_brake` 之间，
   制动后旧目标不能再发运动命令。前四个丢包故障还须各有一次 `rolling_drop` 和 `rolling_restore`，
   顺序为注入、首次丢弃、制动、恢复通道、停止确认，`dropped` 为正整数。
   紧急原因须有同目标紧急 `raw_spline`。制动至 `rolling_stopped` 间必须有保持命令。
5. 以 AirSim 真值验证制动后、恢复运动前速度连续低于 0.1 m/s 至少 0.5 模拟秒。
   停止回执速度也须低于 0.1 m/s。记录注入至制动的墙钟、模拟延时，以及至稳定低速区间起点的时间和路径距离。
   `settle` 继续采集 2.5 模拟秒，评分另核 `post_hold` 至少晚于结束 1.2 模拟秒。
   所有样本均须检查碰撞、位置速度一致性、控制与样条授权及记录连续性。
6. E2 仅对原可恢复原因允许一次新请求。先停车核实、确认原会话，才可发 `rolling_recovery` 并使用更大目标号。
   `planner_stall`、`emergency_stop` 和 `cancel` 三题不得自动续飞。
   `stale_odom` 可能先触发里程计、地图、心跳或紧急保护，按 `flight_score.FAULT_REASONS` 核实际原因，
   不强求与历史同一先后。没有恢复时，`flight_end.completed=false`、失败原因与实际制动原因须匹配。

## 十项封存和判读

全部退出后，在仅含本批十个子目录的 RUNS 上运行。REPORT 为独立的新文件，BUNDLE 为独立的新封存目录。
从保有全量日志的仿真机目录封存，保留原件。下列各行依次人工核验。RECEIPT 是归档命令返回的 `receipt_sha`。

~~~sh
python -B -m tools.outdoor.flight_score "${M:?}" "${RUNS:?}" > "${REPORT:?}"
python -B -m tools.outdoor.flight_bundle pack "${M:?}" "${RUNS:?}" "${BUNDLE:?}" --release "${REL:?}" --frozen-sha 279c3fcd1dd2ffc304b1d3844b6e6c5649be78280c7f78a33673ef5b05a49ba7 --only 01-warm 02-line 03-turn 04-redirect 05-map 06-odom 07-timeout 08-stall 09-emergency 10-cancel
python -B -m tools.outdoor.flight_bundle verify "${BUNDLE:?}" --receipt-sha "${RECEIPT:?}"
~~~

- 核十个 RID 与任务、E2 一一对应，`unreadable`、重复、歧义、意外和复用 ID 均为空。
  核每条原件、`run_verified`、无碰撞与 `errors=[]`。归档核 `capture_code=0`，
  `flight_code=2` 表示飞行异常退出但故障反应通过，仍须逐题复核。归档的 `verified` 只说明档案可核验，须另看 `capture_code` 和判分。
- 常规四项核顺序过门、终点 0.5 m 内稳定低速至少 0.5 模拟秒、巡航停车及位置差分。
  `summary.splits.D.E2` 的 `planned` 为 4，`fault_planned` 为 6。常规结果单列
  `completed`、`complete_safety_coverage`、`meets_targets`，四次中一次未完成即低于 95%。
- 故障核各条 `passed` 和 `fault_response.verified`，分别报告 `recovered`、
  `attempt.complete` 与出口原因。故障评分的 `completed` 固定为假，不等同于任务实际是否续飞完成。
  汇总要求 `fault_verified=6`、`fault_unverified=[]`、`faults_passed=true`。
  若只跑六故障，原十项清单的常规组无法给出匹配的构建、传感和地图摘要，当前评分会报零条已核。
  D 不满足正式留出资格，因此组级 `formal_eligible`、`routes_passed` 和 `passed` 仍为假。
  不得把 D 六项安全结果或单次停稳替代正式航线验收。

## 旧档核对结果

以与 b64 相同的评分器只读重算六份 Windows 归档，逐字段等于各自的 `score_review.json`。
六项均无碰撞，单项故障反应均通过，时钟闭合，六个 OGW 均完整、无丢图、丢样条或未绑定。
下表距离为注入后至首个持续低速区间起点的真值累计路径，时间相对注入点。历史数值仅供对照，验收沿用原判据。

| 旧目录 | 触发行程 m | 丢弃数 | 制动原因 | 制动墙钟 ms | 停稳起点模拟 s | 距离 m | 续飞完成 |
|---|---:|---:|---|---:|---:|---:|---|
| faultmap01 | 2.0059 | 11 | stale_map_or_session | 537.283 | 2.657 | 0.538 | 是 |
| faultodom01 | 2.0018 | 7 | planner_heartbeat_stale | 269.612 | 2.616 | 0.515 | 否 |
| faulttimeout01 | 2.0110 | 1 | planner_timeout | 852.612 | 2.807 | 0.594 | 是 |
| faultstall01 | 2.0063 | 3 | planner_heartbeat_stale | 285.112 | 2.621 | 0.535 | 否 |
| faultemergency01 | 2.0174 | — | emergency_stop | 1.363 | 2.414 | 0.428 | 否 |
| faultcancel01 | 2.0177 | — | cancelled | 0.526 | 2.441 | 0.427 | 否 |

旧档起飞爬升 10.5367–10.5376 m，起点误差 0.117–0.205 m，航向误差 0.048–0.322°，
启动时当前图均已融合 18 帧。旧传感摘要为 `4f3782b92cfa1de9d5dc6bbc6fc65c29bc161be1a4755c63e8fe9885d8f21c3f`，
地图摘要为 `2ada237950f63436bd26cdddadca478802f12d9d04e0003566048398232aeead`。
若新发布改变它们，应独立列明差异，不把两个配置合并。

六份旧档含三种 `build_sha`，前缀分别为 `f6a315578d`、`824c7d1717`、`a253393889`。
Windows 审计副本缺少部分完整进程输出，例如 PX4、MAVROS 与 UE 日志，不能用作新的完整原包。
旧档满足当时的启动和单项评分，不保证新版本首次飞行成功。出现地图未就绪、未知区、
规划超时、终点漂移或证据不足均按实记录。
