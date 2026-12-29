# 复现记录与后续验证

## 阅读顺序

先打开同目录的 `index.html`。选择“制动”查看什么时候会再次请求航点，选择“加速度”比较短段曲线，选择“航向”和“轨迹”查看两个坐标系的差别。`comparison.csv` 给出方向、单位、分母与适用范围。页面自带汇总数据，可离线使用。

本次验证分为历史记录复算、真实 EGO 配合合成运动和深度、未解锁的 PX4 SITL 配合合成传感器三部分。第三部分还用 MAVROS 的输出生成了五条规划曲线。完整的 CabinLake 渲染复验留到下一次空闲的仿真服务器上，不与原 255 回合共用实验目录、模型预算或运行队列。

## 从仓库复现报告

在 `feat/ego-fix` 仓库根目录执行。仅用 Python 标准库即可从仓库内汇总数据重建 Markdown、HTML 和对照表。建议先用 Git 查看工作区状态，命令会重写同名报告。

```bash
python -B -m tools.experiments.ego_fix.report --results docs/ego-fix
```

仓库只包含数值汇总、降采样的相对轨迹及对照表。Windows 本地的 `ego-fix-results` 单独保留完整的测试日志、机载仿真数值回执和核对信息。原实验的图像、轨迹原件和模型回执仍在原目录，不随本分支发布。

本分支的对照代码和诊断取自建立分支时的 `4f8289fd1628`。随后同步了 `feat/ego-full` 至 `7fd9b7bb50f7` 的报告与测试更新。两次更新均未修改控制、规划和仿真适配代码。

已安装 Node.js、Playwright 和 Chromium 时，可运行 `node tools/experiments/ego_fix/qa.cjs docs/ego-fix/index.html` 检查报告。可选环境变量 `CHROME_BIN` 指向本地 Chrome 可执行文件。检查在离线浏览器中完成，不使用桌面会话。

## 在本地重新审计原始记录

需要原始数据目录 `ego-full-results/raw/raw`，以及同级的 `第一阶段诊断/requests.csv`、`第一阶段诊断/headings.csv` 和 `第一阶段逐题对照.csv`。还需独立的 `ego-fix-results/jetson`、`logs/final`、`audit/airsim-dry-run.json`。保留 `audit/received-sha256.json` 时，审计还会核验已同步的试验文件与核心源码。先复制本轮结果到新目录再复算，可保留交付版记录。

```bash
python -B -m tools.experiments.ego_fix.audit --full ../ego-full-results --out ../ego-fix-results
python -B -m tools.experiments.ego_fix.report --results ../ego-fix-results
```

- 加上 `--history-only` 可先提取不含坐标的 24 个残余距离。`offline/history_checks.csv` 每行对应一次局部规划，`goal` 为请求序号。`terminal` 标记连续失败耗尽时最后一条能对上原因的规划请求。`would_settle` 只评估固定历史前缀下的这一个动作。
- `offline/frames.csv` 每行对应一个回合。历史世界位置只用于事后核对。`offline/example.csv` 保留一条案例的相对轨迹抽样。`metrics.json` 中的 `phase1_sha256` 按 A4、P1、P3 各 00 至 50 顺序，依次拼接每回合的事件与轨迹文件字节后计算。
- `audit/inputs.csv` 记录本地复算读取的机载回执和检查记录摘要。原版 19 cm 请求有一次超时。C++ 单独修复后返回带原因的拒绝，完整修复在适配器发送前就拒绝。两次拒绝均未计入成功。
- 机载试运行保留在本地。第一版固定读数的磁场测试有传感器过期告警，改用带固定种子扰动的同源输入后重测。初次联合测试有进程收尾错误，初次折返的采样计数有一帧时序差。修正流程后分别使用 `stock-02`、`dipole-02`、`coupled-02`、`loop-02` 的完整记录。`drift-*-02` 和 `drift-*-03` 是两次完成的制动对照，按同一组条件报告，不能当作 18 种独立条件。
- 同一套 Windows 回归测试需要项目的 Python 3.8 环境、已缓存的 14 个 UAV-ON 验证集清单和上游工具目录。以下命令使用新目录，发现失败或跳过会返回非零退出码。
- 中间一次回归中，旧的调度投影测试连续读取两次系统时间得到相同值，合成会话时长为零。测试现按四个模拟任务的总时长固定为 9 秒，并增加 1,600 轮/小时的算术断言。该值仅用于测试，不能描述实际吞吐量。该用例单独重复 50 次通过。原报告计算器和正式调度器未修改。

```bash
python -B -m tools.experiments.ego_fix.regression ../ego-fix-results/logs/recheck
```

## 在独立仿真工作区复测 EGO 与 PX4

本次使用 Ubuntu 20.04 ARM64、ROS Noetic、MAVROS 1.20.1、PX4 v1.14.0 的 `px4_sitl_default`、EGO `bfda51284c8c1b476043255a8145ef925a3778a5`。需要独立的 ROS 工作区，加载已编译的 EGO 和项目 catkin 环境。补丁顺序见 `external/ego-planner/README.md`。设置 `SITL_BUILD` 指向上述 PX4 构建目录，`OUT` 指向全新的仿真输出目录。不得连接硬件飞控或复用正在运行的 ROS 主节点。逐条串行执行。

```bash
python3 -m tools.experiments.ego_fix.bench grid "$OUT/grid"
python3 -m tools.experiments.ego_fix.bench lengths "$OUT/short" --lengths "$LENGTHS_JSON"
python3 -m tools.experiments.ego_fix.bench drift "$OUT/drift"
python3 -m tools.experiments.ego_fix.bench loop "$OUT/loop"
python3 -m tools.experiments.continuous.kinematic "$OUT/flat"
python3 -m tools.experiments.continuous.kinematic "$OUT/climb" --climb
python3 -m tools.experiments.ego_fix.heading "$SITL_BUILD" "$OUT/stock" stock
python3 -m tools.experiments.ego_fix.heading "$SITL_BUILD" "$OUT/dipole" dipole
python3 -m tools.experiments.ego_fix.heading "$SITL_BUILD" "$OUT/joint" dipole --integrated
```

`LENGTHS_JSON` 指向历史审计导出的 `offline/lengths.json`，仅含米制长度。旧版对照使用 `4f8289fd1628` 的独立源码副本，仅复制同一份 `tools/experiments/ego_fix/bench.py` 测试驱动。两者使用相同 EGO 构建，旧版启动文件没有打开 `stop_to_stop`。旧版只执行 grid、lengths 和 drift。C++ 单改的诊断另用旧版适配器及新版启动文件。航向对照用同一本分支的 stock 和 dipole 两个配置。若实验编号不同请另存一套回执，不覆盖本次记录。

## 3080 Ti 复验入口

已用本地缓存核对 CabinLake 全部 51 个规定起点，标注起始高度范围为 6.3 至 20.3 m，姿态转换的最大航向误差小于 10⁻¹² rad。另将每个起点的 EGO 配置分别分配给 0、1、2 号槽位。153 组的模拟磁偏角均为 7.751675°，各槽位端口互不冲突。这里仅构造配置，没有发起 153 次飞行。不能由此证明每个起点的场景净空都合适，也没有实际测量三路负载。

可用 `python -B -m tools.experiments.continuous.check_profiles --dry-run --data "$DATA" --upstream "$UPSTREAM" --scene CabinLake` 复核起点与三类控制配置。对每个起点使用 EGO 配置调用 `isolated_settings` 分配三个槽位，检查 `ports` 的端口并集以及 `scene_declination` 的输出。Windows 本地另保存 `audit/start-profiles.json`。

以下步骤是**后续计划**。本轮只运行了 `--dry-run`。它只在本地解析 UAV-ON 校验清单、场景相机与磁场参数，不会开机、请求模型、启动渲染或移动模拟器。

```bash
python -B -m tools.experiments.ego_fix.airsim_probe --dry-run --data "$DATA" --upstream "$UPSTREAM"
```

完整执行需要空闲的 x86_64 Ubuntu 20.04 仿真环境。基于 `feat/ego-fix` 使用新的 `SIM_PREFIX`、固定版本 PX4 和 EGO 源码缓存重建。若旧前缀已有环境，应在新前缀构建，确保原实验目录不被修改。`tools/deployment/airsim/install.sh --dry-run` 可预览部署，已授权的机器上按需用 `--execute` 构建。仅换 Python 代码会因缺少 C++ 版本标志而终止。环境中必须指明下列本地路径。

| 变量 | 内容 |
|---|---|
| `SIM_PREFIX` | 独立构建目录，包含 `environment.bash` |
| `DATA` | 含 `valset/CabinLake.json` 的 UAV-ON 数据根目录 |
| `UPSTREAM` | 含 `airsim_plugin/AirVLNSimulatorServerTool.py` 的上游代码根目录 |
| `UE_BIN` | CabinLake Linux 场景二进制文件，不使用进程管理脚本 |
| `UE_USER` | 运行场景的非 root 本地用户 |
| `PROBE_OUT` | 本次冒烟的新目录，存在即拒绝覆盖 |

```bash
source "$SIM_PREFIX/environment.bash"
python -B -m tools.experiments.ego_fix.airsim_probe --execute \
  --data "$DATA" --upstream "$UPSTREAM" --ue-bin "$UE_BIN" --ue-user "$UE_USER" \
  --sitl-build "$SITL_BUILD" --out "$PROBE_OUT"
```

未设置 `--execute` 时不启动仿真。带有正式任务池或计费进程环境时脚本拒绝执行。一次执行只使用 CabinLake 清单第一个规定起点，以固定相对航段测试四个方向和折返，不读取目标作为控制输入，不计分且模型调用上限为零。模拟器世界位姿仅用于起点校验与结果评估。

检查 `probe-result.json` 的 `passed`、`checks` 和原始 `events.jsonl`。应无碰撞、无超时或超限，五次稳态偏航误差均 ≤3°，至少六条轨迹通过，实际离开起点超过 2.5 m，六段停稳残差均 ≤25 cm，最终估计位置距起点 ≤25 cm，模拟器实测闭合误差 ≤50 cm。允许因未知空间而先拒绝、重新观测再成功。若受场景遮挡、起点、掉帧或地图故障阻断，保留日志并单独诊断，不能放宽保护或替换起点后记为通过。

通过冒烟后，可用 `offline/validation.csv` 的八个历史组合做小样本复核。原始 A4、P1 均保持原策略。A4-12 检查重复超时，A4-10 检查停稳后的超限，A4-39 检查不能免发的真实短段，A4-24 检查未知空间保护，P1-48 检查坐标系。P1-02、P1-30 与 A4-31 是原成功对照。比较原有效决策保持情况、故障是否回归、碰撞、总用时、路径长度及停止判断。复验清单只供评估，不导入导航策略。不要在进行中的 255 回合里插队或混算。
