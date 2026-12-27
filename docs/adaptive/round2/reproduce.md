# 第二轮复现说明

从第一轮发布 `1bb7f33` 继续。所有命令均在研究 worktree 根目录运行，使用项目 Python。所有实验只访问模拟数据或本地生成的几何环境。保留原归档，在新的输出根复现。不要把整个结果目录放进 Git。第二轮没有增加 VLM 用量。机载主机、个人路径、密钥和原始图像不属于发布内容。

## 版本与依赖

|内容|复核点|
|---|---|
|第一轮传感器锚定与 B9|`cb7a487`，结果随 `1bb7f33` 归档|
|H4 / H5 / H6 设计|`cda1206`|
|B10 所选命令|`621c679`|
|四图与第五图独立阶段|`4c80d9e`|
|H6 / H7a 历史停止|`196a49c`|
|H8 净距必要条件|`9175c52`|
|H9 外部证据与 H10 协议|`0fdeed2`|
|B11、几何闭环所用控制器|`70378b7`|
|H11 传感与闭环脚本|`b605449`|
|H12 提前终止实现|`de8dd4f`|
|H13 落点邻域复核|`e15bbe4`|

硬件计时取自本次运行。归档前缀回执会记录当次 Git SHA。在相同代码、不同发布点复测时，应当逐字段比较命令和事件，不复制 Git 字段。历史目录定义、官方数据、环境及原始来源见[第一轮复现](../reproduce.md)。本轮分析使用 Python 3.8.10、NumPy、OpenCV 及原项目包。绘图另用带 Matplotlib 和中文字体的解释器。机载回放使用独立 CPU 导出，指定原地图的浮点距离计算，不替换系统库。

## 一　原控制器与新增接口

`run.py` 原参数和默认行为不变。只有显式选择 AirSim 的 `--variant B10` 或 `--variant B11` 才启用这两种重排。两者不挂接 Gazebo 实飞入口。没有改变既有三臂试验或调度器。`navigation_core/exploration/bounded.py` 中的 `BoundedRecovery` 是单独的等价实现，采用类级接口，默认仍全枚举。

- `navigation_core/exploration/robust.py` 生成通过 B9 约束的完整路径、可重放的首段，记录原始站点、命令、扰动得分和选中索引。
- `configs/robust_recovery.yaml` 只存新增的 B10 基础设置。B11 继承这些设置，附加动作与探索约束。运行清单会记录所用设置，旧 B9 清单没有改变。
- `benchmarks/replay/prefix.py` 使用记录中的实际相机和回复，只匹配一致前缀。首个不匹配的动作立即中断读图。H5 的四图状态、H11 的合成深度都不读取历史模型回复。
- `tools/experiments/adaptive/round2` 下的统计与作图模块使用结果副本。标签只用于离线整理，不能导回导航策略。H7 只保留本地预检，H7a 使用历史双回执。

## 二　离线回放与分析顺序

使用与第一轮等价的新工作区，其上级有按原目录组织的归档和 `adaptive-navigation-results`。准备好 `replay/strict`、`replay/anchor-prefix`、`experiments/anchor`、`reports/tables.json`。下面的 `round2` 必须为新目录，使用其他目录时应复制整个工作区结构以隔离固定相对路径。只把成功生成的输出用于下一步。原始前缀的 SHA 与指纹不一致时应停下核查来源。

```powershell
$R = '../adaptive-navigation-results'
$N = "$R/round2"
$M = 'tools.experiments.adaptive.round2'
$env:OPENBLAS_NUM_THREADS = '1'
$env:OMP_NUM_THREADS = '1'
$env:PYTHONUTF8 = '1'
New-Item -ItemType Directory -Path "$N/checks" -ErrorAction Stop
python -m benchmarks.replay.prefix --workers 3 --strict "$R/replay/strict" --variants B10 --out "$N/prefix" --resume
python -m benchmarks.replay.prefix --workers 2 --strict "$R/replay/strict" --variants B11 --out "$N/prefix11" --resume
python -m "$M.terminal"
python -m "$M.rear" --workers 3
python -m "$M.stops"
python -m "$M.opportunity" --workers 2
python -m "$M.summarize"
python -m "$M.witness" --workers 2
python -m "$M.guard" --workers 3
python -m "$M.sensitivity"
python -m "$M.maps"
python -m "$M.power"
python -m "$M.latency" "$N/checks/latency-pc.json" --workers 2
python -m "$M.synthetic" "$N/pilot" --smoke --source 70378b7
```

`rear` 先完成 102 条前四图记录，再进入后图阶段。每个后图输出绑定输入结果摘要。已经保存的同版本回执可用相同命令续跑。新版本不要覆盖原版。其他派生表必须从同一组输入生成。`opportunity` 对已存在的回执报错是为了防止无意覆盖。

`stops` 先生成不带标签的证据，再与历史判分连接。`witness` 在决策冻结后才使用同一任务另外三组的其他机位。`sensitivity` 是观察主结果后的描述性分析，未用于改动候选。距离变换没有墙时可能返回极大的有限数。57 个前图和 50 个后图没有墙体，相关距离在汇总表记为空，保留原始栅格不变。

## 三　机载断网试验

机载端已有 51 条 A4 的脱敏回放索引和输入哈希，沿用原数据。本次只传代码补丁及脚本，没有重传数据。按第一轮[机载验证](../reproduce.md)的方法准备独立导出与依赖。如下命令使用新建目录及完整版本标记。复现实验时 `SOURCE` 应填实际运行的完整控制版本。原批次分不同时间导出，若统一使用最新提交复算，机载和 Windows 均须使用该提交并分别生成回执。

```bash
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
M=tools.experiments.adaptive.round2
SOURCE=$(git rev-parse HEAD)
python3 -m "$M.arm_prefix" "$ARCHIVE/index.json" "$OUT/arm.json" --source "$SOURCE"
python3 -m "$M.synthetic" "$OUT/pilot" --smoke --source "$SOURCE"
python3 -m "$M.synthetic" "$OUT/main" --source "$SOURCE"
python3 -m "$M.latency" "$OUT/latency-arm.json" --index "$ARCHIVE/index.json" --tasks 3 7 21 23 26 33 34 40 46 47
python3 -m "$M.edge_trial" "$OUT/edge" --source "$SOURCE"
```

`ARCHIVE` 指向已核对的既有回放目录，`OUT` 为可写的全新输出。若使用无 Git 目录的导出，`SOURCE` 由导出方给定。几何闭环通过 `--resume` 只接续已完整保存的相同方案种子。不要在计时期间另起竞争性的 CPU 任务。测试使用离线的 `requests` 拦截，不需要 API 环境文件，不运行 ROS、PX4、Gazebo 或在线客户端。

先取回 `arm.json`、`latency-arm.json`、`pilot/paired.json.gz`、`main/paired.json.gz` 四个文件并核对 SHA256。后两个在 Windows 的 `round2/checks` 中分别命名为 `pilot-arm.json.gz` 和 `paired.json.gz`。再取回 `edge/edge.json.gz` 和下述 `pilot-drift-arm.json`，同样核对 SHA256。这六个文件都放在 `checks` 目录，不回传深度图。

另在 Windows 运行 `python -m "$M.pilot_drift" "$N/checks/pilot-arm.json.gz" "$N/checks/pilot-drift-pc.json" --pc "$N/pilot/paired.json.gz" --cases "$N/checks/pilot-cases.json"`。只传由合成种子序号和分歧动作组成的小型 cases 文件到机载独立目录。在机载回放环境运行 `python3 -m "$M.pilot_drift" "$OUT/pilot/paired.json.gz" "$OUT/pilot-drift-arm.json" --cases "$OUT/pilot-cases.json"`。两端都只核对试跑到首次分歧。若本地版本没有出现跨端分歧，则无需此补充步骤。

```powershell
python -m "$M.closed_summary"
python -m "$M.visibility_check"
python -m "$M.edge_check" --workers 3
python -m "$M.edge_results"
python -m "$M.audit"
python -m "$M.plates"
python -m "$M.dashboard"
python -m "$M.public"
python tools/experiments/adaptive/online.py check --data outside/UAV-ON-data --out "$N/checks/dry"
```

图表保存在 `round2/figures`，按 CSV 索引找到输入、版本、样本与图注。HTML 直接读取内嵌数据，保留相对路径以访问图表和第一轮原件。工作簿另用随应用提供的 Node 与 `@oai/artifact-tool` 运行 `workbook.mjs`，传入 `round2` 绝对目录。`check_dashboard.mjs` 需要 Playwright 和本地浏览器，参数依次为结果目录和浏览器可执行文件。离线网页与表格无需登录。

## 四　审计标准

1. 两个前缀各 51 条，原成功 11 条逐动作保留，22 个中断都只在录制结束后分歧。机载 B10 复查全部 51 条。
2. H5 栅格 469 份，逐项比较墙、已观测、可走、净距、原点与分辨率。H8 记录每一个反例。不能把通过必要条件的方向直接当作可执行路径。
3. H10 比较 491 个状态的触发与选择，逐条检查原动作预算和原预计未知空间比例。H12 验证完整枚举与提前终止的站点、命令、路径、事件、得分及上界。
4. H11 逐条核对种子、布局、首帧、每一步转向与位移、采集序列、接触标志和计数。试跑单独保留，正式结论只用 384 回合。
5. H13 对开发例重建宽线与单像素射线图，审查原 298 套命令，另用 48 个新种子对照 192 条回合。开发例的两次运行不能合并进新种子。
6. 回归命令为 `python -m unittest discover -s tests/<suite> -v`，设置 `PYTHONPATH=tools/phase2`，依次选择 `uavon`、`refactor`、`offline`、`localization`、`adaptive`。本轮 Windows 分别运行 39、25、179、25、122 项。机载单测是子集，不重复相加。
