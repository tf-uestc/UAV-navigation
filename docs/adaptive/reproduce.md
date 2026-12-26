# 从原始回合到研究图表

## 目录和版本

代码工作树记为 C，旁边的 `adaptive-navigation-results` 记为 R。下列命令的工作目录均为 C。R 保存研究数据，Git 仅保留[选择性汇总](report.md)和复现程序。公开仓库不带模拟器、验证集、家庭网络信息、登录材料和原始图像。若只有仓库，可运行单元测试并阅读汇总。需要完全重算时须备好有使用权的原始记录和相同标注。禁止把空文件填作缺失证据。

|层次|版本与证据|
|---|---|
|起点|eedcfc1，原四组历史表现及重构、定位、调度均保留|
|冻结|f92356d 固定方法，8cd4da4 早期测量。development 和 validation 对应旧结果|
|几何|1b79774 拐角、e75d4fd 去圆盘、cb7a487 单格锚定。交付数值取 `metrics/anchor`|
|设备|3422c90 主实验与追加，5c2bc14、483b7e3 预试。ARM 全量栅格对照为 e75d4fd|
|派生|后续提交补充汇总、图表、队列核验和文档，没有把旧回执换成新的 SHA|

同版本恢复依赖 HEAD、输入文件尺寸和时间戳、版本指纹及参数。跨机复制即使内容相同也可能触发校验，应在新输出目录重建回执。不要修改回执或重置原工作树。若要重现当时的提交，在已有提交历史的仓库用独立路径建立 `git worktree add --detach ../adaptive-cb7a487 cb7a487`，在该树配置已获授权的本地标注和依赖。新提交运行的结果单独标注版本，不覆盖原发布数据。

## Windows 离线入口

实测 Windows 10.0.26300，Python 3.8.10、NumPy 1.24.4、OpenCV 4.10.0.84。已有 `uav-on/.venv` 时直接复用。参见[环境教程](../refactor/usage.md)。`outside/UAV_ON` 和 `outside/UAV-ON-data` 分别放置原评价实现和官方数据。历史位置见 R 下 `baseline/index.csv`，包括 `../uav-on-pano90-results` 和 `../uav12/twenty`。这些目录只读。

```powershell
$Py = (Resolve-Path '..\uav-on\.venv\Scripts\python.exe').Path
$R = (Resolve-Path '..\adaptive-navigation-results').Path
$T = 'tools\experiments\adaptive'
$env:PYTHONUTF8 = '1'
$env:OMP_NUM_THREADS = '1'
$env:OPENBLAS_NUM_THREADS = '1'
git rev-parse HEAD
& $Py -c "import sys,cv2,numpy;print(sys.version,cv2.__version__,numpy.__version__)"
& $Py -m benchmarks.replay.replay --help
& $Py -m benchmarks.replay.evaluator --help
& $Py -m benchmarks.replay.prefix --help
```

为独立复查新建输出，以下小样本仅核对 A4 的 9、11、26 号。要复查全部原轨迹，在全新输出下去掉 `--tasks` 与 `--groups`。`--span 0 10` 是含首尾的题号区间。`--scene` 默认 CabinLake，切换场景须先提供相应历史索引。`--split` 可取 development、reserved、all。

```powershell
$X = Join-Path $R ('reproducibility\check-' + (Get-Date -Format yyyyMMdd-HHmmss))
& $Py -m benchmarks.replay.replay --groups A4 --tasks 9 11 26 --workers 2 --out "$X\strict"
if ($LASTEXITCODE) { throw '先检查 strict/summary.csv 中不一致的记录' }
& $Py -m benchmarks.replay.evaluator --strict "$X\strict" --tasks 9 11 26 --split all --variants B0 B9 B8 --workers 2 --out "$X\decisions"
& $Py -m benchmarks.replay.prefix --strict "$X\strict" --tasks 9 11 26 --variants B9 B8 --workers 2 --out "$X\prefix"
```

`strict` 是存档输入严格一致，`partial` 需要查看 differences 和 issue。前缀的动作分歧、观测不相容及超出原记录都是正常研究结局。若只关心历史状态，不能将前缀以外的单步反事实拼成新轨迹。

### 全量重建命令

对同一任务，先确保四组处于同一划分。输入已完整并且没有重复写入者时才续跑。需要重新研究时，在隔离副本中使用以下目录结构。现有归档已有 204 条严格回放、3590 条独立状态对照和 204 条前缀，无需为浏览重算。

```powershell
& $Py -m benchmarks.replay.diagnostics --workers 3 --out "$R\diagnostics" --resume
& $Py -m benchmarks.replay.replay --workers 3 --out "$R\replay\strict" --resume
if ($LASTEXITCODE) {throw '原始回放尚未通过'}
& $Py -m benchmarks.replay.evaluator --split all --workers 3 --strict "$R\replay\strict" --out "$R\experiments\anchor" --resume
& $Py -m benchmarks.replay.prefix --workers 3 --strict "$R\replay\strict" --variants B8 B9 B7 B6 --out "$R\replay\anchor-prefix" --resume
& $Py -m benchmarks.replay.evaluator --split development --workers 2 --variants B0 B8 --sensitivity --strict "$R\replay\strict" --out "$R\experiments\anchor-sensitivity" --resume
& $Py -m benchmarks.replay.latency --tasks 9 11 18 25 30 46 --out "$R\experiments\anchor-timing"
```

计时要求新目录。旧几何对照由相应的独立提交产生，不可用当前提交改名冒充历史版本。基础 `stats.py` 读取旧版 development 和 validation。`release.py` 默认要求原 `metrics/variants.json` 及 corner-audit、sensor、anchor 三组存档。`fault_audit.py` 保留旧几何对照，交付口径取 `injected_anchor` 内的 anchor 标记。`support_check.py` 用最终实现重新检查三种运动支持。复用现有 R 时应先仅备份会被改写的派生表和图片，禁改原始日志。下列步骤在**已有完整研究归档的工作副本**内运行，所有失败先查相应日志。

```powershell
function Invoke-LocalStudy {
    param([string]$Name,[string[]]$Options=@())
    $Log = Join-Path $R "logs\rebuild-$Name.txt"
    & $Py "$T\$Name.py" @Options *> $Log
    if ($LASTEXITCODE) {Get-Content $Log -Tail 5; throw "$Name failed"}
}
Invoke-LocalStudy release
Invoke-LocalStudy paired_results
Invoke-LocalStudy extras
Invoke-LocalStudy media
Invoke-LocalStudy fault_audit
Invoke-LocalStudy pose_stress @('--anchor')
Invoke-LocalStudy robust_routes @('--anchor')
Invoke-LocalStudy followup
Invoke-LocalStudy support_check
Invoke-LocalStudy verify_archive @('--hash')
Invoke-LocalStudy assets
```

`verify_archive` 核对 204 份历史索引、204 条前缀、153 个未来作业及 43 个仿真目录。`--hash` 另核对本地全部原文件与 ARM 增量，时间随磁盘而变。`paired_results` 和 `extras` 只从通过验收的批次目录读取判分材料。`media` 检查 43 份视频与帧时序。工作副本还需保留旧图 28 对应的 `metrics/rear_control.json`、`metrics/depth_control.json` 等历史派生数据。旧图生成脚本分别为 `rear_evidence.py`、`depth_control.py`，注意其几何版本。

## Jetson ARM 与 Gazebo

已测 aarch64、L4T R35.5、ROS Noetic、Gazebo 11.15.1、MAVROS 1.20.1、PX4 v1.14.0 b8c541dd、EGO。JetPack 元包版本未知。原工程与研究目录分开。ARM 只用已有小样本做离线检查和原生 Gazebo 仿真。不要在 ARM 启动 x86 UE。

以下命令使用已存在的隔离研究安装。`latest` 是 cb7a487，`audit` 是 e75d4fd，`project` 是 3422c90。历史计时和严格回放的输出不能混在一起。下列只使用本地索引。已有输出时先查看 summary 和日志，不并发写同一路径。

```bash
D="$HOME/.local/share/uav-sim/adaptive-1226"
cd "$D/latest"
export PYTHONPATH="$D/pydeps" OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
/usr/bin/python3 -m unittest discover -s tests/adaptive
/usr/bin/python3 -m benchmarks.replay.latency --index ../replay-sample/index.json --tasks 9 11 18 25 30 46 --out ../timing-repro
cd "$D/audit"
/usr/bin/python3 tools/experiments/adaptive/reference_grid.py --raster --index ../replay-a4/index.json --out ../raster-repro --resume
```

参考距离变换使用独立进程内替换。原生 OpenCV 与参考栅格结果分别保留。新 ARM 输入可由 `benchmarks.replay.pack` 按允许名单产生，只允许显式指定任务。当前设备已有输入，不需要再传。

### 仿真部署和预览

常规 SITL 安装见[部署与运行](../refactor/usage.md)。配对脚本还要求独立根目录、`project` 工程、`session-state`、`trials`、`logs`、本次预算文件及由部署者保管的私有运行配置。普通安装目录名可能是 UAV-navigation，不能直接指向原用户工程。建立新环境时由既有 SITL 部署流程在单独目录编译，配置中的项目路径应与相应独立树一致。禁止复制密钥、覆盖既有环境或把真机串口带入仿真。配置未就绪时只做计划检查。

```bash
cd "$D/project"
git rev-parse HEAD
/usr/bin/python3 run.py --platform gazebo --scene two_room_backpacks --condition partial --policy A --variant B8 --seed 252 --call-limit 32 --model qwen3.8-omni-flash --dry-run
/usr/bin/python3 tools/experiments/adaptive/jetson_pairs.py --plan
```

只有另获计费授权、全新目录、预算守卫和仿真隔离检查就绪后，才可在相应根目录运行以下命令。这里展示原实验次序，勿对已封存队列重新启动。先完成[烟雾与接线检查](gazebo-protocol.md)，实际配对脚本由根目录调用。

```bash
cd "$D"
ps -C rosmaster,gzserver,mavros_node,px4,tegrastats -o pid,comm
/usr/bin/python3 project/tools/experiments/adaptive/jetson_pairs.py --through 16
/usr/bin/python3 latest/tools/experiments/adaptive/extra_pairs.py
```

追加队列脚本来自较新的 latest 树，运行时仍从当前根目录的 project 导入主实验驱动并核验原 SHA。每轮由 `jetson_trial.sh` 冷启动、采样并停止仿真。主队列每个条件只在基础设施故障时补一次，连续两次异常时暂停调查。独立判分读取飞行轨迹、进入情况、目标位置、图像支持、接触和落地证据。预试、主试验和追加互不合并。退出后按进程名核对并确认研究实例没有遗留，仅处理明确归属本次的进程，不触碰其他 ROS 作业，不关机。下次 UAV-ON 仅使用[独立 GPU 队列说明](next.md)。

## 生成图表、交互页面和 Excel

图形运行时需要 Matplotlib、NumPy、Pillow 及中文字体。报告数据生成仍用原 Python 3.8。工作簿用 Node 和 `@oai/artifact-tool`，浏览器验证用 Playwright 与本地 Edge。以下脚本约定 PlotPy、Node、Modules 指向已有桌面运行时的 Python 可执行文件、Node 可执行文件和 node_modules 目录。使用单独的 PowerShell 进程，避免把绘图依赖导入原 3.8 环境。

```powershell
$env:PYTHONPATH = '../pano90/outside/plotdeps'
$env:MPLCONFIGDIR = (Resolve-Path './outside').Path
& $PlotPy "$T\figures.py" all
if ($LASTEXITCODE) {throw '检查图形数据版本和字体'}
Remove-Item Env:PYTHONPATH
& $Py "$T\report_data.py"
$Build = Join-Path $R 'reproducibility\office'
if (!(Test-Path $Build)) {New-Item -ItemType Directory -Path $Build | Out-Null}
if (!(Test-Path "$Build\node_modules")) {New-Item -ItemType Junction -Path "$Build\node_modules" -Target $Modules | Out-Null}
Copy-Item "$T\workbook.mjs","$T\check_html.mjs" -Destination $Build
& $Node "$Build\workbook.mjs" "$R"
& $Py "$T\publish_summary.py" --local
& $Node "$Build\check_html.mjs" "$R" "C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe"
```

检查 `figures/index.csv` 和 `index.json` 的版本、路径与单位。直接打开 `reports/index.html`，组合选择任务 32、A4、误停、开发，切换至保留应得到空表。图与视频按相对路径引用，移动时保留 R 下结构。Excel 的原始和派生表单独保存，打开研究概览后可在副本中检查历史成功值变化。不要用 Excel 打开再保存原始日志。

## 最终测试

```powershell
$env:PYTHONPATH = 'tools/phase2'
foreach ($Suite in 'uavon','refactor','offline','localization','adaptive') {
    & $Py -m unittest discover -s "tests/$Suite" -v *> "$R\logs\regression-$Suite.txt"
    if ($LASTEXITCODE) {Get-Content "$R\logs\regression-$Suite.txt" -Tail 6; throw $Suite}
}
git diff --check
```

本次 Windows 五组分别通过 39、25、179、25、78 项，共 346 项。原四组 268 项全部保留。Jetson 在 cb7a487 通过当时的 75 项自适应测试，后增加的 3 个队列与归档用例在 Windows 验证。跨平台重复执行不累计。新增测试覆盖拒选、异常深度、单格证据、候选、停止、预算、泄漏保护、首次分歧及调度封存。完整研究报告见[结果与局限](report.md)。
