# 3080Ti 单机部署与实验手册

仅用于后续已获授权的 x86-64 仿真实例。当前阶段没有启动 AutoDL。下面的命令都从本分支仓库根目录执行。它们不负责租卡、开机、上传图像或转发公网端口。只有明确执行带模型授权的实验才会调用模型。

## 1　先找缓存，确认镜像

选 Ubuntu 20.04 x86-64 和可用 NVIDIA Vulkan 环境。ROS Noetic、Python 3.8 与该组合匹配。如果旧实例只有更高版本 Ubuntu，优先使用已有的 Focal 仿真容器。不要在付费主机上原地降级系统、驱动或 CUDA。检查容器是否允许使用图形与计算能力。不能只凭 `nvidia-smi` 判断无头渲染可用。

```bash
uname -m
head -3 /etc/os-release
df -h /root/autodl-tmp
nvidia-smi --query-gpu=name,memory.free --format=csv
find /root/autodl-tmp -maxdepth 9 \( -name '*Linux-Shipping' -o -name 'CabinLake.sh' -o -name 'AirVLNSimulatorServerTool.py' -o -name 'CabinLake.json' -o -name 'px4_sitl_default' \) -print | head -30
git branch --show-current
git rev-parse HEAD
bash tools/deployment/airsim/install.sh --dry-run
```

需要的内容如下。尽量直接设置环境变量指向现有缓存。只迁移源码和配置，不要上传 Jetson 的构建产物。

| 内容 | 选用版本与检查 |
|---|---|
| ROS / MAVROS | Noetic，机载参照 MAVROS 1.20.1。核对消息定义和地理数据。两个平台小版本差异写入回执 |
| PX4 | v1.14.0，提交 `b8c541dd7277ed735139d7d1bfb829d61fbe29fb`，目标 `px4_sitl_default` |
| EGO | `bfda51284c8c1b476043255a8145ef925a3778a5`，按顺序应用 managed-integration、known-space-guard、dependency-manifest、depth-pixel 四个项目补丁 |
| 客户端 | Python 3.8，NumPy 1.24.4、OpenCV headless 4.10.0.84、requests 2.32.4、msgpack-rpc-python 0.4.1、airsim 1.8.1 |
| UAV-ON | [上游源码](https://github.com/iLearn-Lab/ACMMM25-UAV_ON/tree/91068321ddb10fdab1db977777fa3d787466b0d1) 与本项目固定的 [验证标注](https://huggingface.co/datasets/Kyaren/UAV-ON-dataset/tree/401767d69eca1643adf6690ad86160f2a09275d7) |
| 场景 | [UAV-ON 1.0 测试场景](https://huggingface.co/datasets/Kyaren/UAV-ON-envs-test/tree/main) 的 CabinLake。优先复用原包，未确认缺失前不下载大型资源。Venice 的上游启动名拼作 Vinice_test1 |

参考 [PX4 v1.14 Linux 开发环境](https://docs.px4.io/v1.14/en/dev_setup/dev_env_linux_ubuntu)、[ROS 软件包源](https://github.com/ros-infrastructure/ros-apt-source)、[AirSim PX4 仿真连接](https://microsoft.github.io/AirSim/px4_sitl/)。安装脚本的语法和预演已在 Linux 验证。目标镜像的联网安装、包源可用性、编译与渲染仍待验证。

## 2　准备独立环境

安装脚本仅在显式提供 `--execute` 且系统是 x86-64 Focal 时运行。它检查依赖、安装缺项、构建独立 venv、按提交校验 PX4、用 EGO 原始源码创建本地副本并应用补丁，再编译两个 catkin 工作空间。不自动获取场景与标注。已有 PX4 构建或 EGO 仓库可分别指定 `PX4_SOURCE` 和 `EGO_SOURCE`；需要确保 PX4 缓存是对应提交的干净仿真构建。

```bash
export SIM_PREFIX=/root/autodl-tmp/uav-continuous
bash tools/deployment/airsim/install.sh --execute
source "$SIM_PREFIX/environment.bash"
rosversion -d
rosversion mavros
rospack find ego_planner
rospack find uav_vln_bringup
python -m unittest discover -s tests/continuous
python -m tools.experiments.continuous.rpc_fixture
```

设置下列变量为上一步找到的路径。若已把原始源码与标注分别放到 `outside/UAV_ON` 和 `outside/UAV-ON-data`，可沿用默认值。`UE_BIN` 应直接指向场景的 Linux 可执行文件。渲染器以无特权用户 `uavsim` 运行。场景目录需要该用户可读、可遍历，保持源码、结果和凭据目录隔离。遇到路径问题将场景提供给专用账户，避免开放整棵用户主目录。

```bash
export DATA="${DATA:-$PWD/outside/UAV-ON-data}"
export UPSTREAM="${UPSTREAM:-$PWD/outside/UAV_ON}"
export OUT="${OUT:-$SIM_PREFIX/results-v1}"
test -x "${UE_BIN:?set the cached CabinLake Linux binary}"
test -f "$DATA/valset/CabinLake.json"
test -f "$UPSTREAM/airsim_plugin/AirVLNSimulatorServerTool.py"
COMMON=(--data "$DATA" --upstream "$UPSTREAM" --ue-bin "$UE_BIN" --sitl-build "$SITL_BUILD" --ue-user uavsim)
python -m tools.deployment.airsim.ops health --dry-run
python -m tools.experiments.continuous.check_profiles --scene CabinLake --data "$DATA" --upstream "$UPSTREAM" --dry-run
python -m tools.deployment.airsim.ops health "${COMMON[@]}"
python -m tools.deployment.airsim.ops profile "${COMMON[@]}" --scene CabinLake --episode 0 --dry-run
python -m tools.deployment.airsim.ops profile "${COMMON[@]}" --out "$SIM_PREFIX/px4-check.json"
```

配置输出只创建新文件。运行任务时会依据题目生成独立 `settings.json` 和临时用户目录，无须覆盖系统配置。场景参数沿用 `-RenderOffscreen -NoSound -NoVSync --settings=…`。Vulkan 不可用时禁止用空画面模式继续做视觉实验。

## 3　分级验收

先用只读试验确认镜像与传感器。随后用无模型的 1.2 米短航段验证运动。以下队列每次只启动一道题，原固定动作通过原始 `run_one` 和官方导出适配器执行，新后端通过 `run.py` 启动。不需要公网传 ROS、MAVLink 或图像。

```bash
Q=(python -m tools.experiments.continuous.queue --scene CabinLake --out "$OUT" "${COMMON[@]}")
"${Q[@]}" --phase full --dry-run
"${Q[@]}" --phase stationary --execute
"${Q[@]}" --phase smoke --execute
```

直接诊断某一组时可使用统一入口。省略最后的 `--dry-run` 才会启动本地仿真。

```bash
python run.py --platform airsim --scene CabinLake --motion ego --controller px4_sitl \
  --episode 0 --stage stationary "${COMMON[@]}" --out "$OUT/diagnostic" --dry-run
python run.py --platform airsim --scene CabinLake --motion discrete --controller simpleflight --dry-run
python run.py --platform gazebo --scene two_room_backpacks --motion ego --controller px4_sitl --dry-run
```

### 各关的退出条件

1. 静态阶段没有解锁或移动。确认镜像支持 PX4Multirotor，TCP 4560 连接建立，MAVROS 反馈新鲜、未解锁。确认 `Drone_1`、四个原相机、规划相机、彩色分辨率、深度有效值、曝光时间与地图就绪。若静态四视图在地面无有效回波，应先排查地形、出生点和插件。
2. 无模型短航段要求模拟起飞后世界起点误差不超过 0.5 米、偏航误差不超过 3°。核查标注绝对 NED 与车辆局部 NED 是否同源，确认里程计和世界真值误差曲线。检查相机未被机身遮挡，有效姿态、深度、样条和悬停正常。若该方向有障碍，应换经现场确认的安全仿真起点进行诊断并说明差异，不能替换正式题目的起点。
3. 有模型前再次核对报价、余额、剩余时间和图像发送授权。使用既有密钥文件或环境变量，不把内容写在命令行或日志。默认模型从 `configs/policies.yaml` 读取。以下命令会产生费用，本轮未执行。

```bash
"${Q[@]}" --phase single --execute --allow-model
"${Q[@]}" --phase pilot --execute --allow-model
"${Q[@]}" --phase full --execute --allow-model
```

`single` 为第 0 题五组，`pilot` 为 0、11、18 号三题十五组，分别覆盖常规流程、初始空站和历史多候选拒选。`full` 为全部 51 题五组。清单一致时跳过已完成项目，所以累计为 255 项。进入完整阶段前先检查这三题中各组耗时、异常、模型回执、显存、地图延迟和控制追踪。固定 150 动作组与连续组分开报告。`controls` 额外提供三题的原策略加 PX4 航点控制、拒选修复加 EGO。额外组不计入 255 项。

如果只看 SimpleFlight 航点与 PX4 加 EGO 的差异，会同时改变控制器和规划器。用 `controls` 中的 PX4 航点组帮助分离两种效应。默认提示保持不变。提示澄清和独立评分只在单独输出根目录运行。

## 4　故障和恢复

| 症状 | 先查的证据 | 处理 |
|---|---|---|
| 没有 4560 监听，或只出现 SimpleFlight | `settings.json`、`ue-tail.log`、引擎日志中的实际配置 | 查插件与设置加载路径。若封装不支持 PX4，可先用支持 PX4 的测试场景验证接口，必要时用授权源码重打包。单独标记场景和版本，不能冒充原场景同条件结果 |
| 飞控有回环连接但无里程计 | `px4.log`、`mavros.log`、系统编号与端口 | 确保实例 0。无串口，14540 / 14580 供仿真 API，14550 / 18570 供遥测。ROS 主站 11331，RPC 41451。不要复用有其他仿真进程的主机 |
| 时间不递增或深度缺失 | `events.jsonl` 中的弃帧原因，检查渲染和客户端时间域 | 不向运动模式移植 `simPause`、固定帧推进、瞬移和跨题复位。若时钟不兼容，先修正同步，再继续 |
| 未知区、占用或长时间无轨迹 | 局部地图原点、深度相机位置、`planner.log`、最近的会话编号 | 等待有效新图并补充视角。区分明确拒绝、规划超时和失联，保留安全检查 |
| 模型返回空值或非法结构 | `cloud-*.json`、`verify-*.json`、视觉证据与实际计费 | 只把已收到且不合规的答复归入拒选。网络、鉴权和缺失回执必须单列，不自动重试收费请求 |
| 中途退出 | `worker.log`、`interrupted.json`、`processes.jsonl` 和任务目录 | 先核对进程、费用和现有结果，再按原命令恢复。已发生费用而未完成的尝试需要显式 `--retry-interrupted`。改代码、标注或模型后启用新结果根目录 |

每次模拟都新建 `attempt-…`。退出时按相反顺序回收本次启动的进程组。异常退出后可用下面的命令检查确切尝试目录。清理只对匹配启动时刻、命令、进程组及目录的自有进程生效，并压缩该次大日志，保留评分、图像与任务日志。

```bash
python -m tools.deployment.airsim.ops cleanup --attempt "$ATTEMPT" --dry-run
python -m tools.deployment.airsim.ops cleanup --attempt "$ATTEMPT" --execute
```

多实例目前明确禁用。要扩容，先证明 RPC、TCP、两对 UDP、ROS 主站、进程目录和日志隔离，再比较单实例与双实例的吞吐、显存、丢帧和时间偏差。原三并发经验不能直接套用。

## 5　预算和场景

每卡时 1.14 元、模型每题 0.02613 元均来自旧记录。原离散组参考 11,829.544 秒 / 51 题。其他时长是为租卡决策设定的假设，包含连续模式可能更长的跟踪等待。以下以单并发估算，未加入安装、排错、跨场景、意外重试和另两组消融。

| 对照 | 假设秒/题 | 51 题卡时 | 租卡元 |
|---|---:|---:|---:|
| 原策略固定动作 | 232 | 3.29 | 3.75 |
| 原策略可变航点 | 350 | 4.96 | 5.65 |
| 原策略 EGO | 520 | 7.37 | 8.40 |
| 终止前接管固定动作 | 275 | 3.90 | 4.44 |
| 终止前接管 EGO | 590 | 8.36 | 9.53 |

完整队列预计约 27.87 卡时，卡费 31.77 元，模型约 6.66 元，合计约 38.43 元。三题十五组约 1.64 小时和 2.26 元。若五组实际每题平均耗时比假设多 25%，综合成本约 46.37 元。首次联调另留 2～4 小时。金额均需用首批回执和实时租卡报价更新。

基于上轮冻结的场景统计，以下是保留的 1.0 场景。距离为起点到目标直线距离中位数，后向指目标初始方向在后方。指标各自描述难点，不能由它们推出单一难度排名。

| 场景 | 题数 | 距离中位数（米） | 小目标占比 | 后向占比 | 五组队列 |
|---|---:|---:|---:|---:|---:|
| CabinLake | 51 | 38.47 | 68.6% | 31.4% | 255 |
| BrushifyUrban | 60 | 42.53 | 38.3% | 26.7% | 300 |
| WinterTown | 79 | 42.00 | 75.9% | 21.5% | 395 |
| Venice | 50 | 39.58 | 66.0% | 30.0% | 250 |
| UrbanJapan | 55 | 38.96 | 67.3% | 23.6% | 275 |

CabinLake 有 15 题同时属于小目标与后向。跨场景阶段可用 BrushifyUrban 对照小目标比例，WinterTown 检查小目标压力，Venice 与 UrbanJapan 补充相近距离但不同朝向分布的环境。先用各场景三题预演。更换 `--scene` 的同时要更换对应场景的可执行文件。
