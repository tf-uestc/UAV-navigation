# 新版使用教程

本分支新增 [CabinLake 五视角实验教程](../uav-on/pano90/deployment.md)，覆盖单任务、双并发预检、三并发正式队列与断点续跑。下文仍可用于原串行与定位流程。若已在 `pano90` 工作树中，请留在当前目录。

先在 Windows 免费预览。只有执行 Linux 在线实验时才需要仿真器和 VLM 凭据。`--dry-run`、日志回放和评分不会启动场景，也不会调用模型。下文命令均在项目根目录执行，除非明确说明切换目录。

## 1. 找到代码并试运行

已有独立工作树时，在 PowerShell 中进入它。

```powershell
Set-Location -LiteralPath 'E:\毕业论文\项目\UAV-navigation-main\refactor'
git status -sb
python run.py --help
python run.py --platform gazebo --policy A --scene warehouse --dry-run
python run.py --platform airsim --benchmark uav_on --policy A --scene CabinLake --mode official4 --dry-run
python run.py --platform airsim --benchmark uav_on --policy D --scene CabinLake --mode rot8 --dry-run
```

新电脑在空的父目录执行以下命令。已有工作树无需再克隆。

```bash
git clone --branch feat/refactor --single-branch https://github.com/tf-uestc/UAV-navigation.git
cd UAV-navigation
```

预览只需 Python 3.8 或更高版本的标准库。AirSim 预览中 `annotation=missing` 表示还没有本地标注，参数仍可检查。`verified` 表示校验过对应文件的摘要，并会列出任务编号。联网下载标注需要另行执行 `fetch`。

| 参数 | 用法 |
|---|---|
| `--platform`、`--scene` | 必填，分别指定 `gazebo` 或 `airsim` 及对应场景。AirSim 默认评测 UAV-ON |
| `--policy` | 选择 A 至 G，默认 A。[策略差异](architecture.md) |
| `--mode` | 仅 AirSim，默认 `official4`。`rot8` 用前相机原地左转，每次全景需 21 次旋转动作 |
| `--tasks` 或 `--limit` | 默认 1。普通 UAV-ON 先按 seed 打乱，再取前 N。固定队列默认 20。Gazebo 逐轮递增场景种子 |
| `--seed` | AirSim 默认 42。Gazebo 默认 241。固定仓库布局由 `--mirror` 切换，改 seed 不会随机化仓库 |
| `--max-actions` 或 `--action-budget` | AirSim 1 至 150，含转向与 STOP。房间以搜索轮数计，仓库固定一次观测点移动 |
| `--call-limit` | 每轮模型请求上限，默认 32，包含修复与复核。Gazebo 的调用计量覆盖试验进程和检测节点 |
| `--model` | 覆盖 `VLM_MODEL`。AirSim 未设置时用历史 `qwen3.8-omni-flash`。Gazebo 未覆盖时由部署环境加载 |
| `--out`、`--data`、`--port` | 输出根目录、UAV-ON 标注根目录、本机 RPC 端口。默认端口 41451。不要将 key 放入这些参数 |
| `--condition`、`--mirror` | Gazebo 专用，设置条件及镜像。无参数时取该场景的第一个条件、左布局 |

## 2. Windows 离线开发

建议用 Python 3.8.10 与记录版本对齐。先准备依赖，后续可断网测试。OpenCV 在 Windows 下对部分非 ASCII 绝对路径支持有限，请从仓库根目录传入相对路径。

```powershell
python -m venv .venv
$py = '.\.venv\Scripts\python.exe'
$env:PYTHONUTF8 = '1'
& $py -m pip install -r requirements-refactor.txt
& $py -m benchmarks.uav_on.dataset fetch --scene CabinLake
& $py run.py --platform airsim --scene CabinLake --cohort cabinlake20 --dry-run
& $py -m unittest discover -s tests/refactor
```

只验证 CabinLake 时，不需要其他地图。要无跳过地重跑全部测试，先获取[原作者工具](https://github.com/iLearn-Lab/ACMMM25-UAV_ON/tree/91068321ddb10fdab1db977777fa3d787466b0d1)和全部验证标注。已有 `outside/UAV_ON` 时跳过克隆并核对版本。标注下载不会下载 UE 场景或训练地图。

```powershell
git clone https://github.com/iLearn-Lab/ACMMM25-UAV_ON.git outside/UAV_ON
git -C outside/UAV_ON checkout --detach 91068321ddb10fdab1db977777fa3d787466b0d1
& $py -m benchmarks.uav_on.dataset fetch
$env:PYTHONPATH = 'tools/phase2'
& $py -m unittest discover -s tests/offline
& $py -m unittest discover -s tests/uavon
& $py -m unittest discover -s tests/refactor
```

出现 `skipped` 时加 `-v` 查看缺少的文件。原始数据不进入 Git，历史复核步骤见[回放说明](validation.md)。

## 3. AirSim 与 UAV-ON 在线实验

### 3.1 准备一台 Linux 主机

AutoDL 使用有图形渲染能力的 x86-64 Linux 主机。历史记录为 Ubuntu 20.04、RTX 3080 Ti。确认显卡驱动和 Vulkan 图形环境可用，UE4 需要普通用户，仿真与 Python 在同一台主机。本项目不自动租机、开机、关机或下载场景。只下载 [CabinLake 测试场景](https://huggingface.co/datasets/Kyaren/UAV-ON-envs-test/tree/main)，解压后定位 `CabinLake.sh`。

在 Linux 仓库根目录执行。以下假设从全新克隆开始。

```bash
python3.8 -m venv .venv
source .venv/bin/activate
python -m pip install 'pip<25.1' wheel setuptools
python -m pip install -r requirements-refactor.txt msgpack-rpc-python==0.4.1
python -m pip install --no-build-isolation --no-deps airsim==1.8.1
python -c 'import airsim, numpy, cv2'
git clone https://github.com/iLearn-Lab/ACMMM25-UAV_ON.git outside/UAV_ON
git -C outside/UAV_ON checkout --detach 91068321ddb10fdab1db977777fa3d787466b0d1
python -m benchmarks.uav_on.dataset fetch --scene CabinLake
python tools/phase2/uav_on.py settings --scene CabinLake --port 41451
```

在解压目录运行最后一步打印的 `bash CabinLake.sh ...` 命令，保持窗口运行。使用打印出的绝对 settings 路径。该命令用离屏渲染，仅监听本机。RPC 会查找 `Drone_1`，地图名称需自行与 `--scene` 对齐。切换地图时应停止原场景，用新场景名重新生成设置并启动对应场景。

### 3.2 先跑一个任务

另开 Bash，回到同一仓库目录。VLM 凭据通过进程环境传递，以下输入不回显。真实运行可能产生模型和租机费用，先确认模型服务仍提供相同模型、限额和计费。

```bash
source .venv/bin/activate
read -rsp 'VLM key ' VLM_API_KEY
echo
export VLM_API_KEY
export VLM_MODEL=qwen3.8-omni-flash
python run.py --platform airsim --benchmark uav_on --scene CabinLake --policy A --mode official4 --tasks 1 --seed 42 --out test-results/pilot
```

先检查 `test-results/pilot/CabinLake/A/official4/summary.json` 的 `pending` 和 `all`。若出现 `takeoff failed`、`spawn collision`、`start mismatch`，应检查场景、相机与起点。程序保留中断记录，不能将未正常启动的任务计为成功。

### 3.3 按历史顺序复现 80 轮

固定队列包含 ID 25、23、19、45、46、37、30、2、29、6、28、36、7、17、41、39、10、27、13、16。队列保留最初三个任务，另外 17 个基于起距和标注面积选出。直接用 `--tasks 20` 得到随机样本，和这组编号不同。以下四批串行共 80 轮，独立于 pilot。

```bash
for policy in A D
do
  for mode in official4 rot8
  do
    python run.py --platform airsim --benchmark uav_on --policy "$policy" --scene CabinLake --mode "$mode" --cohort cabinlake20 --seed 42 --max-actions 150 --call-limit 32 --model qwen3.8-omni-flash --out test-results/reproduction || break 2
  done
done
unset VLM_API_KEY
```

单组结果位于 `输出根/场景/策略/模式`。`manifest.json` 固定源码、配置、任务、模式、模型和预算。中断后，恢复凭据并重复同一命令，跳过已有 `result.json` 的任务，未完成轮次创建新 attempt，已发出的请求可能再次计费。同组不要并发运行。清单变化会拒绝续跑，需换 `--out`。不可向旧代码的历史目录续写。模型在线回复具有随机性，不能保证获得相同分数。

### 3.4 评分与可视化

```bash
base=test-results/reproduction/CabinLake
python -m benchmarks.uav_on.compare "$base/A/official4" "$base/D/official4" --out "$base/pair-A4-D4"
python outside/UAV_ON/utils/classify_metric.py --base_root "$base/A/official4/official"
python -m benchmarks.uav_on.visualize "$base/A/official4" --out "$base/A4.html"
```

打开 `A4.html` 查看按任务绘制的水平航迹。绿点为起点，橙点为终点。`trials.csv` 记录逐轮结果，`summary.json` 区分已完成数、待完成数和起点是否已在阈值内。`episodes/任务号/attempt-*/` 保存 RGB-D、请求收据、身份、地图、候选点和动作。不要公开原始收据。报告某个方法的成功率时，分母只能是该方法的任务数。

## 4. Gazebo 与 Jetson

建议使用已通过原项目验收的 Ubuntu 20.04、ROS Noetic、Gazebo Classic 11、MAVROS、PX4 v1.14.0、EGO 和工作空间。参考[原环境记录](../deployment/environment_2026-11-02.md)和[分段验收](../deployment/segment_validation_2026-11-09.md)。Jetson 上可以先跑纯 Python 预览。ARM 主机沿用已验证的 ROS 环境、系统 OpenCV、NumPy、requests 与本机图形驱动，不要把 x86 的 UE4 场景或 Python 虚拟环境直接复制过去。这里没有验证在 Jetson 上本地运行官方场景。

已有 SITL 安装时，把 `PHASE2_SITL_INSTALL` 设为实际包含 `runtime.env`、`business-install` 和 `UAV-navigation` 的安装根目录。下面用 `$HOME/uav-sitl` 作为示例。`runtime.env` 指定的 `UAV_SECRET_ENV` 应指向仅自己可读的仓库外配置文件，其中设置 `VLM_MODEL` 和 `VLM_API_KEY`。确认版本与当前检出一致。

```bash
export PHASE2_SITL_INSTALL="$HOME/uav-sitl"
export UAV_RUNTIME_CONFIG="$PHASE2_SITL_INSTALL/runtime.env"
bash "$PHASE2_SITL_INSTALL/UAV-navigation/tools/deployment/uav_runtime.sh" check
python3 run.py --platform gazebo --policy A --scene warehouse --dry-run
python3 run.py --platform gazebo --policy D --scene two_room_backpacks --condition partial --mirror --seed 241 --tasks 2 --dry-run
```

从干净提交构建新安装时，先按原部署记录准备好已编译的 PX4、含固定提交的 EGO 仓库及仓库外密钥文件。以下路径为示例，输出目录必须为空。脚本会创建独立工作树并构建 catkin。原脚本含 x86 图形库路径，Jetson 应复用其专用运行环境并单独检查库路径。

```bash
export PHASE2_SITL_INSTALL="$HOME/uav-sitl-new"
mkdir "$PHASE2_SITL_INSTALL"
bash tools/deployment/build_runtime.sh "$PHASE2_SITL_INSTALL" "$HOME/ego-planner" "$HOME/PX4-Autopilot" "$HOME/.config/uav/secret.env"
```

仅在已有仿真部署就绪、没有连接实机且允许产生 VLM 调用时执行下面的命令。启动脚本核对模拟时间、机型、地面与解锁状态，按冷启动方式安装场景。

```bash
python3 run.py --platform gazebo --scene warehouse --policy A --out test-results/storage
python3 run.py --platform gazebo --scene adjacent_room_backpack --policy B --out test-results/chair
python3 run.py --platform gazebo --scene two_room_backpacks --condition clear --policy D --seed 241 --tasks 2 --out test-results/table
```

| 场景 | 条件和默认预算 |
|---|---|
| `warehouse` | clear，纸箱与货架关系，一次观测点移动 |
| `adjacent_room_backpack` | clear，隔壁房间椅子上的红色背包，5 轮 |
| `two_room_backpacks` | clear、partial 或 change，5 轮。change 触发首轮后场景事件，原固定矩阵继续用 clear、partial |
| `three_room_backpacks` | near 为 6 轮，far 为 8 轮 |
| `same_room_backpacks` | far 或 near，5 轮 |
| `blind_corner_backpacks` | low 或 high，6 轮 |

输出在 `输出根/场景/策略/条件-布局/seed-N/`。查看 `run/flight.json`、`trial.log`、`provider.jsonl` 和 `physics-contacts.json`。房间任务还保存轨迹和检测证据。单次执行不自动覆盖已有目录。恢复多轮任务时，改用第一个未运行种子和剩余数量。若有残留的失败轮，另选输出目录并保留旧证据。房间 `found` 需要独立判分后才能用作正式成功率。

两房间示例按实际试验返回码填入最后的参数。下面假定上一条命令正常退出，第一轮使用左布局、241 号种子。

```bash
python3 -c "from pathlib import Path; from benchmarks.gazebo.backpack_grade import score; print(score(Path('test-results/table/two_room_backpacks/D/clear-left/seed-241'),'D','clear','left',241,0)['row'])"
```

## 5. 保留的旧入口

```bash
python tools/phase2/uav_on.py plan --scene CabinLake --policy A --mode rot8 --limit 1
python tools/phase2/experiment.py --help
python tools/phase2/experiment.py test-results/legacy-room --policy D --scene two_room_backpacks --condition partial --mirror
```

最后一行会在 Linux 启动真实的 SITL 试验。旧 `uav_on.py run` 未指定 `--limit` 时保留原来运行整个场景的行为。新的 `run.py` 则默认只跑一轮。使用 `python -m uavon.data` 等旧模块时，把 `tools/phase2` 加入 `PYTHONPATH`。
