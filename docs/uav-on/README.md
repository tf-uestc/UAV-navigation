# UAV-ON 1.0 迁移与复现

本分支的 [CabinLake 51 任务配对结果](pano90/README.md)和[离屏调度命令](pano90/deployment.md)另列。以下是初版协议与历史记录。

当前 feat/refactor 的统一入口和固定 20 任务队列见[新版教程](../refactor/usage.md)。以下保留原版实验记录与兼容命令。

本轮先冻结 A 的决策，再对同一组任务分别运行官方四相机和主动旋转八视角。起点是 SITL [7ce040e](https://github.com/tf-uestc/UAV-navigation/commit/7ce040e54a6027ed642842854ad182ed00963654)。已完成 [CabinLake 20 个任务的 80 轮在线评测](cabinlake/README.md)。完整验证集仍待测。请勿把测试通过数、旧 Gazebo 成绩或起点在阈值内的比例当作导航成功率。

## 实验合同

| 项目 | 约定 |
|---|---|
| 任务 | [作者发布的 JSON](https://huggingface.co/datasets/Kyaren/UAV-ON-dataset/tree/401767d69eca1643adf6690ad86160f2a09275d7/UAV-ON-data) 中的 valset，用场景名和 episode_id 联合标识 |
| 参考实现 | [UAV-ON 9106832](https://github.com/iLearn-Lab/ACMMM25-UAV_ON/tree/91068321ddb10fdab1db977777fa3d787466b0d1) 的固定动作、相机和指标。官方 AOA 与项目 A 是两种方法 |
| 策略可见 | 类别 true_name、尺寸 size、外观 description、当前 RGB-D、由起点及动作累计的名义位姿。策略从未接收目标坐标、物体实例 ID、参考距离和成功标志 |
| official4 | 一次读取前、左、右、下。推理使用标签和图像，俯视图参与目标定位，不把地面当作可通行水平空间 |
| rot8 | 仅前相机，每次相对上次向左旋转 45°，从初始航向开始拍 8 张。七次间隔各消耗三个 15° 动作，合计 21 步，后续调整朝向照常计费 |
| 动作预算 | 每任务最多 150 步，水平位移 5 m，升降 2 m，转向 15°。STOP 占一次调用。默认每任务 32 次模型请求，包括失败、复核和格式重试 |
| 评测范围 | 测搜索、空间定位、主动观测和停止。仿真动作替代 PX4、MAVROS、EGO 及降落，不覆盖真实定位、飞控和避障验收 |

### 改动边界

- 保留原 [候选点评分](../../tools/phase2/frontiers.py)、[选点和深度支持](../../tools/phase2/room_policy.py)、[身份复核](../../tools/phase2/room_reference.py)、[A～G 交互](../../tools/phase2/visual_policy.py) 和接收端。A 对当前观测独立核验。B～G 首次复核获取新观测，C 携带上轮判断，D 传递 next_prompt，E 检查地标预测，F 使用局部裁剪，G 使用地标方向图。需要同位置新帧时用两次有成本的反向转向，避免复用暂停画面。
- [共用搜索代码](../../tools/phase2/navigation_core.py) 使用传感器数据构图。地图保持 201×201，栅格从 0.1 m 放大至 0.5 m，水平射线最远清空 40 m。沿用可达性、增益、路径代价、方向多样性和历史分支候选。原 Gazebo 投影和判据仍走旧路径。
- [AirSim 适配器](../../tools/phase2/uavon/sim.py) 读取 512×512 RGB 和 256×256 DepthPerspective，按官方客户端截断至 100 m 并量化到 8 位。对齐颜色掩码，按深度图内参归一化视线，旋转至机体及世界 ENU，再加相机偏移。饱和深度不得确认目标。名义相机姿态由官方外参和累计指令计算，真实渲染与指令的偏差仍需联调。
- [动作适配](../../tools/phase2/uavon/runner.py) 将已选观察点的路由离散化。确认目标后按估计方位接近，垂向差占主导时升降。以原 2.4 m 观察距离和 0.65 m 一致性容差的五倍作为第一版固定值。两次新观测投影一致且估计距离不超过 12 m 才发 STOP。搜索仍以水平探索为主，没有加入新的三维规划器或针对某个场景的任务规则。离散动作的偏差及碰撞风险需要实测。

## Windows 验证

从仓库根目录运行。目录 outside、.venv、test-results 只在本地保存。无需安装 ROS、Gazebo、AirSim、CUDA 或模型，以下操作不会请求 VLM。已有虚拟环境可跳过创建和安装。

```powershell
python -m venv .venv
$py = '.\.venv\Scripts\python.exe'
$env:PYTHONUTF8 = '1'
$env:PYTHONPATH = 'tools/phase2'
& $py -m pip install -r tools/phase2/requirements-uavon.txt
git clone https://github.com/iLearn-Lab/ACMMM25-UAV_ON.git outside/UAV_ON
git -C outside/UAV_ON checkout --detach 91068321ddb10fdab1db977777fa3d787466b0d1
& $py -m uavon.data fetch
& $py -m uavon.data fetch --split trainset
& $py -m uavon.data analyze --output test-results/valset.json
& $py -m uavon.data analyze --split trainset --output test-results/trainset.json
& $py tools/phase2/uav_on.py plan --scene CabinLake --policy A --mode official4 --limit 3
& $py tools/phase2/uav_on.py plan --scene CabinLake --policy A --mode rot8 --limit 3
& $py -m unittest discover -s tests/offline
& $py -m unittest discover -s tests/uavon -v
```

只需要一个场景时可用 `python tools/phase2/uavon/data.py fetch --scene CabinLake`。完整任务测试及对照脚本依赖本地标注和官方源码，缺少时相应测试会显示 skipped。历史回放另需原项目的本地证据包，执行 `python -X utf8 -m uavon.replay ../phase2-policy-results/report/evidence.zip`，需先按上面设置 PYTHONPATH。

### 2026-12-22 离线验证记录

| 检查 | 结果 |
|---|---|
| 环境 | Windows，Python 3.8.10，NumPy 1.24.4，OpenCV 4.10.0 |
| 任务清单 | [测试分布及哈希](valset.json) 覆盖 14 个场景和 1,000 条任务，[训练分布及哈希](trainset.json) 覆盖 10 个场景和 10,375 条发布记录。逐文件按 SHA-256 核对 |
| 测试集 | 629 个小、210 个中、161 个大目标任务。按三维起点距离，732 条小于 50 m，268 条在 50 至 100 m 之间 |
| 阈值 | 原始距离字段有 84 条不超过 20 m，按坐标重算为 72 条。报告单列这 72 条和其余 928 条，主分母保留完整任务 |
| 清单预检 | 14 个场景设置可从上游源码生成，1,000 个起点的四相机旋转矩阵和两种模式的任务配对核对通过。CabinLake 共 51 条，seed 42 前三条 ID 为 25、23、19 |
| 代码回归 | 原有 176 项和新增 19 项测试通过。合成目标在 7 个策略 × 2 种视角下完成观测、移动、复核、停止。更换隐藏真值仅改变评分，未改变动作或提示词 |
| Gazebo 回放 | 旧 42 轮中 47 条有身份判定的记录全部重算一致，21 次匹配、23 次未见、3 次外观冲突。固定历史识别回复，仅重算判定及目标投影，不复现飞行或在线推理 |
| 指标对照 | 6 条人工轨迹导出后运行作者原始 utils/classify_metric.py，SR、OSR、DTS、SPL 与本地聚合结果在显示精度内一致。单测另覆盖碰撞、超步、零移动和停止边界。尚未对照真实上游飞行日志 |

## Linux 单场景联调

使用支持图形渲染的 x86-64 Linux，只取 [CabinLake 测试包](https://huggingface.co/datasets/Kyaren/UAV-ON-envs-test/tree/main)，压缩后约 2.12 GB。将其解压到独立目录，确认其中有 CabinLake.sh。无需下载训练场景或完整地图包。先检查磁盘余量和 GPU。使用独立 Python 3.8 环境，安装 AirSim 前先装好其导入时所需的包。已在 Ubuntu 20.04 和 RTX 3080 Ti 上运行，UE4 需要非 root 用户。

```bash
python3.8 -m venv .venv
source .venv/bin/activate
export PYTHONPATH="$PWD/tools/phase2"
python -m pip install 'pip<25.1' wheel setuptools
python -m pip install -r tools/phase2/requirements-uavon.txt msgpack-rpc-python==0.4.1
python -m pip install --no-build-isolation --no-deps airsim==1.8.1
python -c 'import airsim, cv2, numpy'
git clone https://github.com/iLearn-Lab/ACMMM25-UAV_ON.git outside/UAV_ON
git -C outside/UAV_ON checkout --detach 91068321ddb10fdab1db977777fa3d787466b0d1
python -m uavon.data fetch --scene CabinLake
python tools/phase2/uav_on.py settings --scene CabinLake --port 41451
```

使用上一步打印的命令，在解压的 CabinLake 目录启动单个场景。适配器从官方设置字典生成 settings.json，直接连接本机 SimpleFlight，不依赖上游多场景服务器。请核对正在运行的地图与 --scene 一致，RPC 只检查 Drone_1，无法从连接自动证明地图名称。先检查位姿、相机朝向、深度、暂停与 150 帧推进、撞击状态。初始碰撞单独记录为中断，不挪动起点，不自动改写分母。

在第二个终端回到仓库，激活相同环境。仅下列 run 会调用 DashScope 兼容接口并产生费用，使用私密环境注入 VLM_API_KEY 和 VLM_MODEL。为与 SITL 对照，优先确认原模型 qwen3.8-omni-flash 当前可用，保持两组模型一致。不要提交密钥。先跑单条联调，校准后另建正式输出目录。

```bash
source .venv/bin/activate
export PYTHONPATH="$PWD/tools/phase2"
python tools/phase2/uav_on.py run --scene CabinLake --policy A --mode official4 --limit 1 --out test-results/pilot
python tools/phase2/uav_on.py run --scene CabinLake --policy A --mode rot8 --limit 1 --out test-results/pilot
python -m uavon.compare test-results/pilot/CabinLake/A/official4 test-results/pilot/CabinLake/A/rot8 --out test-results/pilot/pair
python outside/UAV_ON/utils/classify_metric.py --base_root test-results/pilot/CabinLake/A/official4/official
```

### 正式运行与复核

1. 单条通过后，用相同 seed 和 limit 做小样本资源估算。不要用联调结果筛选正式任务。若调参用过测试任务，单独标注开发样本。冻结版本后去掉 --limit 跑单场景全量，再逐场景执行。官方指出 CityPark、BrushifyRoad、Slum 和 DownTown 存在问题，仅用其余 733 条需要明确标为子集。
2. 每种配置独立保存 manifest.json、episodes、trials.csv、summary.json 与 official 日志树。相同命令从首个未完成任务重试，保留旧尝试，已完成任务不重复付费。源码、模型、任务、预算或 seed 改变后必须换输出目录。勿对同一配置并发写入。通信故障会中止批次，报告显示 pending。日志中的 tokens_reported 仅统计供应商实际返回用量的调用，费用按当期账单核对。
3. [计分实现](../../tools/phase2/uavon/metrics.py) 以名义指令轨迹对齐官方固定步长实现。显式 STOP 且三维末距不超过 20 m 才成功。OSR 保留途中小于 20 m、碰撞清除及末步边界规则。DTS 用末距均值，SPL 按参考测地距离和累计移动距离计算，零路程按上游脚本计零。模型格式失败、调用上限和无候选记为未成功，单独保存原因，不能当作系统中断剔除。官方脚本用于复核四项聚合指标，额外终止原因及动作次数以本地记录为准。
4. 用 uavon.compare 检查配对，输出逐条 paired.csv 和 comparison.json。两组任务清单、顺序、模型、代码、预算必须相同，只比较双方完成的任务，缺失 ID 明列。比较 SR、OSR、DTS、SPL、碰撞、转向与总步数、耗时、请求次数。official4 表示遵守四相机输入，项目另有 32 次调用预算和停止规则，未经联调和协议核对不能宣称复现论文分数。rot8 始终单独报告。
