# UAV-navigation · 跨平台实验

**AirSim 可选激光雷达**　[开关、验证结果与复测命令](docs/airsim-lidar/README.md)

AirSim 连续 EGO 仍默认使用前向深度相机。加上 `--lidar` 后，EGO 同时融合三维激光雷达回波。启用前需用新补丁编译 EGO。现有四路任务相机、VLM 输入和 PX4 定位方式保持原样。

**连续导航修复验证**　[中文结论](docs/ego-fix/README.md)　[交互图表](docs/ego-fix/index.html)　[实验对照](docs/ego-fix/comparison.csv)　[复验步骤](docs/ego-fix/验证步骤.md)

本分支处理制动后重复规划、短轨迹加速度超限和约 7.4° 的航向偏差。验证覆盖历史记录、机载 EGO 和 PX4 软件在环。修复版在 CabinLake 的完整渲染任务成功率仍待实测。

**VLM 选点研究**　[从原始 A4 看起](docs/prompt-decision/README.md)　[综合报告](docs/prompt-decision/reports/综合研究报告.md)　[交互图表](docs/prompt-decision/reports/index.html)　[推荐 Prompt](docs/prompt-decision/prompts/推荐Prompt.md)

在同一批 183 个未参与调参的历史状态上，原始 A4 有 57 次提议得到几何或目标投影支持，P1、P2、P3 分别为 63、61、63 次。P3 优先进入后续仿真。差值区间均含零，原有飞行入口和默认策略保持不变。

**AirSim 连续导航**　[先看架构和验证范围](docs/airsim-px4-ego/README.md)　[3080Ti 部署与实验](docs/airsim-px4-ego/deployment/AutoDL部署与实验.md)

保留原离散入口。新增可变航点与 PX4 软件在环连续规划入口。Jetson 已验证传感器回放、静态遥测、合成轨迹跟踪和 Gazebo 回归。打包场景的真实渲染闭环待 x86-64 主机验证。

**第二轮研究**　[两轮结果与完整消融](docs/adaptive/round2/results.md)　[复现说明](docs/adaptive/round2/reproduce.md)　[冻结的在线计划](docs/adaptive/next.md)

新增 B10 抗扰重排和 B11 动作及收益约束，两者仅在离散接管时参与选路。四图条件下 44 个任务的 288 个可移动位置中，B10 重档通过率提高 9.55 个百分点，预计未知空间比例降低 3.32 个百分点。B11 重档提高 1.07 个百分点，在真实中断点保持 B9 的选择。在线主比较仍为 B9 对 B0。

`feat/adaptive-navigation` 基于 `feat/uav-on-pano90` 的 `eedcfc1`。新增 A4 探索中断恢复、离散路线检查、目标复核、严格离线回放与 Jetson 仿真验证。保留原策略 A–G、三种观测模式、自定位和调度入口。省略 `--variant` 和 `--variants` 即沿用原逻辑。

**先看结论**　原 A4 在 CabinLake 成功 11/51。B9 在原 22 个拒选或空站终态中找到 10 条有地图支持的平移，严格复现全部 11 条原成功轨迹。Gazebo 主试验中原控制器成功 14/16，B8 成功 12/16。新策略的 UAV-ON 成功率仍待实测。

[中文研究报告](docs/adaptive/report.md) · [算法与开关](docs/adaptive/design.md) · [离线复现与 Jetson 部署](docs/adaptive/reproduce.md) · [论文矩阵](docs/adaptive/literature.md) · [下次在线队列](docs/adaptive/next.md)

在仓库根目录预览计划，命令不启动仿真或模型请求。

```powershell
python run.py --platform airsim --scene CabinLake --mode official4 --variants B0 B9 B8 --schedule dynamic --workers 3 --tasks 51 --dry-run
```

## 既有实验与定位

`feat/uav-on-pano90` 从 `feat/refactor` 的 `45ccca9` 建立。在 AirSim 上增加左转 90° 补拍和动态任务队列。两组策略在相同的 51 条 CabinLake 任务上配对。原串行入口和 Gazebo 自定位路径保留。

[实验结果与案例](docs/uav-on/pano90/README.md) · [运行命令](docs/uav-on/pano90/deployment.md) · [相机和坐标](docs/uav-on/pano90/observation.md) · [调度设计](docs/uav-on/pano90/scheduler.md) · [离线复核](docs/uav-on/pano90/analysis.md)

`feat/localization` 从 `feat/refactor` 的 `af47dce` 建立。在 Gazebo 中可切换原始链路、统一 MAVROS 里程计和 FAST-LIVO2 雷达惯性定位。AirSim 入口及 A 至 G 策略保持独立。实机仅开放只读输入检查。

[定位配置和复现实验](docs/localization/usage.md) · [合并前 8 轮回归](docs/localization/regression.md) · [历史 16 轮实测与失败分析](docs/localization/results.md) · [降落专项](docs/localization/touchdown.md)

[安装和完整教程](docs/refactor/usage.md) · [架构图、迁移表与 A 至 G](docs/refactor/architecture.md) · [验证记录](docs/refactor/validation.md) · [完整文件树](docs/refactor/tree.txt) · [阶段总结](docs/阶段性总结/阶段总结.docx)

## 从预览开始

在仓库根目录执行。以下命令只输出计划，Windows 可用，无需启动仿真或配置密钥。

```bash
python run.py --help
python run.py --platform gazebo --policy A --scene warehouse --dry-run
python run.py --platform gazebo --localization fast_livo --camera d435i --policy A --scene two_room_backpacks --dry-run
python run.py --platform gazebo --localization fast_livo --scene two_room_backpacks --localization-test sequence --dry-run
python run.py --platform airsim --benchmark uav_on --policy A --scene CabinLake --mode official4 --dry-run
python run.py --platform airsim --benchmark uav_on --policy D --scene CabinLake --mode rot8 --cohort cabinlake20 --dry-run
python run.py --platform airsim --benchmark uav_on --scene CabinLake --policies A D --mode panoramic90 --tasks 51 --workers 3 --schedule dynamic --dry-run
```

在已配置的 Linux 仿真环境中，按教程准备场景、凭据与独立输出目录后再去掉 `--dry-run`。默认仅一轮，`--cohort cabinlake20` 使用历史固定 20 条任务。实际导航实验会调用模型。带 `--localization-test` 的固定轨迹专项关闭检测和模型调用。旧环境变量 `UAV_LOC_TEST` 已停用，使用前请清除。

## 本次交付

| 目录 | 用途 |
|---|---|
| `navigation_core/` | 感知、几何、记忆、探索、接收和策略 |
| `adapters/` | Gazebo 传感器及飞控、AirSim RPC 和实机抽象 |
| `benchmarks/` | UAV-ON 数据、评分、批处理、可视化与 Gazebo 独立评分 |
| `configs/` | 场景、默认预算、相机模式、策略与固定任务清单 |
| `tests/`、`tools/regression/` | 离线测试与历史回放 |

Jetson 上已经完成 Gazebo 七项动作验收及策略 A 的 16 轮冷启动对照。雷达惯性定位在 8 轮导航中的三维均方根误差平均为 5.63 厘米。针对当时出现的飞控高度反馈偏差，后续仅调整了 FAST-LIVO2 仿真的机体接触模型。[降落专项的 7 轮回归](docs/localization/touchdown.md)均通过降落检查，实机尚未验证。

下文为历史开发记录。CabinLake 80 轮和双房间背包 42 轮为原有离线复核数据。当前分支的操作请优先参考[定位使用说明](docs/localization/usage.md)。

---

## UAV-ON 1.0 迁移实验

[Windows 离线验证、Linux 单场景联调与评分说明](docs/uav-on/README.md)

本分支从 SITL `7ce040e` 迁移 A～G 的目标搜索与核验逻辑，提供四相机和主动旋转八视角两种观测方式。离线回放与合成测试单独记录，真实场景成绩由 AirSim 运行生成。

[CabinLake 实测与复现说明](docs/uav-on/cabinlake/README.md) · 20 个任务，A4、A8、D4、D8 共 80 轮。

## Windows 离线修复分支状态

早期 Windows 修复计划见 docs/reviews/windows_tasks_2026-10-29.txt。
离线通过不等于 ROS、Gazebo、PX4 飞行验证通过；Ubuntu 清单仍需执行。
不要将旧 README 中的历史运行进度当作本修复分支的仿真验收结果。

在仓库根目录运行：

    python -m pip install -r requirements-offline.txt
    python tools/run_offline_tests.py --log test-results/offline.txt
    python tools/run_offline_replay.py --output test-results/replay.json

测试不访问真实 API，不需要 ROS。核心逻辑使用标准库，图像数组测试使用 NumPy。
每份结果记录实际解释器、NumPy 版本及代码/测试摘要；Python 3.8 实测留 Ubuntu U01。
也可使用 python -m unittest discover -s tests/offline -p "test_*.py" -v。

接口迁移说明：

- 检测业务结果使用 /uav/detection_result 的版本化 JSON String，mission_id/request_id 独立于 Header.seq。
- /uav/target_world 保留为无任务身份的可视化/直接模式输出，任务管理器不再用它驱动接近。
- Path.header.stamp 为绝对起始时间，逐点时间戳也为绝对时间；生产者与跟随器必须同步升级。
- navigation_core/bridge.py 是离线决策核心，尚未替换旧 setpoint_bridge.py。
- 控制唯一发布者、实际 EGO 目标确认/连续重规划、相机标定和飞控接线仍须 Ubuntu U03-U08 验证。
- 深度+odom与点云双路建图问题、EGO 目标 z=1 硬编码尚待实际版本核对；当前不得宣称完整避障闭环已验证。


基于视觉大模型（VLM）的无人机自主搜救导航系统 —— 硕士毕业设计。

## 项目简介

实现无人机在 ROS + Gazebo + PX4 SITL 仿真中的完整导航链路：

```
自然语言指令 → VLM 目标检测 → 3D 定位(TF) → EGO-Planner 轨迹规划 → MAVROS 飞控 → PX4 执行
```

### 核心模块

| 模块 | 实现 | 说明 |
|------|------|------|
| VLM 视觉理解 | `qwen_vl_grounding.py` | Qwen-VL via DashScope API, bbox grounding + 深度融合 |
| 3D 定位 | `detector_node.py` | 像素→相机光学系→map 坐标系（TF 历史时间戳） |
| 轨迹规划 | `ego_adapter.py` → `planner_node.py` | EGO-Planner C++ 节点桥接 |
| 轨迹播放 | `trajectory_follower.py` | 30Hz 线性插值，输出 goal_pose 流 |
| 飞控接口 | `setpoint_bridge.py` | FSM 状态机，MAVROS Offboard 控制（稳定，零改动） |
| 任务管理 | `mission_manager.py` | 持续搜索 FSM（IDLE→SEARCHING→APPROACHING→HOVER），偏航扫描 + 弓字形覆盖 ★ |

## 目录结构

```
├── ws/                                    # ROS workspace
│   └── src/
│       ├── uav_vln_bringup/              # 主功能包
│       │   ├── launch/                    # ROS launch 文件 (8个)
│       │   │   ├── vlm_navigation_full.launch  # 完整链路 (VLM+EGO)
│       │   │   ├── vlm_navigation.launch        # VLM + 直接 setpoint
│       │   │   ├── test_planner_ego.launch      # EGO 集成测试 (无VLM)
│       │   │   ├── test_planner_dummy.launch    # Dummy 规划器测试
│       │   │   ├── ego_planner.launch           # EGO-Planner 核心
│       │   │   ├── mavros_px4_sitl.launch       # MAVROS + TF 配置
│       │   │   ├── mavros_mocap.launch          # MAVROS + 动捕
│       │   │   └── takeoff_land_demo.launch     # 起飞降落演示
│       │   ├── config/
│       │   │   ├── ego_planner_params.yaml
│       │   │   └── mission_params.yaml          # 任务搜索参数
│       │   ├── scripts/
│       │   │   ├── base_detector.py         # Detector ABC + Detection 数据类
│       │   │   ├── qwen_vl_grounding.py     # Qwen-VL 检测器实现
│       │   │   ├── detector_node.py         # 检测 ROS 节点
│       │   │   ├── mission_manager.py       # 任务状态机 + 持续搜索 ★
│       │   │   ├── planner_node.py          # 规划 ROS 节点 (importlib 加载)
│       │   │   ├── trajectory_follower.py   # 轨迹→setpoint 插值播放
│       │   │   ├── setpoint_bridge.py       # 飞控 FSM (不可修改)
│       │   │   ├── tf_healthcheck.py        # 启动 TF 树验证
│       │   │   ├── takeoff_land.py          # 起飞降落演示
│       │   │   └── planning/                # Planner 实现
│       │   │       ├── base.py              # Planner ABC + Trajectory 数据类
│       │   │       ├── ego_adapter.py       # EGO-Planner 桥接
│       │   │       └── dummy_planner.py     # 测试桩
│       │   ├── CMakeLists.txt
│       │   └── package.xml
│       └── ego-planner/                    # EGO-Planner (独立 workspace)
├── simulation/                             # 仿真配置
│   └── px4_gazebo_classic/
│       ├── worlds/                         # 自定义 world 文件
│       │   ├── search_rescue.world         # 搜救场景 (起降台 + 红色支架)
│       │   ├── empty.world                 # 空白世界 (fallback)
│       │   └── ...                         # 其他 PX4 自带世界
│       └── models/
│           └── depth_camera/               # Iris 深度相机无人机模型
├── docs/                                   # 文档
├── test/                                   # 测试
├── .env                                    # API Key (gitignored)
├── scripts_start_px4_sitl_gazebo.sh        # PX4 SITL + Gazebo 启动脚本
├── scripts_demo_full.sh                    # 完整 demo 一键启动
├── scripts_demo_all.sh                     # 全部 demo
├── CLAUDE.md                               # AI 助手指引
├── plan.md                                 # 项目计划书
└── README.md
```

## 环境要求

- Ubuntu 20.04
- ROS Noetic
- PX4-Autopilot v1.13.3 (`/home/tf/PX4-Autopilot`)
- Gazebo Classic 11
- DashScope API Key (通义千问)

## 快速开始

### 1. 编译

```bash
cd ws
source /opt/ros/noetic/setup.bash
catkin_make
```

### 2. 启动 PX4 SITL + Gazebo（终端 1）

```bash
cd /home/tf/毕业设计
WORLD=search_rescue ./scripts_start_px4_sitl_gazebo.sh
```

### 3. 编译（首次或修改代码后）

```bash
cd /home/tf/毕业设计/ws
source /opt/ros/noetic/setup.bash
catkin_make
```

### 4. 启动完整导航链路（终端 2）

```bash
cd /home/tf/毕业设计/ws
source /opt/ros/noetic/setup.bash
source src/ego-planner/devel/setup.bash   # ← EGO 必须在主 workspace 之前！
source devel/setup.bash
source /home/tf/毕业设计/.env
roslaunch uav_vln_bringup vlm_navigation_full.launch
```

### 5. 发送指令（终端 3）

```bash
# 起飞
rostopic pub -1 /uav/state_cmd std_msgs/String "data: 'takeoff'"
# VLM 检测 + 导航
rostopic pub -1 /uav/instruction std_msgs/String "data: '{\"target\":{\"text\":\"红色支架\"}}'"
# 降落
rostopic pub -1 /uav/state_cmd std_msgs/String "data: 'land'"
```

### 6. 查看调试图像（终端 4）

```bash
rosrun rqt_image_view rqt_image_view /uav/target_debug
```

## ROS Topic 合约

| Topic | 类型 | 方向 | 说明 |
|-------|------|------|------|
| `/uav/instruction` | String (JSON) | 输入 | 目标描述 `{"target":{"text":"红色支架"}}` |
| `/uav/state_cmd` | String | 输入 | 状态命令 TAKEOFF/LAND/HOVER/RTL/EMERGENCY |
| `/uav/target_world` | PointStamped | 输出 | 检测目标在 map 坐标系中的 3D 位置 |
| `/uav/trajectory` | Path | 输出 | 规划轨迹 (map 坐标系) |
| `/uav/goal_pose` | PoseStamped | 输出 | ≥20Hz setpoint 流，消费于 setpoint_bridge |
| `/uav/target_debug` | Image | 输出 | 标注检测结果的调试图像 |
| `/uav/planner_status` | String | 输出 | 规划器状态 OK/FAIL/PLANNING/MAP_NOT_READY |

## TF 帧链 (REP-105 + REP-103)

```
map → odom → base_link → camera_link → camera_link_optical
```

- `map`: 全局 ENU 坐标系 (east-north-up)
- `camera_link_optical`: ROS 光学约定 (z-forward, x-right, y-down)，VLM 检测结果在此帧

## 模块契约 (ABC + importlib)

所有可替换组件遵循同一模式：抽象基类定义接口，具体实现在子目录中，ROS 节点通过 `importlib` 在运行时加载，由 `~xxx_class` rosparam 指定。**更换 VLM 或规划器无需改动下游代码**，只需修改 launch 文件中的 class 参数。

## 当前进度

| 阶段 | 状态 | 关键产出 |
|------|:----:|----------|
| 环境搭建 + 基础飞控 | ✅ 完成 | PX4 SITL 起飞/悬停/降落闭环 |
| VLM 检测 + 3D 定位 | ✅ 完成 | Qwen-VL grounding → TF → map 坐标 |
| EGO-Planner 集成 | ✅ 完成 | 端到端：指令→检测→规划→飞行 |
| Bug 修复 + 精度提升 | ✅ 完成 | TF 时间戳修正、bbox 归一化、深度融合优化 |
| 状态控制 + 持续搜索 | ✅ 完成 | 偏航扫描 + 弓字形搜索，接近中持续 VLM 修正 |
| Prompt 对比实验 | 🔜 下一步 | "直接返回 bbox" vs "返回像素坐标" 效果对比 |

## 相关项目

- EGO-Planner: [ZJU-FAST-Lab/ego-planner](https://github.com/ZJU-FAST-Lab/ego-planner)
- PX4-Autopilot: [PX4/PX4-Autopilot](https://github.com/PX4/PX4-Autopilot)

## 许可证

本项目仅供学术研究使用。
