# 从观测到动作

## A4 可选探索与评测边界

在 `feat/adaptive-navigation`，`run.py` 解析平台和实验编号。原策略 A–G 继续由原入口驱动。AirSim 的 B0 直接执行 A，其他 B 编号通过 [离散适配器](../../adapters/airsim/adaptive.py) 复用原始观测、候选、模型与调用预算。每个回合独立创建 [Adaptive](../../navigation_core/exploration/adaptive.py)。核心接收运动预演函数、当前地图与过去的观测，不依赖仿真客户端。

1. 平台负责位姿、同步图像、原始站点与当前模型输出。拒选处理只接受有记录的两次解码或校验失败，不扩充目标记录。
2. [scoring](../../navigation_core/exploration/scoring.py) 对量化动作或连续路径检查障碍、已知区与净距，再排序。[TargetBelief](../../navigation_core/memory/target_belief.py) 只更新当前可用的实测目标。平台负责执行动作、保存日志，原评价器独立读取目标真值。
3. Gazebo 的 [rooms](../../adapters/gazebo/rooms.py) 只在连续探索环节调用共享模块，EGO、终点核验和独立判分仍归原平台。B9 和离散补拍不在该路径运行。
4. [独立状态评测](../../benchmarks/replay/evaluator.py) 每次从原历史重建。另用 [严格前缀](../../benchmarks/replay/prefix.py) 运行实际离散适配器，首次分歧停止。聚合统计位于 `tools/experiments/adaptive`，无法向在线策略回写得分。

[数据契约与公式](../adaptive/design.md) · [按平台复现](../adaptive/reproduce.md) · [测试和研究证据](../adaptive/report.md)

## 基线架构

在 `feat/uav-on-pano90` 中，[通用调度器](../uav-on/pano90/scheduler.md)位于批次和单轮之间。每次尝试创建独立导航进程，UE 可复用。单轮仍通过相同接口向策略提供带曝光位姿的观测。[后视补拍](../uav-on/pano90/observation.md)只改变 AirSim 采集协议。Gazebo 定位选择和实机预留接口保持独立。

这次重构以 [feat/uav-on 的 d57412f](https://github.com/tf-uestc/UAV-navigation/commit/d57412fd98a5d309d452419e02479f9e1bf1106e) 为起点。面向用户的第一步是[运行教程](usage.md)。维护者还可以查看[全部受版本控制的文件](tree.txt)和[回归记录](validation.md)。

## 分层与调用

```mermaid
flowchart TD
    User[run.py] --> Config[configs 三份 YAML]
    User --> GL[Gazebo 冷启动与场景安装]
    User --> UB[UAV-ON 数据集与批次]
    GL --> GS[Gazebo 传感器与任务执行]
    UB -->|起点、公开描述| AS[AirSim 相机与动作适配]
    GS -->|水平八帧 RGB-D| O[Observation / Frame / PoseENU]
    AS -->|四相机、旋转八帧或左转补拍五帧| O
    O --> X[探索、候选点与语义记忆]
    X --> V[选点、识别与 A 至 G 复核]
    V --> R[接收、格式修复与校验]
    R --> P[深度支持、三维投影与身份判定]
    P -->|新地标| X
    P --> M[导航意图与停止判据]
    M --> GS
    M --> AS
    GS -->|完成后取证| GE[Gazebo 独立评分]
    AS -->|终止轨迹| UE[UAV-ON 评分与可视化]
    UB -.目标真值只交给评分器.-> UE
```

两个平台共享视觉复核策略、接收规则和几何算法。仓库使用原有的单次选点与终端检测，房间任务采用连续探索和飞控确认，UAV-ON 使用离散动作与两次目标一致性判断。它们的动作代价、到达条件和任务分布有差异。跨平台比较时，分别报告平台、观测方式和预算。

## 模块迁移

表中旧文件均相对于 `tools/phase2/`。仍可运行旧脚本，兼容入口转入同一实现。只有原有实验调度、归档与底层工程继续留在原处。

| 旧位置 | 当前实现 | 职责 |
|---|---|---|
| `navigation_core.py` | `navigation_core/geometry/projection.py`、`exploration/grid.py`、`exploration/search.py` | 反投影、地图、重访与分支选择 |
| `frontiers.py`、`room_routes.py` | `navigation_core/exploration/{frontiers,routes,branches}.py` | 可通行空间、候选点与已知路由 |
| `room_policy.py` | `navigation_core/perception/proposal.py`、`memory/semantic.py`、`geometry/projection.py`、`storage.py` | 选点、地标合并、目标投影、原子写入 |
| `room_reference.py`、`receiver.py` | `navigation_core/perception/verifier.py`、`receiver/__init__.py` | 独立复核、颜色与关系证据、接收校验 |
| `rank_views.py`、`landmarks.py`、`room_task.py` | `navigation_core/perception/{ranking,landmarks,instruction,vlm}.py` | 仓库排序、地标、任务与模型传输 |
| `visual_policy.py` | `navigation_core/policies/{verification,context}.py` | 复拍生命周期、状态、提示、局部图和方向图 |
| `flight_trial.py`、`room_trial.py` | `adapters/gazebo/{warehouse,rooms,sensors}.py` | ROS、时间同步、TF、悬停、转向、飞控、降落 |
| `experiment.py`、`*_world.py`、`scene_specs.py` | `adapters/gazebo/launch.py` 和场景生成模块 | 单次启动、场景参数和 SDF 生成 |
| `room_grade.py`、`backpack_grade.py` | `benchmarks/gazebo/` | 终端证据、像素归属、轨迹和接触评分 |
| `uavon/sim.py` | `adapters/airsim/sim.py` | UE 相机、坐标、复位起飞、RPC 与离散执行 |
| `uavon/runner.py` | `navigation_core/exploration/approach.py`、`benchmarks/uav_on/runner.py` | 接近目标、循环、调用预算、批处理和续跑 |
| `uavon/data.py`、`metrics.py`、`compare.py`、`uav_on.py` | `benchmarks/uav_on/{dataset,evaluator,compare,cli}.py` | 下载校验、评分、配对比较、旧 CLI |
| 原有实验脚本与报告 | `tools/experiments/cabinlake/`、`benchmarks/uav_on/visualize.py`、`tools/regression/` | 原批次保留，新增离线轨迹报告和回放 |

独立 catkin 工程仍包含 `ws/src/uav_vln_bringup/scripts/navigation_core`。其纯 Python 控制、轨迹、任务契约供原 ROS 进程单独安装。源码目录通过包搜索路径兼容原导入名。旧摄像头契约单独放在该目录的 `grounding.py`，规避与新 `perception/` 包同名。旧的 `tools/phase2/navigation_core.py` 负责兼容脚本搜索路径。修改时应编辑右列文件。

## 数据合同

1. `Task` 仅允许指令。UAV-ON 的 `instruction` 只读类别、尺寸和描述，起点交给适配器。目标位置、实例标识、最短路、标注答案和成功标志不进入模型内容。`cabinlake20` 的历史筛样使用过标注，该信息不参与运行时决策。
2. `Camera.survey` 在指定目录保存 `views.json`、`viewN.jpg` 和 `viewN.npz`。`Observation` 持有深度分辨率上的 3×3 内参、时间戳、相机位姿和深度约定。世界为东、北、上，长度单位米，偏航角用弧度。光学轴向右、下、前。保留原记录格式，重拍时间戳须严格更新。
3. Gazebo 用 TF 和水平偏航，还原轴向深度。AirSim 从北、东、下转入 ENU，叠加机体、相机偏置和旋转。射线 `[(u-cx)/fx,(v-cy)/fy,1]` 先归一化再乘 DepthPerspective 距离，再经旋转和平移得到世界点。下视参与目标定位，不能单独清空水平通道。512×512 RGB 配 256×256 深度，深度按原客户端 100 米截断、8 位量化。饱和值不当作目标。
4. `frontiers.select_sites` 计算可达性、信息增益和路径代价。UAV-ON 以 5 倍尺度复用 201×201 地图，格宽 0.5 米。房间保留 0.1 米及地理围栏。记忆以观测到的标签和位置合并。房间搜索模式 `--mode A/B` 历史上控制是否使用旧地标，独立于 `--policy A…G`，统一入口固定使用原矩阵的房间模式 A。
5. `vlm.request/send/Reply` 管理主选点和复核的载荷与返回。旧专用任务解析、仓库排序、地标类别核验保留各自请求格式。`normalize_reply` 尝试移除代码围栏、剥离冗余文字及解开单元素数组。`validate_decoded` 校验必要字段、图号和框。首次格式错误将具体格式错误与原回复反馈一次，预算包含这次调用。解析成功仍须通过深度、外观和身份判据。
6. `Action` 表示访问位置、朝向、前进、升降或停止。Gazebo 将访问点提交给已有的分段飞控，另行处理任务所有权、停止确认、超时与着陆。AirSim 将路由量化至 5 米平移、2 米升降、15° 转向，接近距离 12 米且两次估计差不超过 3.25 米才发 STOP。到达阈值由评测器另行计算。起飞继续先等待复位落稳、清理落地接触、解锁起飞、确认 Flying、释放原点悬停，再设置起始位姿，推进 50 帧并核对碰撞、0.5 米位置与 3° 偏航误差。

## A 至 G 的可控区别

A 至 G 共用一份策略表。A 独立核验当前观测，B 至 G 首次判断后再采集一组新图，以后使用后续位置的新观测。后六组要求 `status` 和 `evidence`。固定任务描述始终保留。D、E 的模型生成内容用于下一次核验，不能改写原任务。

| 策略 | 给复核器增加的输入 | 模型输出和状态转移 |
|---|---|---|
| A | 当前图像、任务、候选目标 | 独立判断目标、参照物和关系，不执行首次主动复拍 |
| B | 首次复拍，后续各次独立 | 报告确认、存疑或撤回及证据，不引用上一轮判断 |
| C | B 的新帧机制，加上上次目标框、参照物、关系、证据和状态 | 允许新图推翻历史判断 |
| D | C 的状态并附上上一轮生成的具体检查问题 | 每轮须返回非空 `next_prompt`，下一轮注入并记录 `received_next_prompt` |
| E | C 的状态和上一轮预测地标 | 输出 `predicted_landmark`，有历史时另需 `prediction_review` |
| F | 完整图像加局部细节图 | 依据旧框三维投影挑选当前朝向最接近的画面，扩展裁切区域，最终仍用整图坐标 |
| G | 以首帧方向为基准的地标关系图 | 从当前地标及过去目标、参照物投影构造相对方位、距离及边，不读取场景模型坐标 |

比较 A 与 D 时，首轮复拍、历史和动态提问同时改变。要单独判断动态提问的价值，应在相同观测和预算下比较 C 与 D，并同时报告调用量和耗时。

## 扩展路径

- **新 Gazebo 场景**。在 `adapters/gazebo` 新增几何与 SDF 生成器，在 `configs/gazebo.yaml` 声明说明、条件、步数，在 `scene_specs.py`、`tools/phase2/install_scene.py` 和 `run_flight.sh` 登记。补独立判分和左右镜像的可见性测试。动态事件只在观察屏障后由场景监视器执行。
- **新策略**。同时更新 `policies.yaml`、策略注册校验、`context.py`、`verification.py`、复核请求 schema 和接收器校验。增加首轮、有历史、坏回复、跨平台对照和请求预算测试，旧矩阵保持原七组。仅改 YAML 名称不会产生新行为。
- **新仿真平台**。实现 `Camera` 和所需的 `Motion`，明确米、弧度、时钟、相机外参、量程、碰撞和终止规则。先对录制的输入做几何及动作契约测试，再接入 `run.py`。不要在策略中判断平台或目标名称。
- **新 Benchmark**。在 `benchmarks/` 新建数据读取、公开任务视图、评分、批次和报告。给定相同公开输入，更换隐藏目标时，动作和请求须不变。用官方脚本核对分母、停止、碰撞、空轨迹及舍入规则。
- **实机**。`adapters/real/RealVehicle` 仅为抽象类。还需确定定位方案，测量定位漂移、失效和恢复行为，标定内外参并同步时间，验证控制权、限速、围栏、避障、链路中断、人工接管、返航与安全降落。按日志回放、软件在环、硬件在环和受控场地分阶段验收。当前 CLI 不提供实飞开关。
