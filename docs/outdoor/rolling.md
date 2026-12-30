# 室外 EGO 滚动执行

本入口只用于已由本项目启动的 AirSim、PX4 SITL、MAVROS 和 EGO 仿真。沿用原有起飞、航向校准、估计器注册、地图预热、独立碰撞记录和资源预算。飞行命令经同一条 AirSim 速度流发送。执行器不读取评测真值，不写模拟位姿，不调 MAVROS 控制服务。

## 选择和调用

在室外单机实验的 session 中设置 `motion="ego"`、`controller="px4_sitl"` 和 `rolling="E0"`、`"E1"` 或 `"E2"`。缺省为 E0。启动器只在 E1/E2 时向 `adapters/airsim/planner.launch` 传入同名的 `rolling` 参数。地图和雷达参数由实验启动器另行设置。保持原高层导航、室内配置和 2.4 m 分段函数不变。室外试验在完成预热并开启独立记录后显式调用下例入口。

```python
x, y, z, yaw = flight.pose()
route = [[x + 8*math.cos(yaw), y + 8*math.sin(yaw), z]]
generation = flight.follow_route(route, generation=1)
```

输入为世界 ENU 三维顶点，单位米。上例仅展示调用形式，路线须经独立实验方确定。按 `Registration.local` 转成 MAVROS 估计器 ENU 后，再减掉固定的 `map_reset.local_origin`。三个坐标轴、目标、里程计、地图射线和样条采用同一变换。返回值为完成时的路线代次。局部不可达或安全拒绝抛出 `NoPlan`，通信故障、碰撞及预算终止按原异常向上传播。任务失败时不得用未完成的末点计算成功。

| 方案 | 发给规划器的目标 | 飞行中行为 |
| --- | --- | --- |
| E0 | 原 `fly_route` 和 `stage`，每次至多 2.4 m | 原 `Planner.follow` 和停稳检查，附加同口径的样条与命令记录 |
| E1 | 一段直线共用一个远目标，保留每个顶点的到访检查 | EGO 在原 `REPLAN_TRAJ` 状态调用 `planFromCurrentTraj`，优先从前一条轨迹初始化，通常每前进 0.85 m 重算，拐点停稳转向 |
| E2 | 与 E1 同一坐标契约，允许飞行中切换目标代次 | 按实测速率把重规划位移调到 0.55 至 1.20 m。EGO 用前一条轨迹的位姿导数作为新多项式边界，在 rebound 和 refine 之前约束三次样条。转向按最高 0.9 rad/s 更新，超过 105° 的折返先停稳转向 |

E1/E2 只合并顺序向前且离共同直线至多 5 cm 的顶点。合并后对每个中间点逐一检查实测 25 cm 到访半径，漏过即失败。远端目标只供全局引导，不能直接生成飞行速度。EGO 局部前视为 2.8 m，每次重规划重新检查整条局部样条，实际选点受全局轨迹离散步长影响。每个本地目标都由 EGO 自己选择。非终端片段不得滑行至末端。转弯、改目标和异常恢复都撤销已有授权，随后只跟踪新网关确认的样条。

## 安装与核验

在 EGO 固定版本上依次应用八个[已有补丁](../../external/ego-planner/README.md)，最后应用 [outdoor-rolling.patch](../../external/ego-planner/outdoor-rolling.patch)。该补丁只修改 `plan_manage` 的四个文件，沿用已有 ROS 消息。专用地图补丁与它独立，地图由主实验工作树安装。在 EGO 源码根目录执行以下命令，其中 `UAV_ROOT` 是业务仓库绝对路径。

```bash
git apply --check "$UAV_ROOT/external/ego-planner/outdoor-rolling.patch"
git apply "$UAV_ROOT/external/ego-planner/outdoor-rolling.patch"
source /opt/ros/noetic/setup.bash
catkin_make install -j4 -l5 -DPYTHON_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

随后按项目原流程重建和加载业务工作区。E1/E2 校验 C++ 回写的 `fsm/rolling_session` 与当前规划器会话一致，检查速度、加速度、前视、体素分辨率和地图卷。未重建、误用 E0、旧会话或关闭保护均拒绝进入跟踪。

- E0 原地图和短段标志保留。E1/E2 使用 112 × 112 × 8 m 的局部地图，分辨率 0.1 m。水平目标相对地图中心每轴至多 54 m，局部目标高度为 −0.75 至 3.5 m。起始点在局部高度 1.45 m，建议实验升降控制在 ±1.8 m。飞行期间不平移地图。
- 新样条检查全部轨迹，包括终点、膨胀占据和未知体素。保留原机体起点自遮挡范围，绝不豁免膨胀占据。执行中按 0.01 s 采样复查完整余段，检查当前机位占据，1.5 s 内遇障直接制动。更远的碰撞允许 EGO 尝试一次原生避障重规划，未获安全轨迹即制动。
- MAVROS 速度从 FLU 旋到地图 ENU。时间戳倒退、未来、重复、超过 0.25 s、非有限值、姿态错误或越界均不能覆盖最后有效机位。无有效停点时不发布伪造的应急样条。
- EGO 的速度及加速度参数均为 0.52，单位分别是 m/s 和 m/s²。保留原样条审计上限 0.95 m/s 和 1.2 m/s²、最大跟踪误差 0.55 m，指令限速 0.65 m/s。速度前馈只取当前有效样条上 0.48 s 后的值，位置反馈使用当前时刻。禁止在网关后调整节点时间或拼接未检查的插值轨迹。
- 同一目标的 E2 正常交接采用统一 ROS 时刻的连续位置、速度、加速度约束。若原生 EGO 因跟踪误差超过 20 cm 退回实测起点，单列 `measured_restart`，不计作 C² 交接。重规划消息过期、代次错误、交接跳变、样条耗尽或指令租期耗尽均不会回退重放旧轨迹。
- E2 只对可恢复故障在停稳、确认原规划会话和地图仍有效后，每个远目标最多重新请求一次。未知区拒绝先改变观测方位。碰撞、膨胀占据、显式急停、撤销、会话变更或真实遥测丢失均不允许自动续飞。
- E1/E2 同时检查网关和 C++ 的受保护地图心跳。C++ 心跳的单调接收年龄与 ROS 源时间年龄均须在 0 至 0.35 s 内。网关仍在发布消息时，规划线程长时间阻塞也会触发制动。晚到的可恢复状态不能覆盖先前的急停。

## 故障和改目标试验

注入仅限无评分 `smoke`。回调只能接收当前代次、模式、目标号、已接受的样条号、估计世界位置和速度、里程计戳、相对秒数及本轮监视器累计里程。回调返回 `None` 表示无事发生。示例用一次性闭包在运动中截断下一条滚动样条的交付。

```python
pending = [{"kind": "planner_timeout"}]

def inject(ctx):
    if pending and ctx["trajectory"] is not None and ctx["distance_m"] >= 0.6:
        return pending.pop()

generation = flight.follow_route(route, generation=1, inject=inject)
```

| kind | 注入边界 | 预期证据 |
| --- | --- | --- |
| `retarget` | 附带新的 ENU `route`。撤销原目标，新路线代次加一 | `rolling_retarget`、新目标号，旧样条不再发指令 |
| `cancel` | 走正常撤销通道并向网关发送 `through_goal_id` | 制动、撤销、无自动恢复 |
| `stale_map` | 丢弃执行器收到的地图就绪心跳，等待原新鲜度门限触发 | `rolling_drop`、`rolling_restore` 计数、制动 |
| `stale_odom` | 截断转发给 EGO 的里程计，保留 SITL 伺服与独立评测的真实遥测 | C++ 监视器失效状态或应急样条，制动 |
| `planner_timeout` | 丢弃真实候选样条，保留 C++ 求解与网关通知，等待交付超时 | 求解时间、消息丢弃、制动 |
| `planner_stall` | E1/E2 丢弃直达执行器的 C++ READY 心跳，保留网关就绪通知 | `planner_heartbeat_stale`、制动、无自动续飞 |
| `emergency_stop` | 在已取得的真实样条副本上置急停标志，送入同一个订阅回调 | 含急停标志的原始包、立即撤销、无自动恢复 |

`planner_timeout` 必须留出下一次局部重规划的距离。只触发注入但没有观察到对应失效，按 `injection_not_observed` 失败。一次性回调在 E2 恢复后应保持静默。注入模拟指定边界的失效，不声称物理传感器或远端进程已经停止。新的目标必须通过原地图、身份和样条检查。

## 原始证据

所有运动事件写入同一 `events.jsonl`。事件 `s` 采用日志相对单调时间。ROS 纳秒字段为 `ros_ns`、`start_ns`、`odom_ns` 和 `splice_ns`。独立的 `trajectory.jsonl` 记录仿真时间、真值轨迹、局部里程计与碰撞，评分方另行读取。严禁将两种时钟的纳秒直接相减。

| 事件 | 解释 |
| --- | --- |
| `rolling_request` | 路线代次、任务、网关、规划器会话、目标号、世界与局部目标 |
| `rolling_plan` | E1/E2 每次 C++ 局部求解的 `ms`、`attempt`、种子类型、原因和样条号。求解成功仍须通过完整安全检查 |
| `plan` | 首条样条的请求至接收耗时，包含网关和适配器开销，不能与 C++ 局部求解用时混算 |
| `raw_spline` | 原控制点 `xyz`、节点 `knots`、次数 `degree`、启动戳和急停标志。坐标为局部 EGO，转换顺序为加 `local_origin`、乘 `registered.transform`、加 `registered.translation` |
| `rolling_accept`、`rolling_handover` | 接收年龄、原时长、同一时刻处的位置、速度、加速度差和是否精确 C² |
| `rolling_reference` | 世界 ENU 实测状态、当前样条参考、跟踪误差和调度速度 |
| `velocity_command` | AirSim RPC 的实际速度、航向、是否保持、发送时刻 `sent_s` 及调用耗时 `rpc_s`。完成后记账，按 `sent_s` 还原发布顺序 |
| `rolling_brake`、`rolling_stopped`、`rolling_stop_unverified` | 制动请求、停稳确认或停稳无法验证。没有确认不得声称已停稳 |
| `rolling_vertex`、`rolling_complete` | 中间到访和终端完成。E0 保留原 `settled_leg` 记录 |

## 离线回归

在业务仓库运行 `python -B -m unittest discover -s tests/outdoor -p "test_roll*.py" -v`。可将 `UAV_ROLLING_PATCH_BASE` 指向应用完原八补丁的干净树，追加 `git apply --check`。本地反例用 C++14 编译实际里程计准入和停车保护片段，ROS/Eigen 类型为替身。Python 测试回放合成样条和预置里程计序列，只检查协议、保护与记账行为。是否连续巡航、真实制动时间、终点误差和碰撞均须用独立 AirSim + PX4 SITL 闭环记录验收。

### E2 末段速度限制的开发复验

在开发批次 D50 的未知区航次中，飞机在距目标约 0.18 m 处仍以约 0.516 m/s 接近。原控制器按规定制动，稳定后超出 0.25 m 内部到达半径。保留这次失败，随后的修改只作用于 E2 的末个目标，整段请求距离至少 1 m，已通过中间顶点，未注入故障，且当前获准样条确实以该目标为终点。只对仍朝向目标的实测和指令速度进行比例限幅，航向沿用原命令。终点偏差上限 0.03 m、跟踪误差上限 0.16 m、剩余授权时长大于 0.75 s。授权、剩余时间、急停、进入制动区及停稳判据保持原样。

令 d 为离 0.18 m 制动区的剩余距离，最小为零。提前用半个规划加速度 a=0.26 m/s² 和前视时长 t=0.48 s 计算速度上限 sqrt((u+at)²+2ad)−at，u=0.19 m/s。公式中滞后项只计算快于入口速度的部分。这是减速指令的上限，不能保证飞控无滞后。原指令较慢时保持原向量。仅在发生限幅时于原 rolling_reference 附带 approach_cap，保留原向量、乘数、目标、两种接近速度、剩余时间、样条末点偏差和单调时钟。记录仍含 ROS 时钟、里程计时间、代次和获准样条编号。

原指令最高 0.65 m/s，因此公式在距终点最远约 1.144 m 时可能开始起作用。实际起点随原指令变化，1 m 仅为整段请求长度的准入条件。先用原命令和里程计做回放，再重飞 D 的六类及 D2 全部七条。回放不会推算后续位置，不能据此修改航次结果。要求检查限幅后的实际跟踪误差、时效、速度突变、到达和制动情况。留出评测前固定最终版本。
