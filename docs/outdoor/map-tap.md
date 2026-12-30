# MID-360 只读旁路建图

`tools.outdoor.map_tap` 是一条独立的 ROS1 输入诊断路径。读原始 Livox 扫描和测时姿态，在本地进程中生成三态窗口。入口没有规划器、飞行控制、发布者、服务调用或参数写入。既有 AirSim 规划节点不会读取该图。这里没有启动 ROS、连接设备或读取实测包，实机驱动、时间同步和 ROS 传输仍须在采集端单独验证。两条链的坐标和门控区别见[迁移评估](map-transfer.md)。

## 无设备自检与回放

从项目根目录运行，需要 Python 3.8 以上、NumPy 和本地 g++ C++14。两条命令都不导入 ROS。省略 `--output` 时只做四包合成自检。指定新目录会额外保留合成数据，生成完整封存摘要，并立即经[原离线入口](map-replay.md)重新核对每包光束和地图。目录已有时拒绝覆盖。

```text
python -B -m tools.outdoor.map_tap self-check --output map-synthetic
python -B -m tools.outdoor.map_tap replay map-synthetic --seal-sha <自检输出中独立保管的seal_sha>
```

`listen` 仅在明确选择该子命令后导入 `rospy`、`livox_ros_driver2.msg.CustomMsg` 和 `nav_msgs.msg.Odometry`，它与自检和回放不共享任何连接。以下是采集端完成现场检查后可用的调用形式。本次开发没有执行这些命令。

```text
python -B -m tools.outdoor.map_tap listen tap.json --config-sha <独立保存的配置SHA256> --packets 100
python -B -m tools.outdoor.map_tap listen tap.json --config-sha <独立保存的配置SHA256> --packets 100 --output tap-record --record
```

## 配置与来源

输入 `tap.json` 是 UTF-8 JSON 对象，无自动话题发现、填充标定或传感器默认值。`--config-sha` 绑定文件原字节。启动前应核对设备、定位源、时基、外参、姿态间隔及质量字段。摘要无法证明物理校准质量或发布者身份。

| 配置键 | 含义 |
| --- | --- |
| `format`、`clock_id` | 固定 `livox-tap-1` 和本次连续校时会话的唯一标识。重启、标定或定位参考系变化时必须新会话、空图。 |
| `lidar_topic`、`odom_topic`、`lidar_source`、`odom_source` | 两条绝对输入话题名和预期 ROS1 发布节点绝对名。要求每条只有一个非锁存发布者。 |
| `lidar_id`、`accepted_tags`、`min_interval_ns` | 实际设备编号、允许的完整标签字节数组、实测物理包起始间隔下限。均不从模拟器参数推断。 |
| `rig` | [SensorRig](../../adapters/ros/outdoor.py#L33-L67) 全部字段。帧名为 `odom_parent`、`odom_child`、`lidar_frame`、`optical_frame`。四个 4×4 米制刚体变换为 `enu_from_parent`、`body_from_child`、`body_from_lidar`、`body_from_optical`。量程为 `min_range_m`、`max_range_m`，纳秒上限为 `max_age_ns`、`max_pose_gap_ns`、`max_scan_ns`。`uint16_unit_m` 可为 null。沿用原标定结构，不订阅图像和深度。 |
| `geometry` | [Geometry](../../navigation_core/outdoor/map_replay.py#L31-L55) 的 `origin_enu`、`shape`、`resolution_m`、`half_extent_m`、`inflation_m`、`ceiling_z_m`、`max_ray_m`。原点为全图最小角，形状按 XYZ 格数，物理量均为米。局部窗口最多 4,194,304 格。 |
| `max_poses`、`max_wait_ns`、`clock_error_ns` | 姿态缓存 2 至 4096 条、单次回调等待出队及后侧姿态的合计上限（1 至 350,000,000 ns）、独立核实的时钟误差预算（正整数，小于 350,000,000 ns）。需确保缓存时长覆盖扫长、等待及抖动。误差预算计入准入。 |

## 流程及失败语义

1. `listen` 显式关闭 rosout 和 ROS 仿真钟初始化，同时拒绝 `/use_sim_time`。采集端须独立验证雷达、里程计和主机实时时钟的同步。源消息头戳为整型纳秒，须与 `timebase` 同域相等。主机系统钟与单调钟分别记录，二者从会话起始至今的增量差不得超过 `clock_error_ns`。这是漂移检查，无法代替传感器间的硬件同步证明。
2. 先接收姿态，缓存需覆盖至少 `min(max_scan_ns, 350 ms)` 再订阅扫描。启动等待限 10 s。收到的连续姿态必须同父子帧、非未来、相邻戳严格递增且间隔不超过 `max_pose_gap_ns`。两路各自的 `header.seq` 可从任意 uint32 开始，以后必须逐包加一。复位、回绕、丢包、重复、断连以及 ROS1 连接头对象变化都关闭会话。若驱动不维护包号或中间件每条消息复制连接头，入口会保守拒绝。相同名字节点的标识无法证明物理身份。
3. 在收到整包时先锁定原始时标，再等后侧姿态及空出的处理位置。最多一个原生提交、一个完成登记的待处理包、一个在同步回调中等待的输入。等待不得刷新时限。原始姿态和点字段在回调返回前独立拷贝。使用[逐束登记](../../adapters/ros/map_replay.py#L29-L85)和冻结的[独立窗口](../../navigation_core/outdoor/map_replay.py#L186-L256)，每次只提交一个完整物理包。保留每束安装偏移随姿态移动的真实原点和三维位移，用旋转前量程裁剪。遮挡面后的该束没有观测，图外未知，未知格的膨胀标志不生成空闲证据。
4. `origin`、`received`、`checked`、`paired`、`queued`、`submitted`、`finished` 均为 [系统钟纳秒，单调钟纳秒]，依次表示会话起点、进入扫描回调、取得锁后首次核验、完成姿态配对、登记入队、提交和完整图返回。原回放格式的 `packet.arrival` 对应配对就绪时间，以便回放时里程计已到齐。旁路另外用最初的 `received` 计时。取 `finished.sensor − timebase` 和 `received.sensor − timebase + finished.mono − received.mono` 两者较大值，再加时钟误差预算，必须不超过 350 ms。等姿态、排队和原生计算都在限内。上一图在提交和完成时均需满足 600 ms 的测时与单调钟约束。
5. 独立监测线程即使在没有回调时也检查连接和时效。读取 `MapTap.current()` 同样核验。错误一旦发生就封闭会话，任何未公开候选和私有内核都不再使用。`history` 仅可查阅最后一份历史快照。断流后不能保留旧自由空间续用，需排查原因并以新时钟会话和空图重新启动。没有重试、补帧或跳过坏包。

## 输出和复核

- 默认每个完整包向标准输出发一行 `historical_map` 本地 JSON，包含射线摘要、处理时刻、夹点范围、全局窗口下标及尺寸。程序接口中的 `Receipt.snapshot` 始终有完整只读体素。`snapshot.cells[x,y,z]` 的绝对索引为局部下标加 `lo`，中心为 `origin_enu + (绝对索引 + 0.5) × resolution_m`。低三位 0 未知，1 实测空，2 到 4 占据，位值 8 表示膨胀或顶面。只有全码 1 同时满足已观测和未膨胀。
- 加 `--output` 后写新目录，含输入配置的规范化副本、完整计数和摘要 `timing.jsonl`、含最后一次窗口的 `last.npz`。用 `numpy.load(path, allow_pickle=False)` 读取 `cells`、`lo`、`origin`、`resolution` 和 `sequence`。文件只是历史记录。
- 另加 `--record` 才会保留可回放的 `records.jsonl` 与 `manifest.json`。字段仅限本路径使用的传感器测量、夹点姿态和来源。`timing.jsonl` 的 `pose_updates` 补齐相邻扫描之间每个新姿态及接收双钟，检查同序同值与连续性。未使用的协方差、图像和速度不写入。原始导出占用磁盘和处理预算，不能将未开启留档的吞吐等同于全量录制速度。
- 完整结束后输出 `seal_sha` 和 `seal.json`。请独立保存摘要。`replay` 要求完整原始字段和外部摘要，先核输入、时标、姿态及文件绑定，再经旧的只读回放器重建整序列，校对每包逐束与地图历史摘要和末张体素。失败记录保留 `stopped.json` 或未封存的前缀，不能当作完整录包。摘要仅用于完整性核验，不作设备认证。

### 姿态到达与准入

只接受 `livox-tap-seal-2`。第一版缺少姿态准入时标，不能用来验证新版旁路。启用录制后，每条 `pose_updates` 按 [接收双钟，姿态字段，锁内准入双钟] 保存，从上一份完整快照到本次完成为一段，首段含已保留的预热姿态。相邻两包的姿态记录不能漏号。姿态进入前，前一姿态在新姿态取得锁的时刻也必须有效。接收到了尚未准入的更新，不能延长上一姿态的寿命。

`timing.pose_refs` 记录 `checked`、`paired`、`queued`、`submitted` 和 `finished` 观察到的最新姿态序号。复核按各时点当时已经准入的姿态重算有效期。第 k 包完成前，第 k+1 包可能已经配准并收到新姿态。只从第 k 包配对时可用的缓存前缀重建它的夹点，禁止用后来的姿态补齐过去的缺口。若存档需要的姿态在快照生成前已被有界缓存淘汰，本次录制停止。

## 负载实测和限制

以下为 `0f1052e` 的合成计时。新版增加了只读时序证据及复核，未将旧计时记录作为新版录包输入。

```text
python -B -m unittest -q tests.outdoor.test_map_tap
python -B -m tests.outdoor.benchmark_map_tap --mode pipe
python -B -m tests.outdoor.benchmark_map_tap --mode shared
python -B -m tests.outdoor.benchmark_map_tap --mode paired
```

[逐包计时](map-tap-times.json) 来自单机 Windows、Python 3.8、合成的原始 CustomMsg 字段和夹点姿态。每次 1 包预热加 60 包，每包 16,384 个独立测时，扫长约 80 ms，平移和偏航随包变化。地图 112×112×8 m，分辨率 0.1 m，半窗口 8×8×4 m，测试膨胀 0.4 m，最大射线 7.5 m。每张快照含 2,073,680 格。保留与[旧回放基线](map-replay-optimized.json)一致的参数，不能代表某次实装标定。

**正确性。** `comparison` 注入已登记时标，另用本机墙钟测量处理。`paired` 对同一组已配准的测时、原点、位移和量程，逐包交替先提交原管道或共享内存。两套独立窗口 60 对完整快照和测时相同。包括预热的全历史摘要为 `7149effa1df4f02a9477ca009a17ed93642625f27ba899e79a5846e616844e69`。固定时标的对照没有证明实时准入。

**耗时归因。** 原管道 `comparison` 的 60 包串行中位总计 155.185 ms。下表按阶段列出各自中位，不能直接相加。

| 姿态 | 原始字段检查及逐束配准 | Python 地图提交 | 进程交接与拷贝 | C++ 栅格核 | 完整摘要及计数 |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 0.308 ms | 58.631 ms | 14.338 ms | 7.651 ms | 46.418 ms | 27.129 ms |

通常只输出每包登记信息，完整体素继续在 API 中保留。全图计数与摘要在明确要求导出时才做。短期原型用同一冻结的 C++ 输入检查及窗口，以单页共享内存传递数据，双向核实事务号、长度和 Adler-32。60 对交错结果中，交接中位从原管道 7.944 ms 升到 11.467 ms，提交总中位从 70.688 ms 升到 74.274 ms。共享内存没有体现优势，原型仅在 `tests/outdoor`，正式入口没有该选项。

**10 Hz 压力。** 按真实单调钟每 100 ms 安排一个合成输入，一条生产线程依次触发两次姿态回调和扫描回调，另一线程串行提交。`full` 计入完整摘要，`paced` 使用常规摘要，二者均保留全部体素供事后复核。这里的截止发生在完整窗口返回时。统计不含消息合成、真实 ROS 解码与队列、文件写入、终端输出、硬件定位或规划器负载。

| 顺序与模式 | 已完成包数，含首次预热 | 单包平均延迟，首接收到摘要 | 超过 100 ms 的计时包 | 结果 |
| --- | ---: | ---: | ---: | --- |
| 原管道，完整摘要 | 9/61 | 190.072 ms | 8/8 | 输入时限保护 |
| 原管道，常规摘要 | 20/61 | 158.917 ms | 19/19 | 输入时限保护 |
| 测试原型，完整摘要 | 61/61 | 139.724 ms | 58/60 | 全部与基线一致 |
| 测试原型，常规摘要 | 61/61 | 124.486 ms | 49/60 | 全部与基线一致 |

两次完整运行含排空的吞吐分别为 9.869 和 9.937 包/秒。不同轮负载可明显改变结果。`paired.runs` 中以管道、原型、原型、管道顺序复测常规摘要，分别完成 48、2、2、2 包后触发时限保护。`prior_trials` 保留早期不等待待处理包出队的回调试验及其队列溢出。所有完成前缀均按包核对，并未补发失败包。上述归档中的旧时限错误消息只区分时限与队列，现入口另记阶段和年龄。

**本机没有证据证明生产入口可持续 10 Hz。** 通过的两组仅为测试进程中的有限合成负载。控制状态、真实定位、驱动同步、热机负载和失效边界须另行审查。没有通过调大准入时限、抽点、截断窗口或静默丢包提高吞吐。
