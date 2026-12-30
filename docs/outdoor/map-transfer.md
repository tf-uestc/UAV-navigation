# 从 MID-360 原始回波到 EGO 栅格，现有证据与接线缺口

**结论**　两个来源可以离线共用射线遍历、三态累积、窗口移动和膨胀。AirSim 飞行中的 EGO 入口仍要求一包点云配一个雷达位姿，无法表示运动扫描的逐束原点。直接把 MID-360 点云改名送入该入口会丢失观测几何。当前没有实机地图回执、规划就绪或控制授权的验证。

按 `72d912b` 源码定位。飞行入口、AirSim 适配和 EGO 补丁与主线 `492a7cf` 对应文件一致。以下补丁行号均指仓库中的补丁文本。复核只用源码、单元测试和合成消息，未读取飞行数据或实机录包。输入格式和离线操作见[回放说明](map-replay.md)。

## 两条实际调用路径

| 环节 | AirSim 室外飞行 | MID-360 只读回放 |
| --- | --- | --- |
| 入口 | [flight.py 210–215](../../tools/outdoor/flight.py#L210-L215) 选择 PX4 SITL、EGO、LiDAR 和室外分支。[motion.py 307–316](../../adapters/airsim/motion.py#L307-L316) 启动雷达读取和地图预热，室外不启用深度建图线程。 | [map_replay.py 57–99](../../tools/outdoor/map_replay.py#L57-L99) 先核本地清单、整批摘要、包数及标定，再按原序构造 `SensorReader`。无 ROS 订阅。[单包预处理 24–60](../../tools/outdoor/map_series.py#L24-L60) 只提前准备一包，提交仍按原序。 |
| 数据交接 | [lidar_bridge.py 127–151](../../adapters/airsim/lidar_bridge.py#L127-L151) 同戳发布一个 `PoseStamped` 和一份小端 XYZ32 `PointCloud2`。[outdoor-grid.patch 406–454](../../external/ego-planner/outdoor-grid.patch#L406-L454) 要求帧名、字段、布局、姿态与时标匹配，每束共用 `start`。 | [ROS 适配 42–69](../../adapters/ros/map_replay.py#L42-L69) 按 `timebase + offset_time` 生成每束的原点、位移和原始量程。[原子提交 186–218](../../navigation_core/outdoor/map_replay.py#L186-L218) 核对每个端点、时间、原点和量程，任一不符拒整包。 |
| 栅格核 | [原生回调 436–483](../../external/ego-planner/outdoor-grid.patch#L436-L483) 在规划节点内构造下一窗口，整包通过时限后交换地图并发送融合回执。 | [编译器 15–53](../../tools/outdoor/map_window.py#L15-L53) 核对冻结的 `Window` 头文件及加上 `copyWitness` 后的 SHA256。[本地 C++ 进程 35–68](../../tools/outdoor/map_window.cpp#L35-L68) 每束传入独立起点，一包只执行一次 `finish`，返回完整窗口。 |
| 使用方 | [ego.py 265–333](../../adapters/airsim/ego.py#L265-L333) 与 [rolling.py 285–294](../../adapters/airsim/rolling.py#L285-L294) 检查回执、会话、实时状态及配置。 | [离线摘要 45–54](../../tools/outdoor/map_replay.py#L45-L54) 提供逐束和全窗口摘要、计数及历史时标。无飞行状态、规划请求或地图发布。 |

[初始化 266–283](../../external/ego-planner/outdoor-grid.patch#L266-L283) 要求启用同步的 AirSim 雷达、关闭独立点云、使用 `map` 帧和带时戳的姿态。[订阅与回执 118–124](../../external/ego-planner/lidar-fusion.patch#L118-L124) 固定为 `/airsim/lidar/points`、`/airsim/lidar/pose` 与 `/airsim/lidar/fused`。[室外增量 377–390](../../external/ego-planner/outdoor-grid.patch#L377-L390) 设置 `lidar_model = 2`，关闭原周期占据更新器。这里没有接收逐束时间与原点的通道。

## 坐标、外参与传感器约束

**仿真来源。** [outdoor.py 8–33](../../adapters/airsim/outdoor.py#L8-L33) 配置重复旋转扫描，40 通道、10 转/秒、请求 20 万点/秒，量程 70 m，垂直范围 −52° 至 +7°。实际点数取收到的消息。安装轴与机体平行，位置只有高度项。FLU 高度 `mount_z` 与 AirSim FRD 的 Z 反号，未指定时 FLU 为 −0.08 m。须按该次启动配置和传感器设置核实高度，不能把某一实验配置当成通用标定。

[FRD 转 FLU 45–61](../../adapters/airsim/outdoor.py#L45-L61) 去掉小于 0.15 m 的回波，拒绝非有限、超过 70.05 m 或转换后超出 −53° 至 +8° 的包。飞行入口接收 8 至 65,536 点，C++ 另核[局部量程与仰角 131–138](../../external/ego-planner/outdoor-grid.patch#L131-L138)。这些约束限定了模拟器的采样方式，无法复现实机扫描顺序或逐点运动。

**对齐飞行栅格。** [初始配准 166–188](../../adapters/airsim/geometry.py#L166-L188) 验证 SITL 起始航向残差不超过 3°，对任务 ENU 仅做平移。[地图重置 271–293](../../adapters/airsim/ego.py#L271-L293) 又定义 `center = start − (0, 0, 1.45)`。此处 `start` 来自本地估计，`center` 与地图最小角、任务世界原点是三个不同的量。[里程计中继 193–215](../../adapters/airsim/ego.py#L193-L215) 对 `map → base_link` 的位置也减去这个中心。

- [飞行桥 14–21](../../adapters/airsim/lidar_bridge.py#L14-L21) 使用 `o = body − center + R[:,2] × mount_z`。[AirSim 离线桥 21–44](../../adapters/airsim/map_replay.py#L21-L44) 使用 `o = body + R[:,2] × mount_z`。要比较同一会话，先复制扫描并把副本的 `body` 转为 `body − center`，保持局部点云、姿态和时间不变。若输入已经在规划器局部系，不得再次减去中心。中心变更须重建回放会话及空窗口。
- 按 [基础参数 14–17](../../ws/src/uav_vln_bringup/config/ego_planner_params.yaml#L14-L17) 和 [室外覆盖 9–50](../../adapters/airsim/planner.launch#L9-L50)，分辨率 0.1 m。E0 全图最小角 `(−20,−20,−4)` m，形状 `(400,400,80)`。E1/E2 为 `(−56,−56,−4)` m 和 `(1120,1120,80)`。半窗口均为 `(8,8,4)` m，射线 7.5 m，虚拟顶面 z = 3.8 m。飞行配置膨胀 0.35 m，合成压测 0.4 m，均上取整为 4 格。核对部署时仍须保留原配置值。

**实机输入。** [SensorRig 20–67](../../adapters/ros/outdoor.py#L20-L67) 要求明确的帧名、刚体变换、姿态采样间隔及量程。若 P、C 分别为里程计父子帧，B 为机体，L 为雷达，E 为选定的局部 ENU，则每束应用

`T_E←L(t) = T_E←P · T_P←C(t) · inverse(T_B←C) · T_B←L`。

[插值 126–190](../../adapters/ros/outdoor.py#L126-L190) 在原里程计子帧上分别做平移插值与四元数球面插值，然后再施加安装杠杆臂。雷达原点取变换的平移，回波位移只乘旋转。即使机体仅原地转动，偏心雷达的原点也会移动。包末原点只负责[定位局部窗口 219–242](../../navigation_core/outdoor/map_replay.py#L219-L242)。每束起点均须在全图内缩 0.1 mm 的边界和当前窗口内。

[实机输入核验 16–85](../../adapters/ros/map_replay.py#L16-L85) 绑定设备号、允许标签与标定，检查点数、反射率、线号、坐标类型及量程。单包允许 1 至 65,536 点。任一束不合格就拒整包，不套用模拟器仰角和近距剔除，也未建立实机机身自遮挡模型。`SensorReader` 另有 [PointCloud2 解码 193–202](../../adapters/ros/outdoor.py#L193-L202)，当前文件入口只接受原始 Livox `CustomMsg`。缺少实测逐束时间、量程和原点的世界系点云无法补齐这些证据。

## 时钟、失联与授权

| 问题 | 飞行入口 | 只读回放 |
| --- | --- | --- |
| 测时 | [SimClock 133–190](../../adapters/airsim/clock_bridge.py#L133-L190) 用 AirSim 状态纳秒驱动 ROS 钟。[Reader 114–138](../../adapters/airsim/lidar.py#L114-L138) 取整帧一个时间，拒倒序、忽略重复，要求状态差 0 至 200 ms，状态 RPC 往返不超过 40 ms。按该时刻等候里程计最多 120 ms，[历史插值 129–163](../../adapters/airsim/geometry.py#L129-L163) 默认最大间隔 160 ms，不外推。 | [消息身份 42–85](../../adapters/ros/map_replay.py#L42-L85) 要求同步后的头戳、`timebase`、`start_ns` 一致，设备和可用的头序号匹配，末束偏移严格小于登记扫长。里程计须夹住全部回波。硬件钟与定位钟的映射误差依赖采集端独立验证。 |
| 处理期限 | [读取线程 178–206](../../adapters/airsim/lidar.py#L178-L206) 连续 1 s 未成功发包即报错。发布时年龄不超过 250 ms，C++ 收到时和融合提交前复核 0 至 350 ms。新包即使随后被拒也可能先撤去 `has_cloud_`，不发送成功回执。[入口 406–418](../../external/ego-planner/outdoor-grid.patch#L406-L418) 与[提交 456–483](../../external/ego-planner/outdoor-grid.patch#L456-L483) | [Packet 74–94](../../navigation_core/outdoor/map_replay.py#L74-L94) 检查录包的 `finish − start` 及 `arrival − start + finish_mono − arrival_mono` 均不超过 350 ms。登记完成时标不等同于未来在线 C++ 实际融合完成。拒包保留上次快照，不刷新任何有效期。 |
| 旧图和失联 | [inputFresh 21–28](../../external/ego-planner/outdoor-grid.patch#L21-L28) 联合检查 ROS 年龄、`ros::WallTime` 年龄及里程计、云可用标志。新旧包间隔按[当前处理时刻 457–460](../../external/ego-planner/outdoor-grid.patch#L457-L460) 计算，两个年龄都须小于 600 ms 才继承旧自由空间。 | [fresh_at 125–128](../../navigation_core/outdoor/map_replay.py#L125-L128) 按录包采集钟相对旧包起始、独立单调钟相对旧包登记完成复核同一上限。[跨包 186–203](../../navigation_core/outdoor/map_replay.py#L186-L203) 还要求序号、双钟递增及物理包间距。用 `latest` 读取历史快照不能证明当下新鲜。 |
| 授权 | [回执 33–74](../../adapters/airsim/lidar_bridge.py#L33-L74) 匹配本会话已发时标，当前地图至少 3 次确认且最后一次年龄小于 550 ms。启动给地图准备 15 s，要求 18 次融合、有效心跳、连接及守卫配置。会话错配或失联触发[撤权与制动 566–579](../../adapters/airsim/rolling.py#L566-L579)。 | 无在线 ACK、里程计活性、地图心跳、规划器或独立撤权机制。确认接收数据的 `confirmed=True` 只允许本地计算。历史回放通过不计为在线就绪。 |

## 哪些格子能够比较

1. **同一窗口算法。** [DDA 160–207](../../external/ego-planner/outdoor-grid.patch#L160-L207) 从实际激光原点沿有效射线遍历，只计正长度穿越，角点同时越界。近距拒收阈值用于筛回波，不会把每条合格射线的起点向前挪。无回波的扇区不清空。单束不越过其回波继续清空，裁剪在 7.5 m 的端点不制造占据墙。
2. **遮挡边界。** [累积 209–249](../../external/ego-planner/outdoor-grid.patch#L209-L249) 同包同格命中优先，命中记 4，后续每个穿越该格的独立无命中包最多减一次，4→3→2→1。不同射线不做跨束的最近深度筛选。某障碍后方若有其他束穿越或旧图证据，仍可能已知。持续新鲜时交叠窗口内未触及的旧格沿用原值，没有逐格衰减。掉线再融合时丢弃旧自由格，旧障碍仍需实测清空。
3. **观测与禁入分开。** [栅格查询 53–66](../../external/ego-planner/outdoor-grid.patch#L53-L66) 和[只读导出 98–125](../../external/ego-planner/outdoor-witness.patch#L98-L125) 对应低三位 0 未知、1 实测空、2 至 4 占据，位值 8 表示膨胀或顶面。仅全码 1 对应实测且未膨胀的空格。膨胀、顶面及当前机体都不生成可见性证据。
4. **数值边界有差异。** [飞行旋转 146–165](../../external/ego-planner/lidar-fusion.patch#L146-L165) 将姿态四元数归一化，[飞行截断 447–455](../../external/ego-planner/outdoor-grid.patch#L447-L455) 用旋转后模长。两个原始离线入口按[传感器局部量程 204–218](../../navigation_core/outdoor/map_replay.py#L204-L218) 决定命中与裁剪。恰在 7.5 m 的回波若旋转后模长向上舍入一个浮点单位，飞行入口可能判为截断，离线仍命中。仅有已登记的 float32 端点时，还会失去原始量程。不能由共享内核推出所有线上、线下输出逐位相同。
5. **守卫另计。** [轨迹验收 163–203](../../external/ego-planner/known-space-guard.patch#L163-L203) 检查图界、膨胀和未知空间。当前起始体积等例外只影响未知判断，不能覆盖已检查的占据。[滚动补丁 259–275](../../external/ego-planner/outdoor-rolling.patch#L259-L275) 对滚动模式以 0.01 s 采样并限制跟踪高度，E0 为 0.04 s。[仿真机体 26–38](../../ws/src/uav_vln_bringup/launch/planner_verified.launch#L26-L38) 使用 iris 的机体半尺寸与速度表达约定，迁移时需实测机身外形和速度坐标。回放没有执行这部分轨迹检查。
6. **见证范围有限。** [OGW 556–581](../../external/ego-planner/outdoor-witness.patch#L556-L581) 保存会话中单个激光位姿、计数、融合时标和规划器局部 z ∈ [0.90, 2.00] m 的窗口切片。与完整离线快照比较需匹配同一会话、同一采样戳及切片的全图索引，只能比较双方都有记录的格。单个姿态不能恢复运动中逐束的时刻和原点，也不能从孤立切片恢复此前的整图历史。

## 验证覆盖和下一步

| 已有合成证据 | 覆盖 | 仍缺的证据 |
| --- | --- | --- |
| [ROS 传感 100–226](../../tests/outdoor/test_ros_sensors.py#L100-L226)，[逐束对照 115–216](../../tests/outdoor/test_map_replay.py#L115-L216) | 坐标系、时钟、插值夹点、旋转与杠杆臂、双来源同帧、分组与向量登记一致、错误字段拒收 | 现场外参残差、设备时间同步误差、定位跳变或重定位、真实机身与回波质量 |
| [窗口 217–337](../../tests/outdoor/test_map_replay.py#L217-L337)，[冻结补丁 33–93](../../tests/outdoor/test_grid_patch.py#L33-L93) | 量程浮点边界、同包命中、跨包清空、移动窗口、增量还原和独立 C++ 编译测试。对 ROS 回调部分是源码断言 | 完整 ROS 节点对实际消息的队列、时钟、位姿转换和栅格回执逐包对照 |
| [时限及顺序 338–509](../../tests/outdoor/test_map_replay.py#L338-L509)，[回执 256–304](../../tests/continuous/test_lidar.py#L256-L304)，[滚动模拟 191–238](../../tests/outdoor/test_rolling.py#L191-L238) | 双钟过期、校准变更、失败中止、提前解码不提前提交、模拟回执与撤权 | 实际驱动丢包、复位、卡顿、过载下的完整时延和失联响应 |
| [OGW 65–246](../../tests/outdoor/test_witness.py#L65-L246)，[单包预处理记录](map-replay-series.json) | 日志关联、截尾检测、合成移动窗口、完整快照对照与单包耗时 | 实机逐束日志、对齐后的完整地图与规划器采样关联 |

本地 Windows 使用 g++、Python 3.8 和合成数据，以下 108 测全过，含可选 601 帧 OGW 测试。该压测产生 601 个完整栅格记录、零掉帧、零样条输入。没有验证实际规划授权。使用 PowerShell 在独立测试进程内运行。

```powershell
$env:OGW_BENCHMARK = "1"
python -B -m unittest -q tests.outdoor.test_map_replay tests.outdoor.test_grid_patch tests.outdoor.test_witness tests.outdoor.test_approach tests.outdoor.test_ros_sensors tests.outdoor.test_exposure tests.outdoor.test_exposure_replay tests.outdoor.test_contracts tests.outdoor.test_native_clock tests.outdoor.test_rolling tests.continuous.test_lidar.LidarDataTests tests.continuous.test_lidar.ReceiptTests
```

[现有实机入口 93–100](../../run.py#L93-L100) 只开放只读检查。[默认配置 2–10](../../configs/localization/real.yaml#L2-L10) 含里程计和相机话题，机体到 IMU 和相机的外参值为空，没有原始雷达话题及地图标定。[检查器 20–65](../../adapters/real/check.py#L20-L65) 对各话题取两次样本，不能替代完整录包。建议按以下次序核验，不需要下发指令。

1. **先取得可复核的录包。** 同一会话留存原始物理包序号、雷达 ID、原点所在帧、标签、线号、逐束偏移、同步后的头戳、夹住所有束的里程计、时钟映射与双钟接收和登记完成时标。另存实测外参、定位子帧定义、局部 ENU 对齐、量程、扫长和完整几何。当前 `SensorRig` 还要求光学帧及安装矩阵，射线建图不读取图像或 D435i 深度。外参未知时不能用单位矩阵占位。
2. **做离线同源对照。** 先以原成组、向量、预处理三种入口核对逐包光束、时标和整图摘要。另用同一仿真会话的点云、位姿、中心、独立处理时标与历史重建可比切片，分开报告不匹配、记录缺失及量程边界。若没有离线入口所需的双钟证据，只能标注为几何核对，不能补造时间。若硬件包频率或分包方式不同，需独立校验三包清空对应的实际时间和覆盖，不能用若干单束替代三个物理包。
3. **若继续研发在线接收器，先隔离旁路。** 新入口须携带会话、标定、物理包身份、每束测时与起点、位移和原始量程，整包校验成功后一次提交。应实测完整解码、定位等待、排队、地图交换、双钟时效、失联撤权及逐束见证。保留既有 AirSim 入口及实验协议。当前离线单包预处理在 60 帧、每帧 16,384 束的合成序列中达到 9.883 包/秒，单包延迟均值 171.599 ms，最大 290.206 ms，60 帧均超过 100 ms。计时不含真实消息接收、定位等待和规划负载，尚不能认定可持续 10 Hz。
