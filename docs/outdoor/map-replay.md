# MID-360 与 AirSim 射线到三态图的离线复核

## 边界

`SensorReader.livox` 已按原始回波时间插值。原 `mapping.offer_scan` 可把整包 `Cloud` 组传给一个接收器。原仿真 [GridMap](grid.md) 入口仍限定同戳 AirSim 点云和单个位姿，直接接入运动中的 MID-360 会丢失每束原点。这里增加独立的**离线接收器**，两个来源共用同一个已冻结的 C++ 栅格窗口。现有补丁、测距、执行、仿真配置及实验判据均未改动。

代码不启动驱动或 ROS 节点，不读相机、目标和真值，不连接飞控，不发布地图、回执、路线或控制量。录包没有实测外参、逐点时间、同域定位和独立时钟证据时，不能声称已完成实机验证。以下仅用合成数据核验。

## 输入与更新

1. 按 [ROS 消息适配](ros.md) 提供经核实的 `SensorRig`、原始 `livox_ros_driver2/CustomMsg` 和覆盖全部回波的 `Odometry`。安装外参和 ENU 对齐取现场标定。每点时间为 `timebase + offset_time`。先在原里程计子帧插值位置和四元数，再应用安装杠杆臂。每个测时都保留雷达原点与对应回波。运动扫描不能使用整帧末束原点、相机位置或已变换的全局地图代替。
2. `adapters.ros.map_replay.offer_livox` 从原消息核实设备号、允许标签、原始点数、帧名、测时和量程。默认向量方式一次提交测时、原点和端点。用 `grouped=True` 可经原 `SensorReader.offer_scan` 将同一批物理数据按相同时间与原点分组，交给 `GroupedMapSink`。两种方式均按整包原子更新。AirSim 使用 `adapters.airsim.map_replay.offer_airsim`，接收原 `lidar.Reader` 产出的传感器局部 FLU 单帧、采样位姿与明确的实装高度。两端都须显式传入 `confirmed=True`。
3. 两端把双精度 ENU 位移和原始局部量程交给同一接收器。位移必须能逐点复现已登记的 float32 ENU 端点，旋转前后长度须匹配。裁剪与命中使用旋转前原始量程。这样即使旋转后模长有末位差，或 7.5 m 邻近回波舍入到同一个 float32 世界坐标，也不会改变命中判定。若只有既有 `Cloud`，可用 `grid.receiver(session, packet)` 传入已校验的单时或分组数据，此时精度限于所给端点，不具备原量程边界复核能力。
4. `Geometry` 中 `origin_enu` 为全图最小角，`shape` 为 x、y、z 格子数，物理全图长度按格数乘 `resolution_m` 计算。其余参数为半窗口 `half_extent_m`、`inflation_m`、`ceiling_z_m` 和 `max_ray_m`，均为米，射线不超过 7.5 m。参数须按实际地图填写。窗口以末束原点定位，所有束原点均须位于物理边界内缩 0.0001 m 后的全图及当前窗口内。任一束无效拒整包，禁止截掉部分原点后继续计票。
5. `tools/outdoor/map_window.py` 从 `external/ego-planner/outdoor-grid.patch` 仅提取 `outdoor_lidar.h`，按 LF 字节复核固定 SHA256，用本机 g++ C++14 在临时目录编译 `map_window.cpp`。单个会话由独立本地子进程通过管道处理数组。每包调用一次原 `Window.begin`，每束用自己的原点、位移、裁剪比例和命中标记调用原 `trace`，整包调用一次原 `finish`。沿用同包命中优先、同体素同包最多一次清空、移动窗口只保留交叠、原膨胀和天花板。进程故障后封闭该接收器，须从原始序列重放。
6. `Snapshot.cells` 是只读 x、y、z 数组。每格低三位与原窗口一致，0 未知、1 实测空、2 至 4 占据。位值 8 单独标记膨胀或天花板。**仅完整码 1 是观测到的未膨胀空格**。图外读 0，表面后方没有本束清空证据。输出不代表可飞区域或规划许可。

## 采样时限

- 物理包按采集端的 `sequence` 与 `start_ns` 双重排重。若消息头有序号必须匹配，否则须有独立记录的真实整包序号。设备换代、序号回绕、标定改变、时钟复位都须新建会话。用测得的最小包间隔 `min_interval_ns` 拒绝过密的切片。首末束不跨包重叠，末束相对包起始时长严格小于 `rig.max_scan_ns`。
- `Packet` 的 `start_ns` 是硬件起始纳秒，与同步后的消息头相等。`arrival_ns` 和 `finish_ns` 是采集端接收和该包登记完成的同域消息钟，`arrival_mono_ns` 和 `finish_mono_ns` 是对应的独立本机单调钟。两钟须有序。起始到登记完成的消息钟时龄，以及到达时已有时龄加单调钟处理耗时，均须在 0 至 350 ms 内。跨包单调钟或消息钟停止、倒退时拒绝。
- 上一包的原测时年龄与单调钟提交年龄都严格小于 600 ms 才继承自由空间。失联恢复后旧障碍仍按原规则清空。拒绝的包不会更新历史快照。用 `snapshot.fresh_at(now_ns, mono_ns)` 检查时间，`grid.latest` 只代表最近接受的历史快照。这些时限复核录包时钟，不把离线处理时间当作实机融合时间。

## 本地复核录包

在已取得的录包上导出原消息字段和独立计时旁证。这里不直读 ROS bag，不自动采集。只有 bag 写入时刻或缺少单调钟旁证时，不能补造时标。每个会话导出两个本地常规文件。

| 文件 | 要求 |
| --- | --- |
| `manifest.json` | JSON 对象，键为 `format`（值 `livox-grid-1`）、`clock_id`、`rig`（`SensorRig` 全字段）、`lidar_id`、`accepted_tags`、`min_interval_ns`、`geometry`（上述七字段）、`count`、`records_sha`（完整 JSONL 文件字节 SHA256）。 |
| `records.jsonl` | 原序每行一个完整物理包。键为 `clock_id`、`calibration_id`、`packet`、`odometry`、`message`。后两项分别是夹住所有回波的里程计消息对象列表和原始 CustomMsg 对象，保留嵌套字段、整型纳秒、所有原点对应的回波及原序。 |
| `packet` | 七个整数键 `sequence`、`start_ns`、`count`（原始点数）、`arrival_ns`、`arrival_mono_ns`、`finish_ns`、`finish_mono_ns`。 |

采集端先用 `livox_session(rig, clock_id, lidar_id, accepted_tags, min_interval_ns).calibration_id` 绑定标定与设备。封存后从独立记录取得清单 SHA256。检测到清单、包数、原始总摘要或某次物理包不一致即停止并报错，不跳过失败包。摘要本身不证明硬件校准质量与数据来源。

```text
python -B -m tools.outdoor.map_replay manifest.json records.jsonl --manifest-sha <独立清单摘要>
```

命令只打印 JSON，含总包数、源、文件和窗口头摘要、全序列摘要、末包时标与三态计数。全序列摘要覆盖每包逐束时间、原点、位移、量程摘要及全窗口字节摘要。输入文件不会被修改。需要检查具体格时可用相同内存入口。

```python
from adapters.ros.map_replay import livox_session, offer_livox
from adapters.ros.outdoor import SensorReader
from tools.outdoor.map_window import compiled_window, offline_grid

options = dict(lidar_id=device, accepted_tags=tags, min_interval_ns=period_lower_bound)
session = livox_session(rig, clock_id, **options)
with compiled_window() as exe, offline_grid(exe, geometry, session) as grid:
    for packet, odometry, message in recorded_packets:
        reader = SensorReader(rig, odometry, clock_id=clock_id, now_ns=packet.arrival_ns)
        snapshot = offer_livox(grid, reader, message, packet, confirmed=True, **options)
        code = snapshot.code(position_enu)
```

## 合成验证

```text
python -B -m unittest -q tests.outdoor.test_map_replay tests.outdoor.test_grid_patch tests.outdoor.test_witness
python -B -m tests.outdoor.benchmark_map_replay --points 16384 --frames 10
```

测试用独立的线段与长方体相交法逐格比对跨窗口序列，还核验逐束平移旋转、反向相交、同包去重、三包清空、量程边界、双钟失联、标定漂移、跨包及录包缺件。计时采用两台独立的本地 C++ 窗口进程，每轮交替先后，预热 1 包后计 10 包。两路输入同一份合成原始 CustomMsg，每包 16,384 个独立测时，静态地图尺寸 112×112×8 m、分辨率 0.1 m、半窗口 8×8×4 m、膨胀 0.4 m。比对逐束摘要、包与测时、完整体素字节、窗口位置和历史继承状态。所有时间为本机样本。

Python 耗时包括原消息字段解析、登记、校验与封装。C++ 耗时仅含原窗口的 `begin`、`trace` 与 `finish`。其余为双端管道、检查及整图编码拷贝。总计时从原消息和夹点里程计读者准备好开始，到完整快照返回结束，排除数据合成、C++ 编译和后验比较。分项中位数不保证相加等于总中位数。

[逐包基线记录](map-replay-baseline.json) 保留 ROS Python 常用的 float32 解码后 Python float 输入、原始纳秒统计及摘要。下表单位为 ms。首轮另以相同数值的 NumPy float32 标量试跑，分组和向量总中位分别为 1070.883 与 246.435 ms，向量最大 313.608 ms。两轮历史摘要均为 `f338df62ad444e974f11d9da788a6e6ea96218d145af32580c7d5f3d786c35af`。

| 交接方式 | 总中位 | 总最大 | Python 中位 | C++ 核中位 | 通信及拷贝中位 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 原成组 | 748.596 | 1457.034 | 691.675 | 35.989 | 25.333 |
| 向量 | 166.909 | 213.824 | 105.276 | 34.617 | 26.096 |

这两轮均未达到每包 100 ms 的 10 Hz 持续处理要求。用途限于离线审计。

## 一次登记与按需增量读取

向量入口把原始整型逐点时标和质量字段在转换前检查一次，复用原 `SensorReader._at` 与 `_rotate`，共用同一批位置和旋转计算原点与终点。单包光束摘要绑定逐点时刻、逐点原点、ENU 位移及原测量量程。原成组路径保持原始解码、登记和分组，可用于独立对照。输出端复用 `outdoor-witness.patch` 已有的只读 `copyWitness`，仅拼入头文件的这一处增量。原头和叠加后头文件分别核对固定 SHA256，`trace` 与 `finish` 完全不变。

```text
python -B -m tests.outdoor.benchmark_map_replay --points 16384 --frames 60 --check-baseline
```

[优化后的逐包记录](map-replay-optimized.json) 在每次提交后对照两进程的完整快照。还将前十个计时包的源、时间、逐束摘要、网格位置与全图摘要同先前基线逐项核对，首次预热帧也计入历史摘要。新旧序列前十帧一致。下表单位为 ms。

| 交接方式 | 总中位 | 总均值 | 总最大 | 超过 100 ms | Python 中位 | C++ 核中位 | 通信及拷贝中位 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 分组 | 926.983 | 986.388 | 2117.193 | 60/60 | 871.501 | 43.578 | 7.226 |
| 向量 | 109.579 | 118.706 | 290.123 | 40/60 | 58.047 | 43.717 | 7.465 |

优化后另有 10 帧短测，向量总中位 81.553 ms、最大 93.853 ms。长样本仍有明显耗时波动，无法确认稳定 10 Hz。硬件、环境负载和样本长度均影响结果。该接口仍限离线使用。

有同一会话的上次完整快照时，可按需取出变化的 z 列，避免下游逐个处理相同体素。额外计算独立于上表，不影响默认完整快照路径。

```python
from navigation_core.outdoor.map_delta import changed_rows

delta = changed_rows(previous, current)
row_ids, codes = delta.rows, delta.values
assert delta.reconstruct(previous) == current.data
```

先把旧窗口按绝对格坐标与新窗口求交，窗口外从未知开始，随后覆盖发生变化的整列。列编号为新窗口相对坐标 `x * shape[1] + y`，每行包含全部 z 格。旧自由空间失效清空同样要传递。两个窗口的会话、标定和几何都须相同。通过原图和目标图 SHA256 复核还原结果。若列均有变化，列编号会增加数据量，此时直接取完整快照更简洁。

## 可选的单包预处理

```text
python -B -m tools.outdoor.map_replay manifest.json records.jsonl --manifest-sha <独立清单摘要> --prepare-next
python -B -m tests.outdoor.benchmark_map_series
```

CLI 默认逐包串行。显式加 `--prepare-next` 后，本地 C++ 进程收到当前包的全部输入时，Python 可提前解码并配准下一包。预处理计算只保留独立数组，没有地图引用。任一时刻最多有一包等待提交。主线程须先读到当前完整快照，才能按原序提交下一包。遇到下一包损坏时，先返回当前包，随后在出错位置停止。停止迭代、取消或出错后不能在同一批处理器上跳过该位置续跑。输入仅限已封存的本地录包。新增两条只读入口均拒绝将布尔值或数字字符串隐式当作 XYZ 坐标。

[单包预处理实测记录](map-replay-series.json) 使用同一 60 帧合成序列。每 10 帧一批，串行与预处理交替先运行，两条路径各保留独立的整图历史。预生成消息和里程计读者、编译、首次预热、事后逐格对照及差量试验均在本轮计时之外。两路每帧全部体素、光束摘要、时标和计数均与前一轮 60 帧记录一致。

| 方式 | 每包摊销 ms | 吞吐 包/s | 单包均值 ms | 单包中位 ms | 单包最大 ms | 单包超过 100 ms |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 串行 | 147.705 | 6.770 | 147.622 | 141.538 | 301.014 | 58/60 |
| 单包预处理 | 101.185 | 9.883 | 171.599 | 168.331 | 290.206 | 60/60 |

每包摊销为六批墙钟总和除以包数。单包延迟从该包开始解码原始字段算到该包完整快照返回，含等候上一包完成的时间。逐包纳秒列依次是单包延迟、解码配准、提交前等待、提交侧 Python、原生进程交接总区间、其中 C++ 栅格核。交接总区间可能与下一包解码重叠，不能将各包延迟直接相加推算吞吐。这里的性能计时独立于录包的测量钟与单调钟准入。先前临时试跑曾得到串行 94.352 ms/包、预处理 64.254 ms/包和后者单包均值 107.620 ms。负载变化显著，保留正式逐包记录作为主要依据，不主张实时达标。

同轮额外验证了 60 个增量更新。列编号加码值的总字节量为全部网格字节的 50.28%，未计元数据。生成差量的中位耗时为 26.793 ms，含双图摘要，不含解码复核。所有还原字节与原图完全相同。
