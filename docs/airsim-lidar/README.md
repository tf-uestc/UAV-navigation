# AirSim 连续导航的可选三维激光雷达

## 怎样选择

在原来的 AirSim EGO 命令上加 `--lidar` 即可启用。去掉它就用前向深度相机。默认关闭，不需要修改代码或配置文件。两个模式请使用不同的 `--out` 目录。

| 配置 | EGO 局部地图 | 上层观察与定位 |
|---|---|---|
| `--motion ego` | 独立前向深度相机 `ego_depth` | 沿用原有四路任务相机、PX4 SITL 和 MAVROS |
| `--motion ego --lidar` | 同一深度相机加 `ego_lidar` | 保持相同，点云只用于局部建图 |

在仓库根目录可以先预览配置。以下命令不启动仿真或调用模型。

```bash
python -B run.py --platform airsim --scene CabinLake --episode 0 --motion ego --stage stationary --dry-run
python -B run.py --platform airsim --scene CabinLake --episode 0 --motion ego --stage stationary --lidar --dry-run
```

- 单回合的 `stationary`、`smoke`、`mission` 都支持。连续三路调度 `tools.experiments.ego_support.dispatch` 和 `tools.experiments.continuous.full` 在父命令上加同一个开关，所有工作进程继承。旧版混合队列 `tools.experiments.continuous.queue` 仅对 EGO 组生效。
- 单回合和批次清单记录传感器参数。使用 `--resume` 时不能切换模式。旧版运行目录请在原始提交上恢复。新模式不改写已有数据。
- 该功能只对 AirSim + PX4 SITL + EGO 生效。离散控制、独立航点模式、Gazebo 和真机检查会拒绝该开关。定位仍由 PX4 估计器完成。

## 首次部署与检查

开启前需重新编译 EGO 和业务工作区。x86_64 Ubuntu 20.04 上的[部署脚本](../../tools/deployment/airsim/install.sh)会为新补丁集建立单独的 EGO 目录。先运行 `bash tools/deployment/airsim/install.sh --dry-run` 查看目标，确认环境后再以 `--execute` 安装，并加载该安装目录生成的 `environment.bash`。运行前确认缓存的标注在 `outside/UAV-ON-data`，场景配置模板在 `outside/UAV_ON`，也可以用 `--data` 和 `--upstream` 分别指定。

预览只能验证配置。首次运行先按文末命令做静态检查。若没有 `lidar_preflight`，先检查实际读回的传感器配置、扫描时间和里程计。若预检已经通过但没有 `lidar_ready`，检查是否加载了新编译的 EGO，确认深度在更新且 `/airsim/lidar/fused` 持续返回时间戳。

## 验证结论

本轮使用真实 AirSim 1.8.1 Python 客户端连接本机的合成 RPC 服务。Jetson 运行 ROS Noetic 和编译后的 EGO，另有一组接入未解锁的 PX4 SITL 和 MAVROS。下表的几何、图像和运动输入均由测试程序构造。没有运行 CabinLake 的 Unreal 渲染程序，没有实际飞行，没有调用 VLM。这里的放行指 EGO 生成了通过检查的轨迹。任务成功率和三路渲染吞吐量仍待实测。

| 相同或受控的输入 | 仅前向深度 | 前向深度加雷达 |
|---|---|---|
| 正前方空路 | 生成轨迹 | 生成轨迹 |
| 右侧有远距离回波，近处可通行 | 未观测，拒绝 | 生成轨迹 |
| 左侧 1.2 米处有墙 | 未观测，拒绝 | 已占据，拒绝 |
| 后方无回波 | 未观测，拒绝 | 仍未观测，拒绝 |

进一步检查了以下几种情况。

- 在墙前 24 厘米处指定终点，落在保留的膨胀区域内，规划请求被拒绝。模拟航向改变 90° 并重建局部地图后，墙、空路和未知扇区随坐标变换出现在正确方向。
- 一个传感器看到墙而另一个报告可通过时，墙仍阻止通行。缺少回波不会擦去雷达已观测的墙。后续收到足够多穿过旧障碍栅格的有效射线后，通路恢复。
- 冻结雷达扫描时间戳时，深度图持续更新也无法维持规划就绪。停止深度输入而保留雷达同样失去就绪。恢复深度后，联合建图重新生成了有效轨迹。

### 最终复测记录

| 六段合成运动路线 | 通过的轨迹数 | 未通过的请求 | 回到起点的误差 | 最高速度 |
|---|---:|---:|---:|---:|
| 仅深度 | 8 | 0 | 14.35 厘米 | 0.585 米/秒 |
| 深度加雷达 | 8 | 0 | 14.20 厘米 | 0.585 米/秒 |

两次闭环使用相同的合成运动模型和开阔环境。单次误差差异不足以推断哪种模式更好。另一组 PX4 联调只检查轨迹生成，不向飞控发送速度指令。

- PX4 SITL 联调使用 15,000 帧合成飞控传感器输入，收到 2,975 条 MAVROS 里程计数据。EGO 确认融合 325 帧雷达扫描，五次规划全部通过，最大轨迹方向误差 0.057°，无传感器超期或轮询超时告警。
- Windows 全量回归 538 项通过，无跳过。51 个 CabinLake 起点乘 3 个并发位置得到 153 对配置。默认配置摘要与原版一致，每对只新增雷达。11 个涉及起飞地形处理的场景起点另作 33 对检查。
- 24 个入口预览，以及 255 个任务模板在 3 路中开关各一次，共 1,530 条调度命令检查。这里仅解析参数，第二阶段赢家用 P1 代入做命令检查，没有运行 255 回合。
- 初次交叉核对发现，关闭线程时有一帧确认在事件日志写完后抵达。现在最多等 0.2 秒，并原子锁定终值。所有雷达用例在修复后重跑，逐项验证事件和汇总一致。纯深度两项沿用改动前同一轮对照，未走雷达代码。
- [机器可读回执](verification.json) 包含逐项数值、摘要和代码版本号。原始回波与历史任务图像没有提交到仓库。

## 输入、坐标和保护

使用 AirSim 的传感器局部坐标系 `SensorLocalFrame`，配置为 25 线、每秒 10 转、垂直 ±24°、水平 0 到 359.999°。第三阶段分支将每秒采样方向从原测试的 75,000 调为 37,500，两个雷达组使用相同配置，详见[实验协议](../ego-phase3/实验协议.md)。雷达在机体上方 8 厘米。传感器量程 100 米，EGO 沿用 4.5 米局部射线范围。采样方向数和真实回波数会因遮挡、扫描调度和场景而不同。配置字段见 [AirSim 官方 LiDAR 文档](https://microsoft.github.io/AirSim/lidar/)。水平角在模拟器中会按 360° 取模。[AirSim Unreal 雷达实现](https://github.com/microsoft/AirSim/blob/main/Unreal/Plugins/AirSim/Source/UnrealSensors/UnrealLidarSensor.cpp)

1. 解锁前读取实际设置，确认名称、坐标系、外参、通道和扫描参数，要求三帧不同时间的有效扫描。刚开始采集时，如果先取到的扫描早于最早的时钟样本，会丢弃并记录为 `lidar_unbracketed`。只读取 `time_stamp` 和 `point_cloud`，忽略模拟器返回的全局位姿和分割标签，不读任务目标真值。
2. 雷达读取使用独立的本机 RPC 连接。用扫描前后的仿真时钟样本把扫描时间换算到 MAVROS 的时间轴。按时间插值位置和四元数，将前右下转换到前左上，再使用机体姿态和安装偏移计算传感器在局部 ENU 地图中的位姿。不拿到达时间直接代替采样时间。
3. `/airsim/lidar/points` 发布局部 XYZ32 点云，`/airsim/lidar/pose` 发布同一时间戳的地图位姿。EGO 精确配对，在有有效深度融合的周期内更新地图。保持旧的独立点云回调关闭，避免它重置深度地图。
4. 只沿有效回波射线更新经过的体素。超出局部范围的远处回波在截断处不生成障碍。雷达命中立即计为占据，同帧命中优先。必须有三个不同扫描的清空证据才能撤销雷达占据，雷达不会修改深度占据的概率。两者合并后按既有 0.35 米参数膨胀。
5. 地图融合和膨胀完成后，EGO 在 `/airsim/lidar/fused` 返回原扫描时间戳。每次新地图需要至少三条匹配本次发布记录的回执，仍需原有的深度预热和里程计检查。适配器要求最后一帧融合数据在 0.55 秒内，C++ 侧也有 0.6 秒失效检查。丢失数据不会自动改成纯深度实验。

单回合可检查 `settings.json`、`manifest.json` 和 `events.jsonl`。打开雷达后，事件中应有 `lidar_preflight`、`lidar_ready`、`lidar_summary`。结尾的 `published` 统计发布扫描数，`fused` 统计已收到有效融合回执的扫描数，`points_fused` 是这些扫描的回波总数。启动预热和只取最新扫描均会导致两种计数不同。日志不保存整段点云。

## 复验

### Windows 离线检查

已缓存 UAV-ON 验证标注与上游配置模板时，在仓库根目录执行以下命令。回归日志目录须此前不存在。

```bash
python -B -m unittest discover -s tests/continuous -p test_lidar.py
python -B -m tools.experiments.airsim_lidar.profiles
python -B -m tools.experiments.ego_fix.regression ../airsim-lidar-results/logs/recheck
```

### 已有的机载测试

机载端需要独立 ROS 工作区、项目锁定版本的 AirSim Python 客户端及其 RPC 依赖。按 [EGO 补丁顺序](../../external/ego-planner/README.md) 编译并加载 EGO 和业务工作区。选择一个全新的输出目录 `OUT`，将 `SITL_BUILD` 指向固定 PX4 v1.14.0 的 `build/px4_sitl_default`。各命令串行执行，只使用回环地址。

```bash
python3 -m tools.experiments.airsim_lidar.bench "$OUT/depth"
python3 -m tools.experiments.airsim_lidar.bench "$OUT/fusion" --lidar
python3 -m tools.experiments.airsim_lidar.bench "$OUT/conflict" --lidar --case conflict
python3 -m tools.experiments.airsim_lidar.bench "$OUT/loop-depth" --case motion
python3 -m tools.experiments.airsim_lidar.bench "$OUT/loop-fusion" --case motion --lidar
python3 -m tools.experiments.ego_fix.heading "$SITL_BUILD" "$OUT/px4" dipole --integrated --lidar
```

### 后续渲染验证

需要空闲的 x86_64 Linux 仿真机及本地缓存的场景。使用包含 `lidar-fusion.patch` 的新版 EGO，重新编译整个 EGO 工作区和业务工作区。不要直接复用只含短轨迹修复的旧二进制。加载环境，设置 `UE_BIN`、`UE_USER`、`SITL_BUILD`、`OUT` 以及本地数据路径。先静态检查，再做无模型的闭环冒烟。第二条命令会在独立的模拟器内执行移动。

```bash
python run.py --platform airsim --scene CabinLake --episode 0 --motion ego --stage stationary \
  --lidar --ue-bin "$UE_BIN" --ue-user "$UE_USER" --sitl-build "$SITL_BUILD" --out "$OUT/static"
python -m tools.experiments.ego_fix.airsim_probe --execute --lidar \
  --ue-bin "$UE_BIN" --ue-user "$UE_USER" --sitl-build "$SITL_BUILD" --out "$OUT/loop"
```

检查 `probe-result.json` 的 `passed` 和融合统计。对照组移除 `--lidar` 并使用新目录。下一步可在相同起点、相同策略和预算下，优先比较未知区域拒绝率、有效轨迹比例、碰撞、耗时和传感器失效，再观察任务成功率与 SPL。
