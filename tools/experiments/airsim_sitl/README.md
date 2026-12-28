# AirSim 与 EGO、PX4 SITL 的机载端接口验证

本页记录第一阶段探针。后续开发见[连续导航报告](../../../docs/airsim-px4-ego/README.md)。使用实例 0 的遥测复验和新运动入口见复现说明。原始静态探针仍独立可用。

本目录独立于 A4、B9 和固定动作评测。当前阶段验证传感器、仿真通信和规划输入。程序没有飞行执行器，不连接串口或实体飞控，不包含解锁、起飞、外部控制设定点或电机输出操作。适用于独立的仿真环境。

## Jetson 上已验证的流程

在已有 ROS Noetic、带本项目补丁的 EGO、项目 catkin 安装目录、PX4 v1.14 SITL 构建和回放目录的机载电脑上执行 `bash verify.sh`。可用 SIM_HOME、PROJECT_SETUP、EGO_SETUP、PX4_BUILD、A4_RECORDS 指定已有安装。需要 Python 3.8、NumPy、ROS tf、MAVROS、g++ 及 PX4 构建生成的 MAVLink 头文件。脚本在一台空闲的仿真主机上使用私有 ROS master。测试分三部分，各自重新启动规划图。

1. `bridge.py` 检查 A4 所有前视记录。DepthPerspective 为沿像素射线的距离，先除以归一化射线长度，再量化到毫米。EGO 开启深度过滤时会把零当作远处自由射线，故缺失、饱和和过近样本用 1 mm 标识，使其低于 0.2 m 的过滤下限。仅适用于当前已核对的 EGO 实现。误差统计在毫米量化前计算。ROS 重复投递第 0 题首帧以验证消息和地图就绪，未重放整段飞行。
2. `check_ros.py wall` 使用独立的合成墙面与模拟里程计，先移动虚拟观察点填充前相机 1 m 安装偏移处的视野盲区，再请求 1.5 m 短程规划。验证开启已知空间检查的 EGO 轨迹预览，无轨迹执行。
3. `check_px4.py <PX4构建目录> --joint` 启动临时 none_iris 实例 8。回环 TCP 4568 接收该实例的模拟器连接，`sim_wire.cpp` 只输入静止 IMU、气压、磁场、GPS 等合成传感器消息。解析来自仿真飞控的 MAVLink 消息，检查未解锁状态和反馈。MAVROS 在 14550 / 18578 上读取仿真遥测，向 EGO 转发里程计并配对静止合成深度。检查地图就绪，不提交规划目标。此项没有 UE4、AirSim、VLM 或现实运动。

## 待 AutoDL 有资源时验证

在同一 x86-64 仿真主机上运行渲染、PX4 SITL、MAVROS、EGO。重新构建 x86-64 版依赖，不能复制 Jetson 的 ARM 二进制。保留原 SimpleFlight 配置及其评测输出。以下步骤是待验证的静态检查方案。

- 由项目根目录执行 `python3 -m tools.experiments.airsim_sitl.sitl_settings outside/UAV_ON /tmp/px4-local.json` 生成新配置，目标文件不能已存在。依赖与现有 AirSim 适配器相同。沿用 UAV-ON 四相机和 IMU，选择 PX4Multirotor、TCP 4560、锁步时钟和独立气压、GPS、磁力计。不要调用原有 SimpleFlight 的 reset 或固定帧推进。
- 先确认 CabinLake 打包版本加载了新配置并等待 SITL，检查日志、车辆名和同机时钟。按 [AirSim 的 PX4 SITL 说明](https://microsoft.github.io/AirSim/px4_sitl/) 核对 PX4 v1.14 的 none_iris 实例 0 和 [传感器设置](https://microsoft.github.io/AirSim/sensors/)。保留 14540 / 14580 给 AirSim，MAVROS 遥测单独使用 14550 / 18570，避免其他地面站占用。
- 静止、未解锁、相机和 Python AirSim 客户端已就绪时，在加载项目 ROS 环境后运行 `python3 tools/experiments/airsim_sitl/check_ros.py --stationary /tmp/px4-local.json`。仅在本机读取前视深度和 MAVROS 里程计。检查当前分辨率和时间戳递增、姿态与深度输入、地图状态。若打包插件不支持 PX4、没有有效深度、时钟不对齐或参数不匹配，则记录为集成失败，不以 SimpleFlight 代替。
- 此入口仅适用于静态调试，使用最近的里程计，不满足运动期间的时间同步需求。后续还要校准 AirSim 时钟与 ROS 时间、图像曝光位姿插值、相机外参、场景出生点与局部原点、户外地图尺寸、轨迹跟踪和独立评分。未运行真实 AirSim 与 PX4 运动闭环，不纳入 UAV-ON 成功率。

独立测试可在仓库根目录运行 `python -m unittest discover -s tools/experiments/airsim_sitl`。
