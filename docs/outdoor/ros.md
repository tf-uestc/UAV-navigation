# ROS 传感器消息只读适配

需要把异步检测框绑定到原曝光时，参见[同帧只读测距与机载接线](readonly.md)。

`adapters.ros.outdoor` 接收调用方已取得的消息，输出 `Cloud`、`CameraModel` 和 `TargetView`。模块只依赖 Python 和 NumPy，不初始化节点、订阅或发布话题，不启动驱动、不调用服务、不写参数、不接触飞控。原有实机命令仍受 `run.py` 的只读检查约束。下文描述数据转换接口。尚未接入真实设备，也没有通过 ROS 1 或 ROS 2 在线验收。

## 输入来源

| 来源 | 可用输入和边界 |
| --- | --- |
| 仓库的 ROS 1 Gazebo Classic | `simulation/localization/mid360.cpp` 发布 `/uav/sim/mid360/lidar`，消息为 `livox_ros_driver2/CustomMsg`，帧为 `mid360`。定位适配输出 `/uav/localization/odom` 的 `map → base_link`。相机使用 `/iris_depth_camera/camera/` 下的 `rgb/image_raw`、`depth/image_raw` 和 `depth/camera_info`。该仿真中两幅图需共享光学帧和内参。 |
| 已有实机预留 | `adapters/real/check.py` 仅检查现有 ROS 1 话题。现有 `configs/localization/real.yaml` 未给出实测外参或原始雷达话题，不能直接生成这里的标定。真实光学帧、雷达原始帧、安装位姿、定位系对齐、时钟、深度比例和有效量程均须独立确认。 |
| 其他消息对象 | 支持 ROS 1 的 `secs/nsecs`、CameraInfo 大写矩阵字段，以及 ROS 2 风格的 `sec/nanosec` 和小写矩阵字段。仅用离线消息替身检查了字段解析。仓库中的 `livox_ros_driver2` 由 ROS 1 工具链使用，不能凭包名推断已完成 ROS 2 驱动、QoS、传输或节点接入。 |

不得把仿真挂载位姿套用到实机，也不得将 `/cloud_registered` 一类已转换到世界系的点云传给期待雷达原始坐标的接口。仿真传感器的安装旋转已在 `configs/localization/rig.yaml` 给出。把相机机械坐标转换为光学右、下、前的矩阵顺序见 `tools/localization/render_rig.py`。

## 显式标定和时钟

`SensorRig` 的每个参数都须传入。四个 4×4 刚体变换均以米为单位，采用 `parent_from_child` 约定。缺失、非有限、镜像或非正交标定会被拒绝。

| 参数 | 含义 |
| --- | --- |
| `odom_parent`、`odom_child`、`lidar_frame`、`optical_frame` | 分别与里程计父子帧、原始点云和校正图像光学帧匹配。 |
| `enu_from_parent` | 定位父系到本地 ENU 的固定对齐。使用 FAST-LIVO 的原始局部坐标时需要独立对齐。 |
| `body_from_child` | 里程计子帧到 FLU 机体的变换。原始传感器里程计需要对应 IMU 外参。仅当输入已经是机体位姿时才可显式传入单位阵。 |
| `body_from_lidar`、`body_from_optical` | 雷达原始坐标、校正相机光学坐标到 FLU 机体的安装变换，各应用一次。 |
| `min_range_m`、`max_range_m`、`uint16_unit_m` | 有效雷达量程和每个 16 位深度计数对应的米数。不使用 16 位深度时可显式传入 `None`。 |
| `max_age_ns`、`max_pose_gap_ns`、`max_scan_ns` | 当前输入最大时龄、相邻里程计允许间隔和逐点时间偏移的上界。前两项含上界，最后一项不含。 |

每次取样用同一时钟域的整数纳秒构造 `SensorReader(rig, odometry, clock_id=..., now_ns=...)`。里程计须按时间严格递增并覆盖实际测量时刻。适配器先在里程计子帧上对位置作线性插值、对四元数作最短弧球面插值，再施加安装偏移，禁止外推。传感器位姿按以下顺序计算。

```text
enu_from_sensor(t) = enu_from_parent × parent_from_child(t)
                     × inverse(body_from_child) × body_from_sensor
```

调用方负责确认时钟同步和定位健康。消息头本身无法证明两只硬件时钟已同步。设备或里程计重启时应清空消息历史并更换 `clock_id`。一个会话内复用同一不可变 `SensorRig`，以避免不同标定的点云混用。

## 测距和建图

```python
from adapters.ros.outdoor import SensorReader, SensorRig
from navigation_core.outdoor.ranging import estimate

rig = SensorRig(**measured_calibration)
reader = SensorReader(rig, odometry, clock_id=session, now_ns=sample_time_ns)
rays = reader.livox(packet, lidar_id=device_id, accepted_tags=verified_tags)
view = reader.target_view(rgb, camera_info, box_xyxy_1000,
                          intrinsics="K", scans=[rays], depth=aligned_depth)
result = estimate(view, "R3")
```

- `livox` 校验设备号、允许的回波标签、点数、时间基准、量程和逐点偏移。要求 `timebase` 与包头时间严格一致，发射时刻为 `timebase + offset_time`。当前 Gazebo 插件生成 `tag=0x10` 和小于 100 ms 的偏移。真实驱动的标签与时间语义需要另核。
- 对于传感器原始帧的 `sensor_msgs/PointCloud2`，可换成 `reader.point_cloud2(packet, offset_field_ns="offset_time")`。XYZ 支持 FLOAT32 或 FLOAT64，按字段偏移、行填充和大小端读取。时间字段须为相对包头的 UINT32 纳秒。仅当整个点云确属同一测时才显式传入 `offset_field_ns=None`。两种数据包均限制为 1 至 65,536 个有效点。
- `RayBatch.cloud` 是给 R1 至 R5 的整帧测距快照，点坐标已逐点配准到 ENU。参考时间和参考原点取本包最后一个有效回波的测时。只接受曝光时已完整结束、最近 1 s 内且互不重叠的扫描。各测距模式仍执行自己的新鲜度门控。
- 建图应将 `rays.origins_enu[i]` 与 `rays.cloud.points_enu[i]` 一一配对，测时见 `rays.stamps_ns[i]`。`rays.map_groups()` 只合并测时及原点相同的回波，便于需要单原点 `Cloud` 的下游。一次物理扫描中的各组必须一起提交，每个体素至多计一次清空证据。不得将整帧参考原点用作所有历史射线的起点。
- `target_view` 按曝光时间构造相机模型。RGB、内参和可选深度须同尺寸、同光学帧、同时间戳。无畸变图像可用 `intrinsics="K"`；已校正的单目图像可用 `intrinsics="P"`。裁剪、缩放或畸变校正应在上游完成，并给出对应的新内参。框为该图像中 0 至 1000 的 xyxy。深度可省略。轴向深度支持 32FC1 米或显式定标的 16UC1，按像素射线范数换算为斜距，孔洞保留为 NaN。

## 离线验证

```powershell
..\uav-on\.venv\Scripts\python.exe -B -m unittest discover -s tests/outdoor -p "test_ros*.py" -v
```

测试覆盖纳秒级时序、旋转与平移中的逐点原点、坐标系标定、畸变与内参、大小端和行填充、错误标签、时钟重置、曝光后回波拒收，以及合成观测到 R3 和 R7 的接口。测试没有读取 ROS 总线、真实传感器或飞控。
