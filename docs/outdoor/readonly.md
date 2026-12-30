# 同帧只读测距与机载接线

同一份 `Exposure` 能在 AirSim 观测或 ROS 消息上运行 R1 至 R5、R7、F1、F1C，返回原曝光时刻的测量。F1 可额外给一个 ENU 观察点建议。模块不创建订阅、连接服务、发布消息、调用规划器或发送飞行命令。已用合成消息验证字段和算法等价性。实际 MID-360、D435i、FAST-LIVO 与设备时钟联合采集仍需现场验证。

## 当前可用范围

| 路径 | 已实现 | 还需独立确认 |
| --- | --- | --- |
| `run.py --platform real --check-only --localization fast_livo --camera d435i` | `adapters/real/check.py` 对 ROS 1 话题做只读检查 | `configs/localization/real.yaml` 两组安装外参为空，缺少原始 LiDAR 话题。话题存在无法证明定位、标定、逐点测时、深度注册或时钟同步有效。 |
| `tools/outdoor/video.py` | AirSim 使用前视相机、仿真钟、估计位姿、安装高度、原始 RGB 放大检测、F1 和位置漂移检查。执行仍在原 AirSim 路径内。 | 512 像素相机、每扫描一个位姿、飞行栈和注册方式均有场景假设。新增接口独立调用，不改变现有闭环。 |
| `tools/outdoor/infer.py` | 静架回放有独立传感读取、检测回执和模型分支。新接口复用原测距函数与 `approach.suggest`。 | R0 依赖历史文件投影，R6 需要实际二访。多目方法需要实测相机组。F11/F12 的射线可见性使用扫描参考原点，近距分支基于已验证的 512/256 几何。不能把运动中多原点扫描或缩放后的 D435i 图像直接代入。 |

## 采集端需要提供的证据

1. 依照 [ROS 消息适配](ros.md) 建立一次会话专用的 `SensorRig`。以实测刚体标定给出 FLU 机体与原始 LiDAR、校正彩色光学帧、里程计子帧的关系。FAST-LIVO 的局部坐标要先标定到本地米制 ENU。只支持固定安装，无动态云台或在线 TF 查询。机体位姿由同父子帧、同会话的里程计夹住曝光及每个回波时刻，位置线性插值、姿态最短弧球面插值。无括区、间隔过大或末帧超龄时拒绝。上游还要核实定位质量与静态标定的有效期。
2. MID-360 采用经核对的原始 `livox_ros_driver2/CustomMsg`。独立检查设备号和允许标签，整包 `timebase` 与同钟消息头必须一致，逐点偏移为纳秒。若使用原始 `PointCloud2`，须显式指定已确认的 UINT32 相对纳秒字段。世界坐标注册图或丢掉测时的运动点云不能替代原始扫描。无合格完成扫描传 `scans=()`，不伪造空帧。保留 `frame.sweeps[i].stamps_ns` 及 `origins_enu`。测距使用已配准点，建图如需另行验证，使用原 `RayBatch.map_groups()`，不得把整帧末束原点用于所有射线。
3. D435i 彩色 `Image` 用 `rgb8` 或 `bgr8`，允许行填充。与对应 `CameraInfo` 同戳、同尺寸、同光学帧。无畸变用 `K`，经上游校正的单目图用 `P`，此时要求投影平移列为零且 `R` 为单位阵。非单位旋转先在上游给出对应的新光学帧和外参。ROI、binning、失真、裁剪和缩放都要在上游处理完成。仅改 `CameraInfo` 字段不能修正图像。
4. 可选深度要求先证实对齐到同一颜色像素、同一有效曝光与同一坐标轴，再显式传 `depth_registered=True`。要求与 RGB 同戳、同帧、同尺寸，若传深度 `CameraInfo` 会复核投影。设备侧仅有话题名不能作为证据。轴深 `16UC1` 乘实测 `uint16_unit_m`，`32FC1` 按米。每像素斜距为 `Z × sqrt(1 + ((u-cx)/fx)^2 + ((v-cy)/fy)^2)`。零值、非有限、负值作空洞。新 ROS 路径对全空、全有效值为同一常数、错位、错戳或缺确认的深度记录 `depth_error`，保留激光结果。R7 仍只在激光拒绝后按原 0.30 至 3 m 斜距及支持度等规则补测。
5. 独立采集器须记录同步会话、硬件曝光纳秒、硬件到消息钟的带符号偏移、校时误差上界和许可上界。接口复核 `abs(hardware_ns + correction_ns - stamp_ns) <= error_bound_ns <= max_error_ns`。里程计和雷达时间域也要独立核准。设备重启、时钟重置、标定变更均需清缓存并换 `clock_id`。采集时刻须同时记录同一时刻的消息钟 `now_ns` 和本机 `received_mono_ns`，禁止沿用回包时间。历史重放传原采集消息钟，单调时戳传 `None`，永远不出当前建议。不得随意把偏移和误差设为零。

### 三处时限分别约束什么

- 快照入口要求每包首束距曝光不超过 1 s，末束不得晚于曝光。ROS 入口还要求登记的末束与首束时间差严格小于 `rig.max_scan_ns`。原始包解码时仍核对相对包头的最大偏移。
- 原 R1 至 R5 与 F1 系列继续用每包末束判龄，最新包距曝光不超过 200 ms，允许历史融合的分支另有 1 s 上限。
- 建议时的 `CaptureClock.max_age_ns` 只约束曝光年龄。它不保证生成建议时每个历史回波仍在这一时限内。

## 两端接入

以下片段只消费外部准备好的内存对象。标定、定位、原始消息和同步证据均由上游核实。先在发起检测前固定原观察。

```python
from adapters.ros.outdoor import SensorReader, SensorRig
from navigation_core.outdoor.exposure import CaptureClock, Detection

rig = SensorRig(**measured_calibration)
reader = SensorReader(rig, odometry, clock_id=session, now_ns=sample_ns)
link = CaptureClock(session, hardware_ns, correction_ns, error_bound_ns,
                    max_error_ns, sample_ns, permitted_age_ns, received_mono_ns)
batches = [reader.livox(pkt, lidar_id=device_id, accepted_tags=verified_tags)
           for pkt in completed_packets]
frame = reader.exposure(rgb, info, clock=link, intrinsics="K", scans=batches,
                        depth=aligned, depth_registered=registration_verified,
                        depth_info=aligned_info)
```

AirSim 端从已核对的估计位姿、相机和点云构造同样的快照。每一份 `Cloud` 在这种来源中只允许同一次测时和姿态。可选的原生 `DepthPerspective` 已是米制斜距，使用 `native_camera`、`slant_m` 和 `depth_registered=True` 传入，不再进行轴深换算。

```python
from adapters.airsim.exposure import exposure

frame = exposure(camera, body_enu, flu_to_enu, bgr, scans=clouds, clock=sim_link)
```

`frame.raw_sha` 绑定输入的整幅字节（ROS 包含行填充，AirSim 为已解码的紧密 BGR8）。`frame.exposure_sha` 还绑定端别、编码、行距、实际解码 BGR、相机和机体位姿、时钟、逐束点云及可选深度。发起检测前，用该份 `frame.bgr` 及原查询、模型和预处理构造实际请求，保存 `(frame, frame.exposure_sha, request_sha)`。回执应由独立日志或账本验证，匹配当时预存的请求摘要和曝光摘要。摘要比对只防串帧，不能证明第三方回执真实或标定无误。

```python
# 从原先登记的请求取出 frame、original_exposure_sha、request_sha
reply = Detection(original_exposure_sha, verified_reply_digest, box_xyxy_1000, status)
historical = frame.measure(reply, request_sha=request_sha, mode="R3")
advice = frame.suggest(reply, request_sha=request_sha,
                       clock_id=current_session, now_ns=message_now_ns,
                       monotonic_ns=host_monotonic_ns)
```

坐标为原图 0 至 1000 的 xyxy。仅 `status="ok"` 允许非空框，缩放或裁剪后须先还原到原图坐标。收到延迟回包时不能重建成当前相机或按已回绕的帧序号匹配。原始帧可持续给出历史估计。建议如已过期、回拨、会话不一致或没有单调时间，保留历史测量并令 `observation_enu=None`。判龄取两钟经过时长的较大值，加采集时已有时龄和误差上界。F1 建议只包含原几何的水平 4 m 间距，不证明当前机位、终点、路径或净空安全。调用方还须独立核查漂移、定位健康及场景变化。此接口没有运动权限。

## 可复核方式

```text
python -B -m unittest -q tests.outdoor.test_exposure tests.outdoor.test_exposure_replay tests.outdoor.test_ros_sensors tests.outdoor.test_approach
```

默认只用合成场景，含运动中逐点位姿、大小端和行填充、畸变、相机内外参、缓存复用、时钟回拨、无扫描、改动回执及两端测距等价。

已有 D 首站封存档时，采集端可在原解码环境额外只读核验。外部摘要必须在采集核验后独立固定，由 `tools.outdoor.single_replay.sensor_manifest` 对按站号排序的五件传感文件计算。

```text
python -B -m tests.outdoor.replay_exposure D/sensor D/full07 --sensor-sha <独立固定的SHA256>
```

只接收原 228 个 D 站和同根 `full07`，重构 Q0 原请求摘要，解析保存的回执，逐项对比 R1 至 R5 和 R7 的测量、拒绝及来源字段。成功时仅输出计数与摘要。它不访问账本、模型或真值，不复核费用、耗时及其他方法，也不改写已有预测。若 JPEG 编解码、提示词版本或原件不匹配，应查明环境和证据差异，不能覆写旧输入。
