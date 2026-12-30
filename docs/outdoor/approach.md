# 观察点建议与按测时交接

## 同一测距与建议入口

相机原点用于计算斜距。曝光时刻的机体原点用于计算水平观察间隔和保持高度。雷达原点用于保留每条实测射线。三者不能替换。

以下两条路径共用 `navigation_core.outdoor.foreground.estimate` 的 F1 几何测距和 `navigation_core.outdoor.approach.observation`。建议结果只有测量、斜距、可选 ENU 观察点和原因。它不检查通路净空，不授予飞行控制权。ROS 侧只消费调用人已取得的消息，未添加节点、发布器、服务、飞控连接或自动执行。

### AirSim 已配准的相机与激光

```python
from navigation_core.outdoor.approach import suggest
from navigation_core.outdoor.contracts import TargetView

view = TargetView(camera, tuple(box_xyxy_1000), tuple(clouds))
advice = suggest(view, body_enu_at_exposure)
```

`body_enu_at_exposure` 必须来自配准位姿，例如现有演示中 `assemble` 产生的 `meta["body"]`。先前的 `from tools.outdoor.video import observation` 保持可用。演示仍按原顺序记录表面测量、检查悬停和调用几何函数，结束帧只做测距。

### 机载消息只读转换

```python
from adapters.ros.outdoor import SensorReader

reader = SensorReader(rig, odometry, clock_id=session, now_ns=now_ns)
packet = reader.livox(message, lidar_id=device_id, accepted_tags=verified_tags)
advice = reader.suggest(rgb, camera_info, box_xyxy_1000,
                        intrinsics="K", scans=[packet])
```

使用[已经核对的标定、传感器时钟及逐点测时](ros.md)。读入 PointCloud2 时按设备实际字段指定偏移。建议接口在同一曝光时刻取得机体和相机位姿，传入 F1 的输入不含深度、物体身份、目标真值或控制器。

- `measurement` 是 `Estimate`，表面和可选中心各保存三个独立浮点数的不可变元组。测量失败时 `range_m` 和 `observation_enu` 都为空，保留原测距原因。
- 观察点要求雷达表面、置信度至少 0.42、至少 3 个支持点、投影在相机前方和画幅内、相机斜距大于 0 且不超过 20 米。机体至表面的水平距离须在闭区间 [6, 21] 米。建议点保持机体高度，距观测表面水平 4 米。
- 测量有效但建议条件不足时，保留 `measurement` 和 `range_m`，`observation_enu` 为空且 `reason` 说明拒绝原因。消息或标定错误仍按原接口抛出异常。

## 单独交接一包实测射线

```python
groups_delivered = reader.offer_scan(packet, sink=verified_collector,
                                     confirmed=collector_confirmed)
```

调用人须显式注入数据接收方并单独确认。没有接收方或 `confirmed` 不是布尔 `True` 时返回 0。测距与建议不会触发交接。一次调用限一个物理扫描，调用方负责去重，禁止把不同时期的独立扫描拼成一包。

- 唯一原点且唯一测时时，可使用 `MapSink.integrate(Cloud)`。对 AirSim 同时刻单包，可调用 `navigation_core.outdoor.mapping.offer_scan((cloud,), sink=collector, confirmed=confirmed)`。
- 多测时雷达先按同一发射时间和原点分组，验证整包后通过一次 `GroupedMapSink.integrate_scan(groups)` 交接元组。各组仍保留实测时间与原点。仅支持单时刻的接收方会在交接前被拒绝。下游应将整包作为一次物理扫描更新，每体素只计一次清空证据。接收方如何写入与回滚由调用方负责。

## 离线核对

```powershell
..\uav-on\.venv\Scripts\python.exe -B -m unittest tests.outdoor.test_approach tests.outdoor.test_contracts tests.outdoor.test_ros_sensors tests.outdoor.test_video
..\uav-on\.venv\Scripts\python.exe -B -m tests.outdoor.replay_approach ..\outdoor-results\audit\movie02-packets ..\outdoor-results\audit\movie02\events.jsonl
```

第二条只接受开发组 movie02 的六件既有测量文件和原始事件流，先核对固定 SHA256。重放使用原始检测框和十帧仿真雷达测量，不调用视觉模型。对比路径用原始位姿重构 ROS 形状的消息，RGB 外壳只承载尺寸和时标。存档保存旋转矩阵，重构四元数会产生末位舍入。校验要求原演示两组输入输出摘要逐位一致，重包后点云、斜距、建议点、支持数和拒测原因完全一致。仅重构后的置信度允许 8 个浮点末位以内的差异。本地起始帧观测斜距为 11.067720005155882 米，支持 72 点，重包置信度差约 4.44×10⁻¹⁶。结束帧保留 `incoherent_surface` 拒测。该验证仅覆盖存档数据转换，不代表已接入真实 ROS 设备。
