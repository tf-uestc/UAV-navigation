# 仿真与机载只读接口实际共用到哪一步

本页以 `72aeb07` 的调用方和合成消息为准。测距函数、观察点几何、栅格更新和部分样条数学可以复用。移动传感器逐束准入、实时地图交接和执行授权要分别验证。测试没有访问实机、ROS 图、飞行日志或发布环境。下文的距离和格数只描述合成夹具。

## 实际调用路径

| 环节 | 仿真 | 机载只读 |
| --- | --- | --- |
| 入口 | [flight.py 123–143](../../tools/outdoor/flight.py#L123-L143) 通常直接读取固定顶点，视频分支才从识别结果生成目标。[210–215](../../tools/outdoor/flight.py#L210-L215) 选择 CabinLake、PX4 SITL 与 EGO。 | [run.py 93–100](../../run.py#L93-L100) 的真实平台自检和 [check.py 20–65](../../adapters/real/check.py#L20-L65) 属于话题检查。默认 [real.yaml 2–10](../../configs/localization/real.yaml#L2-L10) 仍要补传感器配置和外参。 |
| 曝光 | [video.assemble 99–118](../../tools/outdoor/video.py#L99-L118) 用 512 像素前视相机和每包一个位置，按扫描时间配准。[recognize 138–173](../../tools/outdoor/video.py#L138-L173) 最多取五扫，图像放大到 1024，框返回后用原曝光几何和 F1，另查位置漂移 0.12 m。 | [SensorReader 126–190](../../adapters/ros/outdoor.py#L126-L190) 每束插值。其 [exposure 237–268](../../adapters/ros/outdoor.py#L237-L268) 绑定图像和标定，保留全部束时间和原点。旧的 [suggest 298–302](../../adapters/ros/outdoor.py#L298-L302) 接受裸框，不能证明异步关联或当前有效。 |
| 测距 | 静态 [sensors.py 17–52](../../tools/outdoor/sensors.py#L17-L52) 和 [infer.py 160–225](../../tools/outdoor/infer.py#L160-L225) 另有离线入口。仿真也可[显式冻结曝光](../../adapters/airsim/exposure.py#L9-L33)，视频分支仍直接构造 `TargetView`。 | [Exposure 171–248](../../navigation_core/outdoor/exposure.py#L171-L248) 校验曝光和请求摘要，按模式复用 R1–R5、R7、F1、F1C。只有 F1 生成[水平相距 4 m 的候选观察点](../../navigation_core/outdoor/approach.py#L8-L29)。[CaptureClock 30–65](../../navigation_core/outdoor/exposure.py#L30-L65) 约束曝光时龄。 |
| 深度 | 原生 256 网格的透视斜距单独提供给 [R7 57–91](../../navigation_core/outdoor/ranging.py#L57-L91)。视频 F1 不使用深度。 | [深度配准 280–296](../../adapters/ros/outdoor.py#L280-L296) 要求明确对齐，按配置将 16UC1 或 32FC1 的轴深[转成斜距](../../adapters/ros/_messages.py#L151-L171)。R7 仍受[近场规则](../../navigation_core/outdoor/_ranging_depth.py#L22-L49)约束。 |
| 建图 | [AirSim 雷达桥 127–151](../../adapters/airsim/lidar_bridge.py#L127-L151) 每包一份位姿，带 EGO 局部中心。飞行侧[检查融合回执并预热](../../adapters/airsim/ego.py#L271-L333)。 | [MapTap 134–151](../../adapters/ros/map_tap.py#L134-L151) 复制本会话标定，独立消费姿态与点云。[入口 26–104](../../tools/outdoor/map_tap.py#L26-L104) 没有相机订阅或图像检测调用。用[逐束原点与原始量程](../../adapters/ros/map_replay.py#L42-L69)调用[同一窗口计算](../../tools/outdoor/map_window.cpp#L35-L68)，不发送 EGO 融合回执。 |
| 连续执行 | [rolling.run 633–694](../../adapters/airsim/rolling.py#L633-L694) 区分 E0 分段与 E1/E2 滚动，重新定向时递增路线代次。运行须由已起飞的本进程 SITL 持有。[速度流 59–103](../../adapters/airsim/sitl_stream.py#L59-L103) 依赖 AirSim RPC。 | [RouteExecutor 138–166](../../navigation_core/outdoor/contracts.py#L138-L166) 仅定义契约。可以单独算[轨迹转换](../../adapters/airsim/ego.py#L104-L123)与[切换误差](../../adapters/airsim/rolling.py#L149-L162)。机载传感器和地图旁路不实现该执行器。 |

`RangeProvider` 只约定一个 `view` 参数。使用多模式函数前须绑定模式。R0、R6 和 [F8 第二站](../../tools/outdoor/f8.py#L168-L220) 有独立流程，未从以上曝光适配自动获得支持。[依赖单个雷达原点的计算](../../navigation_core/outdoor/single.py#L105-L145)也不能直接套用到移动扫描。

## 八个可反复核对的合成对照

在项目根目录，使用具备 NumPy、OpenCV 和本机 C++ 编译器的开发环境。

```powershell
..\uav-on\.venv\Scripts\python.exe -B -m unittest -v tests.outdoor.test_platform_consumers
```

1. [统一单时输入](../../tests/outdoor/test_platform_consumers.py#L37-L92)。由模拟 FRD 点、实测格式 CustomMsg 各自组装同一场景。八个测距模式逐字段相同。F1 表面点为 ENU (23, 20, 4) m，斜距 12 m，候选观察点为 (19, 20, 4) m。几何一致仍禁止跨曝光替用检测回复。
2. [推迟 250 ms](../../tests/outdoor/test_platform_consumers.py#L93-L102)。旧几何仍能算出点，曝光的双钟检查保留历史估计并撤去当前建议。
3. [包末时龄反例](../../tests/outdoor/test_platform_consumers.py#L103-L118)。同包 25 个目标点在曝光前 240 ms，唯一较新点是 180 ms 前的背景。历史 F1 仍返回 12 m。[投影 46–79](../../navigation_core/outdoor/_ranging_geometry.py#L46-L79) 将包末时龄赋给整包，[F1 223–245](../../navigation_core/outdoor/foreground.py#L223-L245) 按该年龄判断最新支持。保存逐束时间本身不能保证消费时逐束准入。
4. [斜面双网格](../../tests/outdoor/test_platform_consumers.py#L119-L149)。2 m 斜面的毫米轴深和原生斜距都触发近场回退，支持数不同，输出表面相差小于 2 cm。4 m 对照都拒绝。
5. [同数值标定](../../tests/outdoor/test_platform_consumers.py#L150-L160)。两个独立标定实例即使会话摘要相同，`SensorReader` 也拒绝隐式拼接另一个实例的批次。需要同一经验证采集源显式分发。
6. [窗口原点](../../tests/outdoor/test_platform_consumers.py#L162-L215)。八束静止同帧，仿真回放先减去 EGO 局部中心后，两侧全部窗口字节相同。遗漏平移会改变窗口和射线摘要。
7. [运动扫描](../../tests/outdoor/test_platform_consumers.py#L216-L221)。相同窗口，80 ms 内八个射束时刻，叠加偏航与平移。只保留最后位姿会改变低三位的逐格观测证据。单时仿真不补造束时间。更完整的几何、门控和性能分别见[建图差异](map-transfer.md)和[实时旁路限制](map-tap.md)。
8. [样条纯数学](../../tests/outdoor/test_platform_consumers.py#L224-L240)。合成两条连续三次样条并比较交接。按[请求记录](../../adapters/airsim/rolling.py#L243-L252)区分路线代次与 `goal_id`。共用[轨迹缓冲](../../ws/src/uav_vln_bringup/scripts/navigation_core/trajectory.py#L20-L95)拒绝错目标、重复曲线和时钟回退。该检查没有飞行状态、碰撞检查、规划授权或控制输出。

## 接线优先级

先在只读消费处分别判断原曝光与实际取用时刻，保留整包遮挡关系。逐束时差的不确定区间若跨越方法用到的时龄门限，应明确拒绝，不能删去旧前景后以背后的回波作为新目标。其次让一个已确认的测量源按相同标定、时间会话和 ENU 定义向测距与建图提供不可变数据。跨窗口和多时戳一致性仍要逐格复核。真实驱动的时基、标定、频率和丢包恢复均须用独立记录验证。本页不赋予设备、建图发布、改航或执行权限。
