# 为什么在仿真中校核飞控时间

## 问题与证据

CabinLake 的 PX4 SITL 由 AirSim 锁步推进，模拟时间速度随渲染负载变化。控制器、EGO 样条和传感器需要共用一个时间轴，真实超时仍由单调墙钟看守。

最初的启动文件放行了 sys_time 插件，却没有启动 MAVLink 时间同步请求。[MAVROS 的位置插件](https://github.com/mavlink/mavros/blob/1.20.1/mavros/src/plugins/local_position.cpp#L115)将 LOCAL_POSITION_NED 的 time_boot_ms 交给[时间转换函数](https://github.com/mavlink/mavros/blob/1.20.1/mavros/src/lib/uas_timesync.cpp#L29-L49)。没有有效偏移时，默认模式可以退回 ROS 的当前时刻。在开发直线 dline04 中，35 组同时间戳的消息包含不同测量，不能作为重发合并。启用原生同步请求后，dline05 的 2,018 条状态无一通过，飞行器留在地面。

核实所部署的 PX4 v1.14.0 源文件 src/modules/mavlink/streams/LOCAL_POSITION_NED.hpp 后，确认位置消息取 lpos.timestamp 的整数毫秒编码。这个锁步场景中的飞控时间接近绝对仿真时刻，消息字段仅有 32 位。此结论限当前场景与所列版本。不能将这套时间恢复算法装到真实飞控的启动时钟上。

## 室外仿真专用处理

1. 独立 ROS 主节点只以本机 AirSim 时间戳推进 /clock。禁用其他时间发布者。由 MAVROS 的 PASSTHROUGH 模式保留位置消息的原毫秒码。
2. 用以 2³² 毫秒为单位的整周期，将原码还原到与当前模拟时刻最近的周期。只接受在规定时限内的唯一候选。核对同一系统和组件的 MAVLink 消息号 32，比较原码和 NED 到 ENU 后的位置。两份不同数据若使用同一时间码，按冲突处理。原始包指经过 MAVROS 解帧的有效载荷，未独立抓取网络层数据。
3. 仅等待实际时间追上。入队时龄至少 15 ms，最大 250 ms，原始接收墙钟时间也要新鲜。初始化和每次解锁前分别检查最近 12 个有效递增样本、地面静止和解锁状态。未达要求不发起飞。
4. [roscpp 对 /clock 使用独立的内部回调线程](https://github.com/ros/ros_comm/blob/noetic-devel/clients/roscpp/src/libros/init.cpp#L374-L396)。不同连接的调度顺序可能变化。首轮真实识别演示 movie01 中，EGO 读到早到 2.594 ms 的里程计并制动，诊断写入时该时钟已前进。C++ 只对滚动模式下坐标、姿态、速度、地图、时序均合法，且提前不超过 20 ms 的仿真消息作一次有界等待。按单调钟记时，超过 8 ms、时钟倒退或仍在未来均拒收。原有 0–250 ms 时龄、严格递增和撤权条件保留。日志在状态更新或撤权之后写。分段 E0 维持原生分段语义。
5. 这项处理有计算和延时成本。每次等待的开始与结束时龄、墙钟开销及是否超时都写入 planner.log。复核时还要核查巡航段和端点、轨迹接续、急停状态、碰撞与未到达。避免只看点到点耗时。

原始证据包括 telemetry.launch、events.jsonl、attempt.json 和 trajectory.jsonl。使用独立脚本重放位置原码、实际参与解锁的样本和记录轨迹。

```bash
python -B -m tools.outdoor.verify_boot ../runs/dline08
```

上面的示例是采用 15 ms 门槛的开发记录，供检查命令及数据格式。正式验收只认对应的冻结发布及完整证据。禁止手动修正时间戳、线性补造测量、跳过失效制动，或因飞行不成功而删除样本。
