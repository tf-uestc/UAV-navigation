# 室外栅格与样条取证

## 接入

在同一个 EGO 源树上依次应用原 8 个补丁、outdoor-grid.patch、outdoor-rolling.patch，最后应用 external/ego-planner/outdoor-witness.patch。plan_env 用 C++14、线程库和 zlib 开发包。此补丁没有飞行控制接口，不修改现有安全检查、膨胀、可见范围或 ACK 逻辑。

仅在 managed_control、require_known_space 和 outdoor_lidar 都开启时才读取以下私有参数。

| 参数 | 默认值 | 用途 |
| --- | --- | --- |
| ~grid_map/outdoor_witness_dir | 空串 | 空串关闭取证。打开时填规划器所在主机已存在且可写的绝对目录 |
| ~grid_map/outdoor_witness_cloud | true | 附带本会话首个成功入队的原始 XYZ32 FLU 云。后续每帧都保留点数与原始字节 CRC32 |

文件名为规划器已有的 managed_session UUID 加 .ogw，Linux 独占新建且权限为 0600。与已存在文件冲突、目录不可用或写出失败时记录错误，控制继续运行，离线必须报告缺证。一次飞行建议独立目录。E0 重启地图会生成新的 UUID 和文件。如果一趟飞行只留一帧实测云，在首次启动时保持默认，之后各次启动把 outdoor_witness_cloud 设为 false。不要跨会话拼接差分、未知变化或样条绑定。

## 记录与解释

- 地图回调只在窗口成功交换、更新完成且发出原有 ACK 后复制快照。fusion_ros_ns 在融合提交时取得，fusion_wall_ns 来自该次提交的 map_wall_，scan_ns 是真实融合戳。fresh 取当前 inputFresh(0.6)，previous_fresh 是融合时允许继承上一窗口自由证据的条件。没有成功提交的输入不会生成快照。
- origin 为规划局部坐标系中全图最小角，resolution 单位为米。laser_xyz 和 laser_xyzw 为配对雷达位姿，四元数顺序为 x、y、z、w。原始点以雷达 FLU 表示。光束终点、障碍物和遮挡后区域须分开解释。无回波、视野外和被遮挡都可能没有证据，仅凭未知格无法反推具体原因。CRC32 用于核对原始输入字节，不能代替缺失的点云或证明来源。
- window_lo 和 window_hi 是含端点的绝对索引。截取全部水平范围及与规划局部 z ∈ [0.90, 2.00] 米相交的索引段。上下端点均按 floor((z - origin_z) * (1 / resolution)) 转换，与规划器一致。无交集时第三维为 0。lo 为快照起始索引，shape 为 xyz 三维尺寸，z 变化最快。
- 每格低三位为原始 evidence。0 未知、1 已观测自由、2 至 4 为仍保留的占据。第 3 位值 8 单独记录膨胀或虚拟天花板禁入，不能据此更改低三位。值 8 仍然是未知且禁止进入，值 9 为已观测自由且禁止进入。给定绝对索引的中心坐标为 origin + (index + 0.5) * resolution。
- 样条在 managedSpaceViolation(0., true, odom_pos_) 成功返回时锁定 validation_ros_ns、scan_ns 和 fresh。仅在普通样条发出后写入关联，键为 session、goal、trajectory，地图按同会话同 scan_ns 精确对应。急停、失败或未发布的候选轨迹没有此关联。记录不使用轨迹开始时间推测校验时刻。控制点与结点仍取已发布的 Bspline。
- body_xyz、body_xyzw、body_half 为该次校验时起点、机体姿态和半尺寸。另存 anchor_tolerance、voxel_half、inflation_m、inflation_cells 与 sample_step_s。进行独立复核时按 0.01 秒或 0.04 秒的记录间隔采样并包含末端。先核对膨胀，再区分起点同格、起点半径内以及机体内的未知豁免。任何豁免都不会将未知变成实测自由。切片之外、失配、丢失或陈旧均不能通过这份日志证明安全。

## 回读

从项目根目录执行命令。可以传多个文件或目录，汇总每个会话并检查重复会话。

~~~sh
python -B -m tools.outdoor.witness /path/to/flight-witness
~~~

~~~python
from tools.outdoor.witness import Witness, Grid, unknown_to_observed

log = Witness("session.ogw")
previous = None
for item in log:
    if isinstance(item, Grid):
        if previous is not None and previous.metadata["dropped_grids"] == item.metadata["dropped_grids"]:
            print(unknown_to_observed(previous, item))
        previous = item
    else:
        print(item.metadata["goal"], item.metadata["trajectory"], item.metadata["validation_ros_ns"])
        print(item.sample(item.metadata["body_xyz"]))
print(log.complete, log.tail_error, log.dropped_grids, log.dropped_splines, log.unbound)
~~~

Grid.voxels 为只读 uint8 数组，Grid.evidence、Grid.inflated 可拆出两个独立量。Grid.cloud_xyz 为首个附带云的 N×3 数组，其他帧为 None。Grid.voxel(xyz) 返回原始证据与膨胀标志，超出截面返回 None。unknown_to_observed 只在同坐标系、同会话、无记录丢失的相邻帧中计算绝对索引重叠部分的 0→非 0 转变，不计新进入窗口的边缘和单纯的膨胀位变化。汇总值是转变事件数，同一位置可在失效后重新观测。

Binding.grid 为精确关联的快照，缺失时为 None。Binding.sample(xyz) 说明单个采样点的栅格证据及未知豁免，不能代替完整的规划器安全检查。CLI 返回非零表示损坏、断尾、丢记录、未绑定、空会话或重复会话。complete 只表示尾包与计数完整，仍须单独检查丢失计数、fresh、轨迹覆盖和预期会话清单。

## 写盘与容错

规划器仍采用单线程 ros::spin。生产端只读复制连续 z 行、计算点云 CRC32 并提交固定 10 槽的单生产者单消费者队列，保留最后 2 槽给样条。队满时计入 dropped_grids 或 dropped_splines，不等待写盘。后台线程按绝对索引对齐上一份已写快照，重叠部分做异或差分，非重叠部分直接保存。首帧、每 300 帧、丢地图记录后及几何变化时使用独立帧。每两个体素合为一个字节，偶数索引在低半字节。无平滑、降采样或未知填充。

文件以十六进制 4f 47 57 31 0d 0a 1a 0a 开头。每包为三个小端 uint32 字段，依次是压缩长度、解压长度、解压内容 CRC32，后跟独立 zlib 数据。解压后为单行 JSON、换行、可选压缩前体素半字节及可选原始云字节。base_scan_ns 为 0 表示独立帧，否则必须指向上一份精确扫描。每个包保留递增 seq 和累计丢失计数。正常 SIGINT 后在 ros::spin 返回时排空队列并写 end 包。每个包均 fflush，未承诺断电耐久性。

异常退出时读者可继续使用此前全部完整包，tail_error 指示残缺尾部。无尾包时丢包数仅为最后可读包的下界。完整包校验失败、错误差分基帧、越界体素、缺失计数或会话变化均抛出 WitnessError。文件写入线程发生错误会停止记录，不能用最后快照外推后续地图。

## 离线验证

运行 `python -B -m unittest discover -s tests/outdoor -p test_witness.py -v`。设置环境变量 `OGW_BENCHMARK=1` 可额外执行 601 帧合成基准。C++ 用例从提交的补丁中直接提取窗口和编码器，需 g++、C++14 及 zlib。

本地合成基准采用 10 Hz 时间戳、60 秒、0.32 m/s、地面及两侧平墙，每帧 18,431 条射线，窗口 161 × 161 × 12，保留首帧原云。本次得到 1,275,640 字节，601 帧均可还原，丢帧为 0，重叠区未知转为已观测共 216,137 次。单次主线程复制、点云校验与入队用时中位 0.93 ms、P99 为 2.89 ms、最大 5.71 ms。计时没有包含原地图融合或后台写盘。该结果只衡量本机合成数据，实际遮挡、点云分布和机器负载都会影响压缩率与开销，无法据此保证每分钟 5 MB 的上限。ROS 全工程构建、SIGINT 进程测试及飞行链路仍需在审核后验证。
