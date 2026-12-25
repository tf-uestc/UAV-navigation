# FAST-LIVO2 在 Gazebo 中的接地高度偏差

本次只处理 `--platform gazebo --localization fast_livo`。FAST-LIVO2 继续使用扫描点云和雷达内置 IMU。相机承担深度避障功能，`img_en=0`。整个降落专项没有调用 VLM，也没有修改实机配置、原 MAVROS 链路、飞控固件、降落速度或飞控保护。

## 从哪里发生的偏差

[上一批导航数据](trials.csv)里 L2 和 L3 使用雷达定位的 8 轮中，6 轮接地时 PX4 高度偏低 1.33 至 1.51 m。本次把这 8 轮的飞控 ULog 重新取回，按 Gazebo 真值首次接地时刻对齐。

* 异常的 6 轮里，地面已阻止继续下落，但飞控反馈的向下速度却从约 0.7 m/s 上跳到 1.20 至 1.26 m/s。机体向下为正的加速度通道记录了反向尖峰，最高约 +63 m/s²。
* 原本正常的 2 轮，接地后的下降速度接近 0，加速度脉冲方向也符合刹停。原有的雷达里程计没有出现同等幅度的高度跳变。
* 用独立起降台短测 DROP01 再次复现。雷达内置 IMU 换算至机体向上轴后，单步比力峰值达 18.55 g。PX4 记录的下降速度从 0.742 增至 1.286 m/s。该版 PX4 的仿真加速度 FIFO 设为 ±16 g，输入除以量化步长后写入整数采样。见 [PX4 v1.14.0 仿真输入代码](https://github.com/PX4/PX4-Autopilot/blob/v1.14.0/src/modules/simulation/simulator_mavlink/SimulatorMavlink.cpp#L204-L224)。

**最可能的机制**是硬接触把减速集中到单个 4 ms 物理步，模拟加速度超量程后飞控收到方向异常的冲击。两个 IMU 的安装位置不同，ULog 也没有保留量化前的飞控原始输入，尚不能直接证明某一次具体的整数转换行为。

## 做了什么改动

[仿真装配脚本](../../tools/localization/render_rig.py)在每次 FAST-LIVO2 启动时生成单独的 Iris 机体模型。仅改底部机体碰撞盒的 ODE 接触参数，保留外形、质量、摩擦、最小接触深度、旋翼、雷达安装、地面、起降台及世界时钟。安装目录的原始模型不变。

[rig.yaml](../../configs/localization/rig.yaml) 里的 `sitl_contact` 设置为有限刚度和阻尼，`kp=15000`、`kd=110`、`max_vel=0.15`。最后一个值限制碰撞穿透的修正速度，非降落速度。仿真以原设置执行 AUTO.LAND。这里的改动会影响此配置下机体碰撞盒的接触响应，所以复现旧版导航对照时需要显式选 `stock`。这些数值是仿真参数，不能套用到真实起落架。

![同一落点的接地冲击与飞控高度反馈误差](touchdown.png)

## 对照结果

固定左布局、种子 241、相同起飞与降落流程。每轮从新启动的 Gazebo 和 PX4 开始。两种相机只改变仿真载荷和深度观测，均未参与定位。保留原配置两次测试，包括原本就正常的仓库落点。

| 记录 | 落点 | 接触 | 相机配置 | 峰值比力 | 降落段 PX4 高度最大绝对误差 | 降落段 LIO 高度最大绝对误差 |
|---|---|---|---|---:|---:|---:|
| DROP01 | 起降台 | 原版 | D435i | 18.55 g | 164.4 cm | 24.1 cm |
| DROP02 | 仓库地面 | 原版 | D435i | 13.16 g | 5.4 cm | 16.0 cm |
| DROP03 | 仓库地面 | 调整后 | D435i | 12.24 g | 5.7 cm | 15.5 cm |
| DROP04 | 起降台 | 调整后 | D435i | 12.72 g | 12.5 cm | 11.8 cm |
| DROP05 | 穿门后地面 | 调整后 | 默认 | 13.87 g | 14.7 cm | 15.0 cm |
| DROP06 | 穿门后地面 | 调整后 | D435i | 14.57 g | 14.4 cm | 16.6 cm |
| DROP07 | 仓库地面 | 调整后 | 默认 | 12.31 g | 5.6 cm | 15.6 cm |
| DROP08 | 起降台 | 调整后 | 默认 | 12.47 g | 12.4 cm | 10.3 cm |
| DROP09 | 穿门后地面复测 | 调整后 | D435i | 12.82 g | 14.2 cm | 14.8 cm |

调整后，7 轮降落检查全部通过，PX4 高度峰值绝对误差 5.6 至 14.7 cm。接地后 40 ms 的飞控垂向速度绝对值均小于 0.10 m/s。起降台同一航点的高度峰值误差从 1.644 m 降到 0.125 m，接地后反弹上界从 48.6 cm 降至 2.4 cm。原本正常的仓库地面一组从 5.4 cm 变为 5.7 cm。主要改善集中在消除异常尖峰，仍有厘米级的偏差。

DROP05 在上锁后关闭话题时出现一次回调竞态，已让 FAST-LIVO2 在关闭时先等正在执行的发布完成。DROP06 在落地上锁且数据写完后，Gazebo 服务发生段错误。按流程该轮降落通过，仿真清理异常单独保留。核验进程归属后停止残余仿真，DROP09 原条件重跑时降落及清理均正常。单次重跑不能证明 Gazebo 退出问题已根治。

这是少量固定航点实验，未重跑 VLM 导航，也未验证真实起落架、传感器和飞控。原来的 L2、L3 导航成绩保持不变。两台计算机各自通过了 176 项基础、24 项重构和 18 项定位测试，复算的逐轮降落表 SHA-256 一致。

[逐轮完整数据](touchdown.csv) · [PX4 接地窗口](px4-impact.csv) · [冲击与高度对照图](touchdown.png)

* `touchdown.csv` 对两路位姿各自在起始一秒对齐一次，保留后续漂移。降落段从发出降落请求前的 `T2-land` 标记开始，包含记录器停止前的落地阶段。图中零点为机体真值首次到达最终静止高度上方 25 mm 以内。反弹上界取其后 2 秒相对最终高度的最大值，会包含最后几毫米的下降。峰值比力是该零点前后各 150 ms 内，模拟雷达 IMU 的机体向上轴最大绝对值。
* 这次专项将 PX4 高度峰值误差不超过 0.20 m、反弹上界不超过 0.10 m、比力低于 16 g、定位样本覆盖超过 98%、外部融合状态正常、无定位故障和障碍物接触、确认落地上锁作为仿真回归检查。阈值供本次排查使用，未作为真实飞机的安全标准。
* `px4-impact.csv` 前 8 行为此前 L2、L3 的飞控日志，顺序与 [原始逐轮表](trials.csv) 对应，后面按 DROP 编号排列。以仿真真值接近地面后垂向速度首次低于 0.15 m/s 为参考点，记录前后各 35 ms 的机体系 Z 比力，以及前 60 ms 和后 40 ms 的向下速度。ULog 采样和上图的接近时刻不同。

## 接地记录完整性复核

用 `a81e0fc` 的评分代码重新检查 DROP01 至 DROP09。九轮记录的时间覆盖率最低为 99.8454%，定位最大采样间隔为 52 ms。原配置 DROP01 超出阈值，DROP02 通过，调整后的七轮全部通过。原始误差数值和逐轮结论保持不变。[明细表](touchdown.csv)末尾补充覆盖率、最大间隔、全程与降落窗口的完整性标记。

* `matched_fraction` 仅表示收到的估计样本中能对齐到仿真真值的比例。新 `coverage` 以真值首尾时间差为分母，累加相邻匹配样本间隔不超过 150 ms 的时长。人工构造的 10 秒记录在接地前后漏掉 101 个样本，剩余 400 个均可匹配，实际只覆盖 79.6% 的时长，复核判为失败。
* `evidence_ok` 检查真值、导航估计、PX4 反馈的最大间隔均不超过 150 ms，定位健康状态有效且间隔不超过 350 ms。包含窗口首尾的缺口。降落专项还要求 `descent_complete`，单独用降落请求至任务结束的时间复核，至少覆盖首次接地后 1.5 秒。独立 IMU 的接地窗口同样检查两端和中间的间隔。
* 上述限制是本次 Gazebo 采样配置的离线判据。正常导航的任务成功、记录完整性与接地表现分列，便于判断失败原因。

## 复现

按[部署说明](usage.md)准备 Jetson 仿真环境及环境变量，确保没有其他 ROS 会话和实机设备接入。以下命令只使用模拟数据。每次指定新目录，先确认本次已落地和上锁，再停止本次仿真。

```bash
cd ~/UAV-navigation-localization
R="$PHASE2_SITL_INSTALL"
RUN="pad-$(date +%Y%m%d-%H%M%S)"
UAV_LIO_CONTACT=compliant python3 run.py --localization-test landing-pad \
  --platform gazebo --localization fast_livo --imu internal --camera d435i \
  --scene warehouse --seed 241 --policy A --out "$R/$RUN"
grep -q 'landed and disarmed' "$R/$RUN/warehouse/A/clear-left/seed-241/ground.txt" \
  && bash tools/deployment/uav_runtime.sh stop
python3 tools/localization/landing_report.py "$R" "$R/landing-report" "$RUN"
```

* `UAV_LIO_CONTACT=stock` 使用原接触配置。将 `--localization-test landing-pad` 改为 `--localization-test landing` 可复跑仓库地面或 `--scene two_room_backpacks` 穿门后降落。相机可切换 `default` 或 `d435i`。执行前清除旧版环境变量 `UAV_LOC_TEST`。
* 用 `python3 tools/localization/landing_report.py "$R" "$R/landing-report" DROP0{1..9}` 复算本次专项。包含同一落点和相机的两种接触配置时生成对照图。脚本保留原配置的异常结果，新配置不达标时退出码为 1。
* 可选的 ULog 分析需 pyulog。将选定的仿真日志放在单独目录下，用 `python3 tools/localization/impact_ulog.py px4-impact.csv logs/*.ulg` 输出接地窗口数据。
