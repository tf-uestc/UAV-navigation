# 在 Jetson 上复现定位和 Gazebo 导航

**降落专项更新**　FAST-LIVO2 仿真默认使用带接触阻尼的独立 Iris 模型。复现旧版 16 轮中的 L2、L3 时，在命令前加 `UAV_LIO_CONTACT=stock`。测试新版本或运行降落专项时参考[接地高度偏差与复测](touchdown.md)。这项调整不启用图像定位。

从 `feat/refactor@af47dce` 新建 `feat/localization`，分别检出到独立的 Git 工作树。保留同一套场景、A 至 G 策略和终点判据。全部飞行测试都在 Gazebo 中进行，对比实验只使用 A。AirSim 与 UAV-ON 不读取这套定位参数。

## 1. 先预览，再启动

在 Windows 从本仓库根目录执行下列命令。预览不会启动 ROS 或调用模型。

```powershell
python run.py --platform gazebo --scene warehouse --policy A --localization mavros --dry-run
python run.py --platform gazebo --scene two_room_backpacks --policy A --localization fast_livo --camera d435i --dry-run
python run.py --platform real --localization fast_livo --camera d435i --check-only --dry-run
```

本次 Jetson 安装位于 `~/UAV-navigation-localization`。下列命令都在 Jetson 的新终端中执行。原有运行环境和原工作树不必切换分支。先确认本机没有实机 ROS、串口桥和其他仿真会话。不要在实机飞行环境中启动这组脚本。

```bash
cd ~/UAV-navigation-localization
export PHASE2_SITL_INSTALL="$HOME/.local/share/uav-sim/localization"
export UAV_RUNTIME_CONFIG="$PHASE2_SITL_INSTALL/runtime.env" UAV_GUI=0
bash tools/deployment/uav_runtime.sh check
```

新机器需要先按[原部署说明](../deployment/)准备 ROS Noetic、Gazebo Classic 11、PX4 v1.14.0 SITL、MAVROS、OpenNI、EGO-Planner、脚本使用的 Python 依赖和本机 OpenGL 显示环境。本次使用已有的 Jetson 原生渲染环境。仅克隆本仓库不足以启动仿真。以下两个前置目录独立于 Git。

* `SITL_BASE` 默认是 `~/.local/share/uav-sim`。其中的 `runtime.env` 要能定位 PX4、EGO、渲染设置和项目私有的模型配置文件。
* `LIVOX_WORKSPACE` 默认是 `~/UAV_control`。需要已编译的 ROS1 `livox_ros_driver2` 消息头、Python 消息及 `devel/lib/fast_livo/fastlivo_mapping`。本次所用版本带有 `/LIVO2/imu_propagate` 高频输出，且包含 `src/FAST-LIVO2/config/mid360_d435i.yaml` 与 `camera_pinhole.yaml`。检查配置字段后再换用其他版本。不要在当前 shell 加载实机驱动或控制节点。

首次使用新的独立安装目录，或修改插件和 `ws/` 下的程序后，先在相同 shell 中执行以下命令。

```bash
export SITL_BASE="$HOME/.local/share/uav-sim"
export LIVOX_WORKSPACE="$HOME/UAV_control"
bash tools/localization/build.sh
bash tools/deployment/uav_runtime.sh check
```

构建使用现有工作区并安装到独立前缀，首次下载 [Livox 官方 MID-360 发射方向表](https://github.com/Livox-SDK/livox_laser_simulation/blob/main/scan_mode/mid360.csv)。启动时校验 SHA-256，不匹配会拒绝启动。离线可先将相同版本的文件放入 `$PHASE2_SITL_INSTALL/scan.csv`。运行时在独立目录中生成 SDF、PX4 根目录和参数，不改原 PX4 或 FAST-LIVO2 源码。

## 2. 无模型的飞行验收

无需雷达录包。录包指将传感器消息连同时间戳保存成 rosbag 以便重放。在本流程中，Gazebo 在线产生每个传感器的消息。先做这一步，确认七项动作与最终落地。每次使用新输出目录。

```bash
Q="$PHASE2_SITL_INSTALL/qualification-$(date +%Y%m%d-%H%M%S)"
python3 run.py --platform gazebo --localization fast_livo --localization-test sequence \
  --camera d435i --imu internal --scene two_room_backpacks --policy A --seed 241 --out "$Q"
D="$Q/two_room_backpacks/A/clear-left/seed-241"
cat "$D/run/flight.json"
cat "$D/ground.txt"
bash tools/deployment/uav_runtime.sh status
```

检查 `passed` 和 `grounded` 均为 true、`ground.txt` 有落地上锁记录、`physics-contacts.json` 通过、`run/views.json` 有八帧。降落未确认时保留执行器，查看 `launch.log`、`trial.log` 和运行状态。正常结束后可以用 `bash tools/deployment/uav_runtime.sh stop` 停止本次仿真。未使用模型的测试不需要读取 VLM 密钥。

专项用例必须显式传入 `--localization-test`，也可先加 `--dry-run` 核对用例名称、检测器关闭和调用预算 0。支持 `sequence`（双房间七项连续动作）、`landing`（穿门后或仓库地面降落）、`landing-pad`（起降台降落）。固定使用 `fast_livo`、内置 IMU、策略 A、左布局、clear、种子 241 和单轮。若旧终端设置过 `UAV_LOC_TEST`，先执行 `unset UAV_LOC_TEST`。残留的非空值包括 `0` 和 `false` 都会在启动前报错，避免误跑轨迹或意外调用模型。

## 3. 完整导航

默认不传定位参数时沿用原链路。导航实验会使用运行环境中配置的 VLM，可能产生 API 费用。以下只执行一轮，不传 `--mirror` 会使用左布局。将 `--scene` 改成 `warehouse` 可测仓库。

```bash
python3 run.py --platform gazebo --localization fast_livo --camera d435i \
  --policy A --scene two_room_backpacks --seed 241 --call-limit 32 \
  --out "$PHASE2_SITL_INSTALL/demo-$(date +%Y%m%d-%H%M%S)"
```

| 用途 | 参数 | 给规划与感知的位姿 | 相机 |
|---|---|---|---|
| 原接口 | `--localization legacy` | MAVROS 直接提供 | 原 RGB-D |
| 验证接口 | `--localization mavros` | MAVROS 经过统一桥 | 原 RGB-D |
| 雷达惯性 | `--localization fast_livo` | FAST-LIVO2 的 LIO | 原 RGB-D |
| 雷达与新相机 | `--localization fast_livo --camera d435i` | 同一套 LIO | D435i 等效 RGB-D |

正式 L0 基线在完全未改动的 `af47dce` 上运行。新分支的 `legacy` 用于兼容，仅选择参数不能替代冻结原代码的做法。`--imu internal` 使用雷达内置 IMU 的模拟数据。`--imu fcu` 是预留的飞控 IMU 输入，使用不同的外参，未计入本次结果。

若需检查仿真数据流，在任务运行期间另开一个 Jetson 终端，执行下面的只读采样。它会观察 5 秒，输出各话题的频率、时间戳间隔和订阅节点。

```bash
cd ~/UAV-navigation-localization
source /opt/ros/noetic/setup.bash
export PYTHONPATH="$HOME/UAV_control/devel/lib/python3/dist-packages:$PYTHONPATH"
export ROS_MASTER_URI=http://127.0.0.1:11311 ROS_IP=127.0.0.1
/usr/bin/python3 tools/localization/audit_topics.py
```

## 4. 复跑对比和评分

先停止本次已落地的仿真，检查没有其他占用者。L0 的 `PHASE2_SITL_INSTALL` 必须指向已经独立安装的 `af47dce`，L1 至 L3 指向本分支。四组总计 16 轮，每轮最多 32 次模型请求。脚本不会覆盖已有目录，也不会把没生成证据的启动失败当作任务失败。

```bash
R="$PHASE2_SITL_INSTALL/matrix-$(date +%Y%m%d-%H%M%S)"
mkdir -p "$R"
PHASE2_SITL_INSTALL="$HOME/.local/share/uav-sim/refactor-af47dce" \
  bash tools/localization/matrix.sh L0 "$R/L0" >"$R/L0.log" 2>&1
for g in L1 L2 L3; do
  bash tools/localization/matrix.sh "$g" "$R/$g" >"$R/$g.log" 2>&1 || break
done
```

检查每个日志末尾的 `complete` 标记。目录内的 `commit`、每轮源码指纹、`run/flight.json`、`provider.jsonl`、`ground.txt`、接触记录和双房间 `grade.json` 共同构成证据。原始数据和环境文件不提交 Git。将四个组目录及其同层日志放在同一个目录后，可用 Python、NumPy 和 OpenCV 离线生成汇总。可单独指定 `--groups L0 L1` 检查中间结果。

```bash
python3 tools/localization/evaluate.py "$R" "$R/report"
python3 tools/localization/evaluate.py "$(dirname "$Q")" "$R/quality" \
  --qualification "$(basename "$Q")" --groups
```

本次 Jetson 上的验证编号为 `T06`，同层还有 `L0` 至 `L3`。在 Windows 的本地工作树中，使用已有离线环境可重建本轮图表。

```powershell
& ..\uav-on\.venv\Scripts\python.exe tools/localization/evaluate.py ../jetson-localization-results test-results/localization --qualification T06
```

### 在同一个版本上回归 8 轮

只需检查四条链路时，可让所有组共用当前工作树，按组各运行仓库和双房间左布局一次。这里 L0 表示新版的兼容入口。历史基线仍使用上文冻结版本。先确认本次安装、空闲状态与模型配置，使用新的输出目录。

```bash
R="$PHASE2_SITL_INSTALL/regression-$(date +%Y%m%d-%H%M%S)"
mkdir -m 700 "$R"
unset UAV_LOC_TEST UAV_LIO_CONTACT
for g in L0 L1 L2 L3; do
  bash tools/localization/matrix.sh "$g" "$R/$g" --left-only >"$R/$g.log" 2>&1 || break
done
python3 tools/localization/evaluate.py "$R" "$R/report" --left-only
```

每组日志应有 `complete`。脚本在每轮结束后检查落地上锁、任务文件、碰撞记录和模型调用记录。评分表中 `success` 沿用原任务判据。定位记录另查 `evidence_ok`、`coverage`、`fault`，雷达组还需核对 `xyz_all_air_samples`。L0 沿用原有记录方式，缺少高频定位评估时相应字段留空。时间连续性与[降落专项检查](touchdown.md)采用同一规则。

## 5. 位姿、外参与时钟

1. [rig.yaml](../../configs/localization/rig.yaml) 的安装位姿为父系下的传感器位置与滚转、俯仰、偏航，单位为米和弧度。机体为前、左、上，局部地图为东、北、上，相机光学系为右、下、前。统一输出 `/uav/localization/odom` 是带采样时刻的 `nav_msgs/Odometry`，位姿属于 map，速度属于 base_link。该桥在新模式下独占 map 到 base_link 的 TF。
2. 雷达测到的是各个表面的点。仿真插件按真实扫描方向表每四组保留一组四通道光束，约 5 万条射线每秒，在 Gazebo 碰撞几何上逐束求交。物理步为 4 ms，扫描周期为 100 ms。保留逐点时间偏移，加入测距和惯性噪声。未复现材质反射、多径、真实时间漂移或每束之间的连续运动。
3. 从同一套安装位姿生成仿真模型、雷达到 IMU、雷达到相机的外参。默认使用模拟雷达与内置 IMU 同心、滚转 π 的安装假设，便于无天花板的房间观测地面。禁止直接当作实机外参。D435i 等效模型使用 640×480、15 Hz、87° 水平视场、0.28 至 10 m 裁剪范围，并生成独立 IMU。启动时校验同时间戳 RGB、深度和实际相机内参。它未模拟双目匹配、孔洞或完整相机驱动。
4. FAST-LIVO2 实际接收 `/uav/sim/mid360/lidar` 和 `/uav/sim/mid360/imu`，采用激光惯性模式，关闭图像更新。相机供建图和语义识别，未参与定位。桥读取 `/aft_mapped_to_init` 检查更新，并从 `/LIVO2/imu_propagate` 取高频位姿和速度。用一次静止的 MAVROS 位姿对齐，减去安装偏移和旋转带来的杆臂速度，随后不再用 MAVROS 连续纠偏。
5. 统一位姿用于相机 TF、三维反投影、语义地图、任务判断和 EGO-Planner。仿真飞行执行器仍从 MAVROS 读取飞控真实反馈。外部位姿经 `/mavros/vision_pose/pose` 送入独立的 PX4 SITL，启动时启用外部三轴位置融合，以外部高度为基准。在地面确认融合后退出模拟 GPS 融合，再确认融合标志后才开始任务。保留 IMU、气压计、航向和飞控原有保护。参数含义参见 [PX4 v1.14 外部观测融合说明](https://docs.px4.io/v1.14/en/advanced_config/tuning_the_ecl_ekf#external-vision-system)。
6. 时钟倒退、跳变、非有限值、过期输入或定位中断会阻断导航，故障保持到下次初始化。飞控反馈仍正常且持有控制权时，执行器撤销运动并请求降落。无自动切回 GPS 或继续沿旧轨迹飞行的逻辑。定位算法不读取 Gazebo 真值，真值只用于仿真环境管理和独立评分。

## 6. 将来如何换实机

实机只支持只读检查。启动前由操作者准备好真实设备话题和已经运行的定位节点。核对 [real.yaml](../../configs/localization/real.yaml) 的话题名，两个安装位姿默认留空，不能用仿真参数代替测量。只读命令检查连续两条消息的时间戳、坐标系和位置数据。外参未填写时不会输出机体位姿。这个检查不验证跨传感器标定、控制权或飞行安全。

```bash
python3 run.py --platform real --localization fast_livo --camera d435i --check-only
```

实机入口不会启动驱动、设飞控参数、发布位姿或解锁。后续需在静止台架验证安装方向、时钟同步、距离单位和里程计退化，再用实测记录对照，单独验收飞控接入与失效保护。
