# CabinLake 静态地形测量与闭环定题

## 数据边界

本工具只在独立评估端运行。场景定位使用 ENU 米，航向从东逆时针为正，单位弧度。粗测范围根据环境与起点范围确定。采集器不读取候选物体、目标标签、目标位置、检测框、任务文本或飞行结果。静态测站由自有 SimpleFlight 和 ExternalPhysicsEngine 实例承载，启动时核查传感器、物理引擎和无 PX4、EGO 进程。只有该夹具使用测站定位。每次闭环飞行另起 AirSim、PX4、MAVROS 和 EGO。

飞行端只接收冻结清单中的起点、飞行高度、航向、稀疏任务点、触发条件、机架高度和受控规划参数。障碍与遮挡条仅给不透明引用。测站原图、位姿、静态地图、旁路、障碍坐标、树干、待见证格和独立评分数据保留在评估端。特别是绕障题只下发障碍后的一个终点，不能把可行旁路变成途经航点。

## 采集、重建与归档

在专用仿真机的工程根目录运行下列命令。不带 `--execute` 时只输出计划。复用目录时核对原计划，跳过已经成功的测站。每轮每站最多尝试两次，失败回执留在 `capture.jsonl`。

~~~sh
python -B -m tools.outdoor.terrain terrain01 --preset pilot --execute
python -B -m tools.outdoor.terrain terrain02 --preset survey --execute
python -B -m tools.outdoor.terrain terrain02 --rebuild
python -B -m tools.outdoor.corridors tiles terrain02
~~~

粗测 80 站，ENU 高 44 m，站距 40 m，东向范围 [−80,320]，北向范围 [−260,60]。每站用校验过的下视相机采集 RGB、重复原生 512² DepthPlanar 和环境语义，同时记录独立激光。镜头模型为光心 (255.5,255.5)，水平视场 90°，轴向深度乘以 [(u−255.5)/256,(v−255.5)/256,1] 后按实测光心与光轴变换到 ENU。保留有效正深度且重复偏差在 4 cm 加 0.5% 内的像素。机架先等位姿稳定，扫描后再暂停渲染采图。雷达记录姿态、时间和原始 FLU 点，位姿或时间未对齐的包不计入地图。

环境语义使用通用地形、路面、建筑、岩石、树木、水体名称模式，单独标定当前进程的渲染颜色。记录未匹配与含混颜色。没有标签的地面仍需独立几何支持。俯视首表面和最低可见深度可能分别是树冠、屋顶、栈道或水下地形，均不自动作地面。每格计不同测站数，单站重复帧只算一票。栅格数组按 [北向行,东向列] 存储，首行为南边，预览图北向朝上。未覆盖高度为 NaN。

在全量主机保留 `plan.json`、`capture.jsonl`、每轮独立夹具的 settings、进程日志、调色板、每站 `measurement.json`、`laser.npz`、各相机 PNG 与 NPZ。每个成功回执存原始文件 SHA256。紧凑复核只传计划、回执、`summary.json`、`atlas.npz` 和预览图，细测另传 `slice.json`、`slice.npz` 与预览。紧凑副本可重放选题，无法替代原始包重放。

## D 细测与高度证据

~~~sh
python -B -m tools.outdoor.corridors stations d1.json --coarse terrain01 --bounds 170 -108 204 -77 --z 3.6
python -B -m tools.outdoor.terrain fine01 --stations d1.json --bounds 170 -108 204 -77 --resolution 0.1 --execute
python -B -m tools.outdoor.corridors fuse fine01 --z 3.6
python -B -m tools.outdoor.corridors stations d2.json --coarse terrain01 --bounds 232 -83 261 -53 --z 3.2 --canopy
python -B -m tools.outdoor.terrain fine02 --stations d2.json --bounds 232 -83 261 -53 --resolution 0.1 --execute
python -B -m tools.outdoor.corridors fuse fine02 --z 3.2
~~~

细测站距约 5 m，独立基线至少 1 m，夹具位于目标机体高度以上 1.25 m。三台水平相机与下视共同取证，站间交错航向。仅当高冠下另有较低雷达回波时，`--canopy` 才允许静态相机尝试冠下观测。相机测站和起飞点分别判定。

水平栅格 0.1 m，机体高度及上下 0.2、0.4、0.6 m 共七层。每层至少一站在有效深度表面前看见该格，中心层至少两站。深度图先取 3×3 局部最小值，需比待验位置的光轴距离远 0.12 m。任一层出现实测表面或回波均占据候选平面，缺证不清空。按距未知或障碍的欧氏距离减半格对角线估计余量，路线每 5 cm 检查一次。该离散估计只用于筛选试题，不保证飞行安全。

起飞点要求 1.25 m 半径内至少 90% 有俯视观测，0.85 m 核心连续，至少五格地面雷达支持，坡度≤0.15，平面残差 P95≤0.12 m 且核心最大≤0.20 m。按本场景开机高度排除 ENU 地面不在 [−1.8,0.2] 或离地高度不在 [1.5,20] 的点。排除核心内已标树、水、建筑或岩石和抬高回波。真实起飞还必须通过开机落稳、上升接触和起点姿态独立检查。

实测细扫第一片透缝栈道有 60/60 站、120 个对齐包，起飞核 0 个。第二片 48/48 站、96 个对齐包、122 个候选起点、11 个有语义和竖直支撑的树干。树干最近邻的最小、中位和最大间距约 5.16、5.43、7.96 m。林间定义按该 D 观测确定。以上为静态调查结果。

## 冻结与核验

~~~sh
python -B -m tools.outdoor.corridors design fine01 fine02 --mount-z .39 --horizon 2.0 --split D --count 1 --out D
python -B -m tools.outdoor.corridors verify D fine01 fine02
python -B -m tools.outdoor.corridors verify D fine01 fine02 --raw
~~~

不带 `--out` 只做覆盖检查。输出目录须为新目录。用种子 67931 对每片每 1.2 m 候选格中至多 160 个起点和 16 个航向进行几何筛选，再分层抽取。同组限制起点、终点、逆向重复及复用硬障碍、树干或遮挡条。清单为规范化 JSON 字节，独立证据在 `witnesses.json`，抽样、来源与 SHA256 在 `design.json`。飞行前另存三者摘要。核验时按相同顺序提供原测区与排除清单。默认逐层重建掩码并重放完整选题，`--raw` 还校验原始回执、重建地图和机体高度切片。

| 分类 | 预先固定的试题条件 |
| --- | --- |
| 直线 | 12、16、20 或 24 m，单任务终点 |
| 折线 | 4.5 m 后转 90°，第二腿 6.5 m |
| 真实绕障 | 9 至 18 m 直达弦被实体穿过，两端各留至少 2.7 m。中心实测深度、两站近邻同层深度和雷达相符，左右 0.10 m 亦有支撑。另见证至少 0.8 m 余量的旁路 |
| 林间 | 两对不同树干构成有序线段，单侧横距 0.8 至 4 m，两侧投影总宽 1.8 至 7 m，沿程错位≤2 m。真实树间连线交点间隔≥2.5 m。每棵需多站树语义、中心实体和至少四层实测跨越 0.8 m |
| 未知 | 在折线第二腿取相隔 0.2 m 的三点，中心距起点 3.5 至 7 m。按实际雷达架高计算三条初始射线，均需独立实测遮挡。只有飞行时地图能证明真实未知和后来观测 |
| 动态改目标 | 原目标前方 9 m，估计累计路程 3.6 m 触发，改向前进 3.5 m、侧移 6 m 的终点，两段余量至少 1 m。记录实际运动中触发和撤销旧命令，不能解释为移动障碍物 |

留出 H 在 D 配置锁定后单独采集和冻结，使用新细测区和所有开发清单，包含预热探针。几何工具不读取留出飞行结果。下例中的目录名由独立执行者指定。

~~~sh
python -B -m tools.outdoor.corridors design H1 H2 H3 H4 --split H --count 4 --mount-z .39 --horizon 2.0 --exclude D/manifest.json probes/manifest.json --out H
python -B -m tools.outdoor.corridors verify H H1 H2 H3 H4 --exclude D/manifest.json probes/manifest.json --raw
~~~

H 每类至少 4 条共至少 24 条。H 细测区与已提供的 D 细测区间隔至少 2 m，另以 0.25 m 采样排除距 D 任务折线不足 8.25 m 的走廊。至少提供一份带相邻 `design.json` 的开发清单。采集缺站、类别不足或交叉泄漏时不能写出 H 清单。独立执行者负责完整提供所有开发清单。几何清单的通过不表示实际完成、无碰撞、未知区安全或规划器已看到障碍，这些须分别复核。

## 可选的林间补选

仅在 H 设计时显式给出 `--forest-supplement` 才启用。主测区先按原有采样、抽取和洗牌顺序生成全部路线。补选从同一指定种子另起随机序列，按缺口向末尾追加林间项。原候选、原行号、原见证及其他类别的配额均保持。D 不接受此开关。需要附加静态测区时，按固定顺序放入 `--forest-extra`，不混入主测区位置参数。

~~~sh
python -B -m tools.outdoor.corridors design H1 H2 H3 H4 H5 H6 --split H --count 4 --mount-z .39 --horizon 2.0 --forest-supplement --forest-extra H7 H8 H9 --exclude D/manifest.json D2/manifest.json probes/manifest.json video/manifest.json
python -B -m tools.outdoor.corridors verify H H1 H2 H3 H4 H5 H6 --forest-extra H7 H8 H9 --exclude D/manifest.json D2/manifest.json probes/manifest.json video/manifest.json --raw
~~~

第一行只检查静态覆盖。独立执行者确认够额后才在相同参数后加 `--out H` 冻结到新目录。第二行重放已冻结设计，开关取自 `design.json`，主测区、附加测区和排除清单均要按原序提供。有原档时用 `--raw` 重建每片测区，包括没有入选路线的附加测区。紧凑栅格只能做初查，不能替代原档重建。

1. 附加测区只生成林间候选，先走每片至多 160 个原始起点、16 个航向的常规网格。采集完整性、测区隔离和哈希要求与主测区一致。
2. 仍有缺口时按主测区、附加测区的输入顺序补查。每隔 0.25° 投影实测树干，在 18 m 最长弦末端相邻角度间距小于一格。两对树干须互不复用。由两对的横距、沿程错位、端部留距和交点间隔共同限制航向及起点范围，在其中枚举 0.1 m 格心。预筛只能排除不合格位置。起点净空仍须至少 1.1 m，并重新通过 `plane_fit`。最终路线由原 `Patch.candidates` 逐 0.05 m 查净空并生成实测树干见证。
3. 每条补充路线均对照全部已选路线和开发走廊。树干按水平位置排重，跨高度且测区重叠时最小树心间距由 0.8 m 增至 1.8 m。同一航线换高度也不能重复入选。任何类别不足均拒绝写出 H。

`design.json` 中 `forest_supplement` 分列原候选数、原选中行数、附加测区数、常规和细枚举的候选及入选数。`sources` 中附加测区标为 `forest_only`。细枚举在够额时结束，已复用的树组不重复展开，因此其候选数仅统计实际送交独立性审查的提案。

`python -B -m unittest tests.outdoor.test_forest_supplement` 使用合成地形。可将 `UAV_FOREST_STATIC_AUDIT` 指向独立静态审计目录，追加六片紧凑栅格与四份开发排除清单的内存重放。测试不写出任何实测路线。
