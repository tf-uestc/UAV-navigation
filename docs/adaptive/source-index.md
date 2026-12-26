# 调研原始出处与复查入口

2026 年 12 月 26 日按文章标题、任务与实现三类检索。检索词包括 UAV ObjectNav、semantic frontier、next best view、uncertainty、goal verification、open vocabulary、scene graph、active SLAM 以及 AerialVLN。按任务是否一致、能否在已记录的 RGB-D 上检查、计算开销、可分离的机制筛选。28 篇初筛中 15 篇查阅正文方法、实验与可用补充材料，其中 5 篇细拆。题名、全部作者、首次提交年、刊会依据、入口及迁移决策列于[完整矩阵](literature.csv)。以作者或会议信息确认的发表状态为准，未明确确认者只标明本次所据版本。空链接表示未核验。作者报告的数字未独立复现。

|工作|原文|发表依据|机制与阅读结论|
|---|---|---|---|
|UAV-ON · 重点|[Jianqiang Xiao 等，2025](https://arxiv.org/abs/2508.00288)|[ACM MM 2025（作者标注接收）](https://arxiv.org/abs/2508.00288)|四向 RGB-D 与目标描述，AOA 将视觉、深度和历史转换为动作。保持 1.0 评分和动作，另计到达未停；复现评价低，重建全量环境高|
|UAV-ON 2.0 · 精读|[Jianqiang Xiao 等，2026](https://arxiv.org/abs/2612.01021)|[预印本 2026](https://arxiv.org/abs/2612.01021)|统一航点执行器，静态、遮挡和移动目标，判别到达与安全到达。拆开执行、进入和停止，量纲不能套回 1.0；诊断低，移植高|
|VLFM · 重点|[Naoki Yokoyama 等，2023](https://arxiv.org/abs/2312.03275)|[ICRA 2024](https://naoki.io/vlfm/)|深度遮挡裁剪的语言价值图，前沿排序和独立目标确认。用局部语义证据替代额外 BLIP-2 前向；中|
|FUEL · 重点|[Boyu Zhou 等，2020](https://arxiv.org/abs/2010.11561)|[IEEE RA-L（作者标注接收）](https://arxiv.org/abs/2010.11561)|增量维护前沿簇，先安排访问顺序，再细化视点与轨迹。缓存未访分支并重检可达性，完整三维求解较重；中|
|FSMP · 精读|[Shiyong Zhang 等，2025](https://arxiv.org/abs/2502.20707)|[IEEE TIM（作者标注接收）](https://arxiv.org/abs/2502.20707)|传感器视场前沿、增量路网与体素收益上界剪枝。退化时用已知区域采样补充，三维体素不可用二值地图代替；中|
|ESC · 精读|[Kaiwen Zhou 等，2023](https://arxiv.org/abs/2301.13166)|[ICML 2023](https://proceedings.mlr.press/v202/zhou23r.html)|物体和房间常识与几何距离形成软约束。室外要限制室内共现先验，语义只能加分；中|
|Active Neural SLAM · 精读|[Devendra Singh Chaplot 等，2020](https://arxiv.org/abs/2004.05155)|[ICLR 2020](https://arxiv.org/abs/2004.05155)|学习地图更新、全局选点和局部到达。任务分层及覆盖率；低，重训高|
|SemExp · 精读|[Devendra Singh Chaplot 等，2020](https://arxiv.org/abs/2007.00643)|[NeurIPS 2020](https://arxiv.org/abs/2007.00643)|有语义的俯视图，RL 长程目标和局部最短路。分离识别与探索，两种场景尺度分开；中|
|CoW · 筛选|[Samir Yitzhak Gadre 等，2022](https://arxiv.org/abs/2203.10421)|[CVPR 2023](https://openaccess.thecvf.com/content/CVPR2023/papers/Gadre_CoWs_on_Pasture_Baselines_and_Benchmarks_for_Language-Driven_Zero-Shot_Object_CVPR_2023_paper.pdf)|预训练视觉语言模型定位和独立探索。验证同类干扰与描述属性；中|
|ZSON · 筛选|[Arjun Majumdar 等，2022](https://arxiv.org/abs/2206.12403)|[NeurIPS 2022](https://proceedings.neurips.cc/paper_files/paper/2022/hash/d0b8f0c8f79d3a621af945cafb669f4b-Abstract-Conference.html)|图像语义嵌入训练，测试时替换为语言目标。作为需要训练的对照；高|
|GOAT · 筛选|[Matthew Chang 等，2023](https://arxiv.org/abs/2311.06430)|[RSS 2024](https://matthewchang.github.io/)|跨任务空间记忆和多种目标输入。对同一回合的实例关联有用，当前各任务必须重置；中|
|SG-Nav · 重点|[Hang Yin 等，2024](https://arxiv.org/abs/2410.08189)|[NeurIPS 2024](https://arxiv.org/abs/2410.08189)|在线层次场景图、子图推理和复感知。保留有限次复核和撤回；中，整图推理高|
|VoroNav · 精读|[Pengying Wu 等，2024](https://arxiv.org/abs/2401.02695)|[ICML 2024](https://proceedings.mlr.press/v235/wu24u.html)|稀疏 Voronoi 导航图、备选路线语义和局部控制。瓶颈处区分多个出口，不直接套室内拓扑；中|
|UniGoal · 精读|[Hang Yin 等，2025](https://arxiv.org/abs/2503.10630)|[CVPR 2025](https://openaccess.thecvf.com/content/CVPR2025/papers/Yin_UniGoal_Towards_Universal_Zero-shot_Goal-oriented_Navigation_CVPR_2025_paper.pdf)|目标图与场景图分阶段匹配、校正与验证。无匹配到待确认的显式状态；中|
|PONI · 精读|[Santhosh Kumar Ramakrishnan 等，2022](https://arxiv.org/abs/2201.10029)|[CVPR 2022](https://arxiv.org/abs/2201.10029)|从地图学习面积势与物体势，选最大前沿潜力。几何收益和目标倾向分列；低，重训高|
|L3MVN · 筛选|[Bangguo Yu 等，2023](https://arxiv.org/abs/2304.05501)|[IROS 2023](https://arxiv.org/abs/2304.05501)|语言常识给视觉目标探索选方向。比较语义权重与纯几何；中|
|FPAS · 筛选|[Jinwoo Choi 等，2026](https://arxiv.org/abs/2606.22838)|[IROS 2026（作者标注）](https://arxiv.org/abs/2606.22838)|目标导向的前沿选择与自适应采样。回退分支与局部前进分开；中|
|ImagineNav · 筛选|[Xinxin Zhao 等，2024](https://arxiv.org/abs/2410.09874)|[本次据预印本](https://arxiv.org/abs/2410.09874)|用场景想象辅助视点选择。当前禁止用未观测图冒充已见事实；高|
|NavGPT-2 · 筛选|[Gengze Zhou 等，2024](https://arxiv.org/abs/2407.12366)|[ECCV 2024](https://arxiv.org/abs/2407.12366)|语言推理和导航感知结合。借鉴动作与文字解耦，路线跟随不同于目标搜索；高|
|LFG · 精读|[Dhruv Shah 等，2023](https://arxiv.org/abs/2310.10103)|[CoRL 2023](https://proceedings.mlr.press/v229/shah23c.html)|语言正负偏好与距离形成搜索启发项。保留独立搜索与可解释偏好；低，重复采样成本高|
|HomeRobot · 筛选|[Sriram Yenamandra 等，2023](https://arxiv.org/abs/2306.11565)|[CoRL 2023](https://proceedings.mlr.press/v229/yenamandra23a.html)|开放词汇导航、抓取与放置解耦。阶段失败诊断，抓取超出范围；低|
|RACER · 筛选|[Boyu Zhou 等，2022](https://arxiv.org/abs/2209.08533)|[IEEE T-RO](https://github.com/Robotics-STAR-Lab/RACER/blob/main/README.md)|分布式区域分配与覆盖路径优化。本研究单机，暂只考虑重复覆盖；高|
|I-FBE · 重点|[Utkarsh Bajpai 等，2025](https://arxiv.org/abs/2506.13367)|[ECMR 2025](https://arxiv.org/abs/2506.13367)|提示词集合的均值方差与主动前沿选择。用估计误差触发复核，不额外采样海量 Prompt；中|
|RAVEN · 筛选|[Xinyi Chen 等，2026](https://arxiv.org/abs/2610.37111)|[T-RO 有条件接收（作者标注）](https://arxiv.org/abs/2610.37111)|定位不确定性下的主动视觉 SLAM。保留位姿质量接口，当前不改变定位器；高|
|AerialVLN · 筛选|[Shubo Liu 等，2023](https://arxiv.org/abs/2308.06735)|[ICCV 2023](https://arxiv.org/abs/2308.06735)|空中多高度路线与自然语言引导。检查高度和坐标变换，任务与 ObjectNav 有别；低|
|HM3D-OVON · 筛选|[Naoki Yokoyama 等，2024](https://arxiv.org/abs/2409.14296)|[本次据预印本](https://arxiv.org/abs/2409.14296)|开放词汇物体目标及泛化划分。按物体类别与新颖性分层；低|
|OSG Navigator · 筛选|[Joel Loo 等，2025](https://arxiv.org/abs/2508.04678)|[IJRR（作者条目和 DOI）](https://arxiv.org/abs/2508.04678)|开放场景图作为长程空间记忆。世界坐标实例记忆与有界更新；中|
|CLOSER · 精读|[Pengying Wu 等，2026](https://arxiv.org/abs/2610.28476)|[预印本 2026](https://arxiv.org/abs/2610.28476)|视角去重、三态核验和证据不足时的主动取景。借鉴拒绝、待证、确认，保留独立验证；中，完整训练高|

## 实际读过的上游实现

以下链接指向作者仓库的具体文件，记录 GitHub 接口返回的文件 blob SHA，便于分支移动后比对。没有将上游源码、权重或论文全文并入项目。

|文件|核对点|文件 SHA|
|---|---|---|
|[classify_metric.py](https://github.com/iLearn-Lab/ACMMM25-UAV_ON/blob/91068321ddb10fdab1db977777fa3d787466b0d1/utils/classify_metric.py)|作者聚合评分，DTS 和 SPL，72–135 行|`330020331d011f3c133cc0ab3a75ad3fe498f798`|
|[README.md](https://github.com/iLearn-Lab/ACMMM25-UAV_ON/blob/main/README.md)|仓库公告，环境异常与出生点|`bcfd4ebfa29a80373b543666c028c453f8ac0570`|
|[itm_policy.py](https://github.com/rai-opensource/vlfm/blob/main/vlfm/policy/itm_policy.py)|维持旧前沿与循环检查，92–147 行|`878a1243e0a11e2376545a1a587c9d25dba97813`|
|[value_map.py](https://github.com/rai-opensource/vlfm/blob/main/vlfm/mapping/value_map.py)|方向权重与融合开关，349、401 行|`01c5d3dce2e4d6f4cce96f72f186dc8e023fda85`|
|[frontier_finder.cpp](https://github.com/HKUST-Aerial-Robotics/FUEL/blob/main/fuel_planner/active_perception/src/frontier_finder.cpp)|前沿更新、分裂与视点采样，54、166、662 行|`5f912a5b057fc566ceeb4b3f8a7ca5f4f6e309fc`|
|[fast_exploration_manager.cpp](https://github.com/HKUST-Aerial-Robotics/FUEL/blob/main/fuel_planner/exploration_manager/src/fast_exploration_manager.cpp)|全局巡回与局部细化，88–160 行|`081e4eba08862c985933dc540b168f065b1122de`|
|[main.py](https://github.com/devendrachaplot/Object-Goal-Navigation/blob/master/main.py)|目标类别、全局动作到局部目标图，285–322 行|`437c8adbffb8b2df578b955617211a44ce3c75cc`|
|[SG_Nav.py](https://github.com/bagh2178/SG-Nav/blob/main/SG_Nav.py)|网格前沿、路径距离与图评分，538–568 行|`9a07694c795949948da100cccb2f206c5645c91c`|

注意两处复现陷阱。VLFM 的论文做了置信度加权实验，当前 value_map.py 构造器也提供最大置信度分支。实际生效逻辑要连同调用方配置核对。UAV-ON 作者在仓库说明中提示了 CityPark、BrushifyRoad 的近常数深度，Slum 的雾效和 DownTown 部分表面深度问题。后续跨场景主试验应预检几何，日志单列环境失败，不以静默换起点替代同条件比较。
