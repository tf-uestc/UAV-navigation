# 从“建议去哪”到“下一步确实能走” · 探索导航文献调研

2026-12-26｜检索词覆盖 aerial object goal navigation、open vocabulary frontier、semantic exploration、next best view、uncertainty、verification、UAV planning，并由引文追溯早期建图方法。以论文原稿、作者项目页和代码为依据。按观测匹配度、能否拆分验证及嵌入式代价筛查 28 篇。15 篇进一步查看方法、实验和可用附录，其中 5 篇拆解至实现路线。详见[比较矩阵](literature.csv)和[原文、发表证据与代码定位](source-index.md)。年份按首发，发表状态按可核对来源，作者标注接收和预印本单列。未列项目页表示未核实独立页面。硬件是论文使用的配置，不能推导最低需求。

## 研究判断

A4 把目标判断和下一站建议放在同一次推理里。视觉模型不能确定目标时，几何上可能仍有安全、信息量大的行动。把语义偏好降为可拒绝的软信号，先在现有动作集合中筛出已知可行路径，再在这批路径上比较增益、重复和置信度。这一选择可以用存档推理和几何验证，改提示词或换大模型则需要重新推理。另一条独立问题是到达后能否正确停止，不能用更宽松的停止代替验证。

## 五项可直接影响设计的工作

### UAV-ON · UAV-ON: A Benchmark for Open-World Object Goal Navigation with Aerial Agents

Jianqiang Xiao, Yuexuan Sun, Yixin Shao, Boxi Gan, Rongqiang Liu, Yanjin Wu, Weili Guan, Xiang Deng，2025 年首次公开，ACM MM 2025（作者标注接收）。[论文](https://arxiv.org/abs/2508.00288) · [项目](https://github.com/iLearn-Lab/ACMMM25-UAV_ON) · [代码](https://github.com/iLearn-Lab/ACMMM25-UAV_ON)

**基准约束。** 输入为目标描述以及前、左、右、下同步 RGB-D。五种平移、两向偏航和 Stop 构成动作类型，参数可变。论文 AOA-F 固定步幅，AOA-V 允许模型给幅值。AOA 用 Qwen-VL 将图像变成描述，深度按 3×3 区域取最小值，最近十步位置和偏航作为记忆交给 GPT-4o-mini 决策。这个基线没有 A4 的显式可达栅格与前沿集合。目标接近和 Stop 依赖模型，评测用 20 m 范围和碰撞等条件。SR 要求正确结束，OSR 衡量途中机会，SPL 按路径效率折扣成功。实际代码按原版本评分器，不能给回放补发成功。[§4、表 2、附录 C](https://arxiv.org/pdf/2508.00288#page=8)

14 个环境共 1,000 个任务的 AOA-F 得到 SR 7.30%、OSR 17.50%、DTS 48.37 m、SPL 4.06%。附录用理想条件下的覆盖检验 150 步预算，不能据此认为模型会有效利用预算。无需本项目另行训练，但原测试需要场景渲染、视觉和语言推理，论文没有可照搬的 Jetson 性能保证。保留现有离散执行器、核算转向和验证消耗难度低。把全场景渲染搬上 ARM 难度高。本项目单场景不与总榜做大小比较。

### VLFM · VLFM: Vision-Language Frontier Maps for Zero-Shot Semantic Navigation

Naoki Yokoyama, Sehoon Ha, Dhruv Batra, Jiuguang Wang, Bernadette Bucher，2023 年首次公开，ICRA 2024。[论文](https://arxiv.org/abs/2312.03275) · [项目](https://naoki.io/vlfm/) · [代码](https://github.com/rai-opensource/vlfm)

**语义的空间支撑。** 深度投影更新占据图和可见扇区，BLIP-2 图文匹配给当前视野语言分值。以相对光轴角 θ 和水平视场 F 计算 cos²(πθ/F)，遮挡后的区域不更新。历史值和新值按置信度融合，再在可探索边界附近取价值，交给 PointNav。识别到目标时改用独立检测和目标地图。代码包含保留旧前沿、检查潜在循环和不同融合开关，不能把正文的加权消融与任一仓库默认值直接等同。[方法、表 I 及消融](https://arxiv.org/pdf/2312.03275)

HM3D 零样本 SR 52.5%、SPL 30.4%。零样本指目标导航泛化，底层 DD-PPO 策略仍有训练，使用四张 GPU、每卡 64 个工作进程。Spot 实验另有带 16 GB RTX 4090 Max-Q 的电脑。A4 已有候选偏好，可以先用软权重和历史支持度衰减，成本低。重建像素级开放词汇价值图需新模型，旧回复也没有未拍方向的价值，难度高。切勿把单个候选被偏好解释为整个扇区内存在目标。

### FUEL · FUEL: Fast UAV Exploration using Incremental Frontier Structure and Hierarchical Planning

Boyu Zhou, Yichen Zhang, Xinyi Chen, Shaojie Shen，2020 年首次公开，IEEE RA-L（作者标注接收）。[论文](https://arxiv.org/abs/2010.11561) · [项目](https://github.com/HKUST-Aerial-Robotics/FUEL) · [代码](https://github.com/HKUST-Aerial-Robotics/FUEL)

**到达视点的代价。** 输入位姿和深度，增量维护三维前沿簇及其包围盒、可见视点和转移成本。地图更新只重算受影响簇，过大的簇分裂。在簇周围筛可见、可达视点，先解全局非对称巡回，再在近处多层图精化视点，最后优化动态可行轨迹。转移时间下界取平移和偏航用时较大者，另有转向偏好。没有语义类别和终止验证。Bridge 平均 104 s、165 m，Bridge 与 Maze 规划量级分别为 24.17 和 36.23 ms。[§IV–VI、表 II–III](https://arxiv.org/pdf/2010.11561)

无训练，实机使用 D435i、i7-8550U，地图内存随体积增长，Jetson 时间须另测。A4 旋转和平移分开收费，所以使用真实动作数求和并逐段重查，不能按两者最大值计费。短程候选与历史分支有界搜索成本中等。全局优化和三维平滑轨迹会改变当前离散基准的接口，暂缓。

### SG-Nav · SG-Nav: Online 3D Scene Graph Prompting for LLM-based Zero-shot Object Navigation

Hang Yin, Xiuwei Xu, Zhenyu Wu, Jie Zhou, Jiwen Lu，2024 年首次公开，NeurIPS 2024。[论文](https://arxiv.org/abs/2410.08189) · [项目](https://bagh2178.github.io/SG-Nav/) · [代码](https://github.com/bagh2178/SG-Nav)

**结构化证据与撤销。** RGB-D 和姿态形成物体、区域及房间层次图。对子图推理语义距离，将相关程度、推理置信度和几何距离合成前沿偏好，再用距离场导航。复感知不是每帧直接覆盖目标，式 3–4 积累多轮支持，论文使用 0.8 判据和有限观察窗口，证据不足时撤销候选。[§3、表 1、实现细节](https://arxiv.org/pdf/2410.08189)

GPT 版 MP3D SR 40.2%、SPL 16.0%，HM3D 54.0%、24.9%。协议包含 500 步、0.25 m 平移和 30° 转向，地图 800×800、5 cm 栅格。使用预训练组件，作者也研究 LLaVA-1.6 Mistral-7B。构建大场景图和重复模型调用对机载内存及延迟不利。A4 只有位置连续性和少量语义历史。低成本试验应先对相近位置分簇，检查重复视角、深度有效性和冲突。迁移难度中等。室内房间关系在开阔水面未必成立。

### I-FBE · Uncertainty-Informed Active Perception for Open Vocabulary Object Goal Navigation

Utkarsh Bajpai, Julius Rückin, Cyrill Stachniss, Marija Popović，2025 年首次公开，ECMR 2025。[论文](https://arxiv.org/abs/2506.13367) · [项目](https://github.com/PRBonn/uiap-ogn) · [代码](https://github.com/PRBonn/uiap-ogn)

**何时值得再看。** 通过多种措辞的图文评分估计空间价值均值 μ 和标准差 σ，用上置信界 μ+κσ 或期望改善 EI=(μ−b)Φ(z)+σφ(z) 决定对前沿的偏好，z=(μ−b)/σ，b 为当前基准。保持独立检测与局部 PointNav。训练依赖在现成视觉与控制组件中，系统包含 YOLOv7、Grounding DINO、DD-PPO。实验机器为 i7、64 GB 与 A5000。[表 I–II、方法与附录](https://arxiv.org/pdf/2506.13367)

该文同一 HM3D 实验中的 I-FBE2 和 VLFM 分别为 53.50% / 27.31% 与 52.60% / 30.40%（SR / SPL），提醒我们额外探索可能以路径效率为代价。提示词敏感度不等于校准后的目标概率。A4 没有分布式打分，先考察无可执行分支和局部循环引发的主动观测。补拍必须真实执行并扣除预算。事件触发难度低，在线提示集合和分布地图难度高。

## 十项补充精读及取舍

1. [UAV-ON 2.0](https://arxiv.org/abs/2612.01021) 为 2026 预印本。[实验表 2](https://arxiv.org/html/2612.01021v1)使用 800 / 700 / 500 个三级任务和统一航点控制，按 10 Hz 轨迹区分到达与无碰撞到达。GDN-Frontier 的 SR / OSR / Safe OSR / SPL 为 4.70 / 12.55 / 12.15 / 2.39%，Qwen-Frontier 为 3.25 / 17.95 / 17.10 / 1.52%。较高到达机会未必换来正确结束。这里仅借鉴失败分层，不把 2.0 的采样频率和执行器带进 1.0。
2. [FSMP](https://arxiv.org/abs/2502.20707) 在稀疏增量路网上先用视场内可见体素增益上界排除不可能有利的节点。表 III CityBuilding 达 90% 覆盖均时 513.7 s。本文借鉴上界剪枝思想，二维未知边界可见度只能作代理，不能当体素覆盖率。
3. [ESC](https://arxiv.org/abs/2301.13166) 用 GLIP、物体和房间常识及软逻辑铰链损失把语义与距离结合，附录算法 1 说明探索和靠近的切换。表 1 HM3D 为 39.2% / 22.3%。在错误类别关联下保留几何出口很重要，避免把共现关系变成通行条件。
4. [Active Neural SLAM](https://arxiv.org/abs/2004.05155) 在局部地图与姿态估计、长程选择、短程策略之间分工。表 1 归一化探索覆盖从 Gibson 0.948 到 MP3D 迁移 0.521，提示切换场景后不宜沿用覆盖假设。先固定位置输入，再单独分析位姿噪声。
5. [SemExp](https://arxiv.org/abs/2007.00643) 用 Mask R-CNN 俯视语义图、每 25 步更新的全局策略和快速行进法。Gibson 原文 SR 54.4%，去语义地图 48.8%，真值分割 73.1%。语义误差可能限制控制增益。真值仅供原论文消融，本项目严禁进入策略。
6. [VoroNav](https://arxiv.org/abs/2401.02695) 对自由空间骨架压缩，以可到达的新分支为基础，结合效率与 GPT-3.5 空间推理。表 2 HM3D 为 42.0% / 26.0%。旧分支应按新地图再验证，细走廊骨架不能直接代表无人机净空。
7. [UniGoal](https://arxiv.org/abs/2503.10630) 分阶段进行目标图与场景图匹配、校正和验证。表 1 HM3D 物体目标为 54.5% / 25.1%。可迁移阶段转换，现有记录不足以还原每帧稠密目标图。
8. [PONI](https://arxiv.org/abs/2201.10029) 从训练地图预测可达面积势和目标测地势，将二者平均后选前沿。主表 Gibson SR / SPL 为 73.6% / 41.0%。不在 CabinLake 用测试真值训练，先测在线可得的未知边界和语义偏好。
9. [LFG](https://arxiv.org/abs/2310.10103) 式 1 将正、负语义投票和移动代价显式分离，附录给出拓扑实现。表 1 HM3D SR / SPL 为 68.9% / 36.0%。现有 null 表示模型未选，不应作为“此处绝无目标”的负标签。
10. [CLOSER](https://arxiv.org/abs/2610.28476) 为预印本。以 CLIP 多样性筛缓存，学习三态核验器，证据不足时主动寻视点。该文表 III 在自己的 HM3D v1 设置下将 ESC 从 43.4% 提高到 46.7%。这里不能拿 ESC 原文的 39.2% 当作起点。可先做姿态去重和保守复核，无需额外训练数据。

## 实验映射

|待检验的问题|启发|最小干预|主要反证|
|---|---|---|---|
|语言未给下一步就要终止吗|ESC、VLFM|复用同一回复，先分离有效识别与无效站点|候选在量化后全部不可达|
|可执行性约束能节约步数吗|FUEL、FSMP、PONI|把路径转为动作再检查，用可见边界除以动作数|掉头更多，原成功任务过早分歧|
|缺少背向视野会造成死锁吗|I-FBE、VoroNav|只在可判定状态触发有代价的补拍|消耗多于得到的分支|
|更稳定的估计能减少误停吗|SG-Nav、CLOSER|跨视角去重、离群筛查、保守撤销|额外复核也拒绝真目标|

上述方法是设计依据，不构成对上游完整系统的复现。可主张的贡献须来自本项目的约束、实现、对照结果和失败边界。
