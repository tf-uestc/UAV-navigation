# Q9 用实测激光选取局部检测区域

在开发组 179 个可观测目标中，原六视窗方案 Q2 只有 151 个框通过关联。把 Q0 到 Q8 各个最终检测结果事后取并集，仍只有 159 个机会至少有一个合格框。这个并集使用了评价信号，只用于定位问题，不代表算法。已有均匀切片和放大对小目标效果有限，因此试验能否从同帧可见前景引导检测。

[LiDAR 聚类提名再做视觉分类](https://arxiv.org/abs/1710.06160)与 [V* 的视觉搜索](https://openaccess.thecvf.com/content/CVPR2024/papers/Wu_V_Guided_Visual_Search_as_a_Core_Mechanism_in_Multimodal_CVPR_2024_paper.pdf)提供技术思路。这里未复现论文网络或训练。原照片、逐题文字、模型、单图指令、导航 Prompt 和探索策略保持原样。

## 规则

* 原 Q2 获得至少三份完整且不同的请求支持、覆盖至少两个不同的物理裁剪时不追加查询。支持指同一原图坐标下 IoU 至少 0.35。原票和补票的内部裁剪边缘 2% 内都视为截断，先按请求摘要及账单双重去重。未满足时只读曝光前最新扫描，时差最多 200 毫秒。先按激光原点的方向去重，保留首回波，再投影到相机，按 4 像素的方格保留最近正 Z。算法不读取目标类别、待测机位、掩码或跨题历史。
* 从局部重力方向法向量得到缓坡平面假设，以全扫描支持重新拟合，要求横向覆盖且位于相机下方。无足够地面就保留原 Q2。仅将高出地面 0.12 米的前景作为候选。按视角分辨率计算局部连续阈值，相邻格连通，禁止跳过空格。薄片、过大、裁断和稀疏区域不得提名。至少三个不同内格与三个不同外格表示深度跳变，外格必须实际位于包围框外，覆盖两个或以上几何侧面。仅一个远处回波、内部孔洞或缺失射线都不能作为完整边缘。候选得分只取饱和后的独立支持、填充率、边界支持和前方竞争。按重叠抑制保留至多三个区域。
* 针对每簇选取原像素中的两张不同方形裁剪，按 2.5 倍和 4 倍长边裁取，尺寸分别限制在 96–320 与 160–448 像素范围。第一张双三次缩放到 1024²，第二张缩放到 512² 并水平镜像。投票先按物理裁剪还原框。两个请求之间须有 0.48 以上的 IoU，均未截断且与激光区域对齐。后者要求两者面积比在 1/8 至 8 之间，并覆盖较小区域至少一半。还需要至少一张来自原六票且不同物理裁剪的完整支持。重复回执、两个可靠互斥实例、原 Q2 至少两票支持或原框与候选足够一致时均保留原框。只能采用真实的模型框，雷达轮廓不直接作为检测结果。
* 每个测站最多六个新增请求。复用原 F6 子账及统一开销总账，按 Q2 清单摘要锁定整组增量上限 1.6 元。部分票、预算不足或账单未结保留同一原始方案，不能重试未结请求。首八与全量使用同一个清单、缓存与增量账本。保存运行计时，计入输入重构与选框，但排除账本复核与模型请求耗时中的重复部分。模型耗时与真实净新增额另列。放大和镜像均不产生新曝光。
* 评价时先做 D 全组，之后决定是否有足够依据带入留出。若无全分母半米命中净增，或缺席误报增加，保留 Q2。所有方案分别报告实际请求数和延迟。静态检测筛选不产生飞行指令。

## 复放

在传感器环境先完成六个原视窗和 Q2，冻结 `consensus.json` 汇总摘要。将下列示例中的变量替换为实际冻结摘要。准备阶段不会调用模型。

~~~sh
set -- ../runs/D/sensor ../runs/D-Q9 --consensus-sha "$Q2"
python -B -m tools.outdoor.beam_search "$@" --prepare
python -B -m tools.outdoor.beam_search "$@" --manifest-sha "$PIN" --execute --pilot --workers 2
python -B -m tools.outdoor.beam_search "$@" --manifest-sha "$PIN" --verify --pilot
python -B -m tools.outdoor.beam_search "$@" --manifest-sha "$PIN" --execute --workers 2
python -B -m tools.outdoor.beam_search "$@" --manifest-sha "$PIN" --verify
python -B -m tools.outdoor.infer ../runs/D/sensor ../runs/D/denseQ9 --receipt q9.json --modes F4 --lateral ../runs/D-stereo/sensor
python -B -m tools.outdoor.judge ../runs/D ../runs/D/denseQ9 ../runs/D/denseQ9-score
~~~
