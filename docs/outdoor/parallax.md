# F2 双侧 RGB 视差互证

## 实验接口与适用条件

~~~python
from navigation_core.outdoor.parallax import estimate

sides = [(left_camera, left_bgr), (right_camera, right_bgr)]
rgb = estimate(view, bgr, sides)
combined = estimate(view, bgr, sides, laser=laser_result)
~~~

view 只提供中心 CameraModel 和原 VLM 框。三幅图均为与各自相机对应的无畸变 uint8 BGR。三个光心和光学坐标系姿态必须在同一米制 ENU 坐标系内独立标定。中心图须与框同一次曝光，侧图允许在静态台架稍后拍摄，左右顺序任意。整个时间段内目标、遮挡物和背景应保持静止。若场景本身运动，光流可能同时包含物体运动和相机视差。模块不驱动相机，不读文件、扫描点、深度图、目标身份或标注，不替代原 R0 至 R7。

纯 RGB 结果的 source 为 rgb_parallax。surface_enu 是一个同时通过两侧校验的实测匹配点在中心射线上的重建位置。range_m(camera) 给出相机光心至该点的斜距，center_enu 留空。support 统计入选的原始中心图像采样点，邻近窗口存在相关性。confidence 是质量分，尚未作概率校准。无可靠对应时返回空坐标和拒测原因。

## 从位姿到视差

侧相机光心减中心光心后，在中心光学系中检查一左一右。横向位移至少 0.05 m，非横向分量的模长不超过横向位移的 20%，相对旋转至多 10°。相对旋转为 R_sideᵀ R_center，平移为 R_sideᵀ (C_center − C_side)。每对图像独立做零视差极线校正，重新投影同一组中心像素。左侧图像对在匹配时同时左右翻转，三角化前恢复带符号坐标。使用实际相机参数计算两侧基线，未将计划位移写入估计器。[OpenCV 4.10 相机标定与三维重建](https://docs.opencv.org/4.10.0/d9/d0c/group__calib3d.html)

1. **粗对应。** 对经校正的灰度图运行 StereoSGBM，块宽 5，P1 为 200、P2 为 800，唯一性比率 10，左右检查阈值 1。搜索范围由校正后的焦距与基线乘积决定，按 16 个视差向上取整，上限为图宽的一半。读取定点视差时除以 16。边界填充仅供搜索，最终匹配点必须落在真实图像内。使用 OpenCV 的块匹配实现，未复现原论文的互信息代价。[OpenCV 4.10 StereoSGBM](https://docs.opencv.org/4.10.0/d2/d85/classcv_1_1StereoSGBM.html) [Hirschmüller，2008，Stereo Processing by Semiglobal Matching and Mutual Information](https://doi.org/10.1109/TPAMI.2007.1166)
2. **精对应与遮挡。** 用粗视差初始化金字塔 Lucas–Kanade 光流，框短边小于 24 像素时使用 7 × 7 窗口，其他情况使用 11 × 11。分别检查正反跟踪状态、灰度差、回程偏差不超过 0.45 px、纵向偏差不超过 0.60 px，以及精视差与初值相差不超过 1.35 px。5 × 5 局部归一化互相关至少 0.78，两块标准差均至少 3 个灰度级。水平平移 4 或 8 px 后出现几乎等强的相关峰时拒绝该点。[OpenCV 4.10 光流接口](https://docs.opencv.org/4.10.0/dc/d6b/group__video__track.html) [Lucas 与 Kanade，1981，An Iterative Image Registration Technique](https://publications.ri.cmu.edu/storage/publications/pub_files/pub3/lucas_bruce_d_1981_1/lucas_bruce_d_1981_1.pdf) [Kalal 等，2010，Forward-Backward Error](https://dspace.cvut.cz/entities/publication/4f34fd8a-dffe-4857-96c2-42ed3d5a8449)
3. **左右独立三角化。** 用两套校正后的投影矩阵分别三角化，再将两组点各自转回 ENU。要求两相机均为正深度、夹角在 0.35° 到 45° 之间、单对双向重投影误差均小于 0.50 px。只保留两边都通过的相同中心像素。以每对的焦距与基线乘积平方为权重，对同一中心射线上的逆斜距加权，重新投影至原始侧图，两侧误差均须小于 0.70 px。左右独立斜距之差相对合成值须低于 min(0.15, 0.022 + 0.65/d)，其中 d 是两侧平均焦距基线乘积除以该点的中心光轴深度。这里借鉴多基线几何，未实现原论文的整幅匹配代价累加。[Okutomi 与 Kanade，1993，A Multiple-Baseline Stereo](https://publications.ri.cmu.edu/storage/publications/pub_files/pub2/okutomi_m_1993_1/okutomi_m_1993_1.pdf) [OpenCV 4.10 三角化接口](https://docs.opencv.org/4.10.0/d9/d0c/group__calib3d.html)

## 前景与遮挡处理

在检测框周围额外采样外环。平面场景的等效视差 d 对中心图像横纵坐标呈仿射关系。仅以外环的有效三视图匹配拟合最多三个主平面，排除能由它们解释的框内连续背景。其余候选必须达到 2.25 px 等效视差，再按视差峰和二维连通分量拆分。形态闭运算只用于归组，不能补造点或支撑数。

每个候选至少有 5 个实际匹配，并检查中心覆盖、二维展开、视差离散度、重投影残差和周围有无同层延续。常规情况至少两个方向看到显著更远的实测背景。在背景缺乏可跟踪纹理时，只有框内颜色相对外环足够鲜明、候选覆盖至少框内采样数的 12%，且框外轨迹密度低于 8% 才允许例外。例外仍要求全部三视图几何检验通过。若多个不同层候选分数接近，或胜出的远层之前还有可信近层，拒绝输出不确定的远表面。

## 可选雷达比对

只在纯 RGB 三角化独立完成后使用传入的 laser。有效的雷达表面必须投在当前框内，且 source 为 lidar。可靠性门槛为支持数至少 3 且置信度至少 0.55。调用方应保证它来自当前观测的原雷达估计器。表中差异阈值为 0.20 m 加 RGB 斜距的 6.5%。

| 输入 | 行为 |
| --- | --- |
| 未传雷达 | 单独报告纯 RGB |
| 雷达拒测，RGB 有效 | 返回 RGB，并保留原拒测原因 |
| 可靠雷达与 RGB 一致，或 RGB 拒测 | 原样保留可靠雷达 |
| 两者冲突且可靠雷达更近 | 保留较近实测雷达，标记 nearer_lidar_conflict |
| 可靠雷达更远，或较近雷达证据弱 | 拒测并标记 lidar_parallax_conflict |
| 雷达证据弱且更远，RGB 分数至少 0.68 | 选较近 RGB 并标记 nearer_parallax_conflict |
| 弱雷达与 RGB 一致 | 选择独立通过校验的 RGB |

角度阈值、支持数、判别分与融合门槛均为本项目的探索性选择。以 256 px 焦距、单侧 0.64 m 为例，正前方 40 m 目标的单侧视差仅 4.096 px。约 0.1 px 的系统性匹配偏差可造成近 1 m 的距离误差。左右互证能过滤部分错误对应，无法识别两组基线同时具有相同比例偏差的情况。长周期重复纹理、无纹理、超近距离出界、目标和背景近似共面等仍会导致拒测或误选。

## 离线复核

运行 `python -B -m unittest discover -s tests/outdoor -p test_parallax.py -v`。测试按独立光线与多个带纹理平面的交点生成各自的相机图像，覆盖离轴斜距、非对称基线、轻微旋转、近物、局部遮挡、重复纹理、纯背景、错误位姿、雷达冲突及深度无关性。构造输入只验证实现和适用条件。真实采集应在同一组曝光和同一原始框上，单列纯 RGB、原雷达、融合输出的覆盖率、共同有效误差和冲突拒测数。
