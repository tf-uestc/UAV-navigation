# 单次飞行图

使用 Python 3.8 以上版本的标准库和同目录 flight_bundle 模块。图表离线生成，单页 SVG 为白底中文矢量图，优先使用 Windows 的微软雅黑。无需 ROS、仿真器、浏览器或网络。

~~~sh
python -B -S -m tools.outdoor.flight_figure RUN dline08.svg --json dline08.json
python -B -S -m tools.outdoor.flight_figure RUN report.svg --score scores.json
python -B -S -m tools.outdoor.flight_figure REVIEW report.svg --run-id RUN_ID --receipt-sha SHA256
~~~

单次原始目录默认使用 score_review.json，缺失时读取 score.json。可指定单条评分、含 records 的汇总 JSON 或 scores.jsonl。核对 run_id、模式、路线与 attempt、route、events、trajectory 四项摘要，以及既有分数中的航程、时间、终点和峰值。图上结论沿用单次评分。无有效轨迹、无评分或不匹配时拒绝绘图。

轻包目录含 receipt.json 和 review.tar.gz。先执行只读轻包核验，多次尝试必须按 run_id 选择。传入独立保存的 receipt_sha 可验证来源，省略时仅核验内部一致性。轻包保留全部轨迹，事件经过抽样，原始完整事件摘要沿用已验索引。不能用轻包图替代原始时钟或 OGW 复核。

## 图表口径

- 北向上，横纵轴共用米制比例。AirSim 真值 NED 转为 ENU 后减任务起点水平坐标。空心点标实测起点，方块标最后样本。虚线圆为三维到达门的水平投影，是否通过采用评分记录。视频使用已核对的观测航点。动态任务用叉号标出原目标，改向时断开目标距离曲线。
- 以 flight_begin 的模拟时标为零。灰色区域保留任务前和保持期样本，航程、速度峰值与位置差分统计限任务内。末帧偏差取整个记录最后一帧，同时单列任务结束时的偏差。巡航停车按已评分的合格区间标红，排除起步、正常终点和受控故障的豁免段。
- 真值速度取 velocity_ned 三维模。位置差分取相邻不同时刻的三维位移除以实际间隔，横坐标取间隔中点。同戳保留原速度，差分按评分器取最后一帧。曲线不平滑，每像素列按时间保留首尾和高低极值，超过 0.4 模拟秒的断档不连线。逐帧差分对短间隔敏感，另报评分中的 0.5 秒窗口最大位移残差。
- E0 按已发送命令标出分段启动。E1 和 E2 按评分确认的同目标样条对，以新样条的首条实际跟踪命令标出换轨。优先使用模拟时间或同域 ROS 时间，旧日志的单调时钟事件定位到其后的首个真实样本。急停、改向和恢复另作标记。

输出路径须在源目录外且未被占用。可选 JSON 提供摘要、SHA256、阈值、门、事件、停车区间、地图比例和时间基准，不复制原始大数组。页脚给出 SHA256 前 16 位。轨迹摘要按原始文件字节计算，评分摘要按单条评分规范 JSON 计算，使用 flight_bundle.digest 的键排序、紧凑格式和 ASCII 转义。Python 接口为 render(source, output, *, score=None, run_id=None, receipt_sha=None, summary=None)。
