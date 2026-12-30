# 飞行场景独立核验

`tools/outdoor/evidence.py` 在闭环飞行结束后读取封存文件。它把[静态几何](terrain.md)、[EGO 实际栅格与样条绑定](witness.md)和真实轨迹放在同一坐标系核对。程序不连接模拟器和 ROS，不获取仿真控制权，不向规划器写数据。静态旁路、见证截面和树干位置仅出现在评估端。

## 使用

在完整静架数据归档端重放全部定题证据，将回执与定题目录一起封存。留出组还应传入定题时相同顺序的所有开发清单。正式评估必须有原始回执。只有 D 允许单独用 `compact-verification.json` 调试，输出会注明 `raw_replayed=false`。

~~~sh
python -B -m tools.outdoor.corridors verify route-D fine01 fine02 --raw > route-D/verified-raw.json
python -B -m tools.outdoor.evidence route-D runs/detour runs/forest runs/unknown
python -B -m tools.outdoor.evidence route-D runs/detour runs/forest runs/unknown --write
python -B -m tools.outdoor.flight_score route-D/manifest.json runs
~~~

默认只输出 JSON。加 `--write` 时在每次飞行结束后独占新建 `evidence.json`，已核对静态资料时另从定题原档封存一份规范化的 `scene-verification.json`，不覆盖先前文件。这两份文件都要保留在该航次的评估归档中。核验失败也可写入阴性回执，程序退出码非零。先前无静态题证据的直线探针可用以下命令读栅格和样条，不会签发场景结论。

~~~sh
python -B -m tools.outdoor.evidence . runs/line --grid-only
~~~

## 记录链

- 以试题和实际 manifest 的规范化 SHA256 绑定静态证据、完整路线与机架高度。留出组至少六类各四条且独立几何不重复，按定题工具核对开发区排除条件。
- 闭环端核对 `attempt.json`、`manifest.json`、`route.json`、`settings.json`、`processes.jsonl`、`events.jsonl`、`trajectory.jsonl` 和各个 `witness/*.ogw` 字节。过时、跨航次、缺文件、尾包、丢帧、空记录、重复扫描、扫描数或点数与实际回执不符时不认定通过。每个 OGW 会话必须仅在首张栅格内嵌一次原始云，E0 换图后的新会话也一样。保留应急样条、未执行样条、额外绑定与失败规划条目。
- 验证 SITL 的注册矩阵在 1e−6 内等于单位阵并核对注册起点，才能将 `registered.translation + outdoor_map_session.origin` 作为该 EGO 局部图在 ENU 内的原点。绑定 map_reset、map_config、planner UUID 和 gateway。各扫描逐一核对激光位姿、轴向、FLU 架高、点数、真实扫描与融合时间。时间统一采用仿真纳秒。窗口移动不改变全图绝对索引。
- 按相同会话和扫描戳精确匹配普通样条与 OGW 栅格。仅将真实下发过的样条用于几何证明，记录绑定时刻与机体锚点。按原结点和控制点重建三次 B 样条，E1/E2 每 0.01 s，E0 每 0.04 s，包含末点，验证每个样本。严格分开已测自由、起点同格或容差内的未知、机体包络内未知。膨胀占据和切片外一律不通过。滚动参考另用原始时间戳重算位置、速度与加速度，记录最大位置误差、最大速度误差和重算加速度峰值。这里没有独立实测的样条参考加速度通道。
- 过门时间由任务窗口内相邻真值样本的正向线段交点插值取得。只对相邻纳秒差做浮点乘法。高度差最多 0.55 m，最近且在前的发送命令须为 0.25 s 内的非保持命令，过门点距当时执行样条至多 0.55 m。

## 三项额外场景证据

1. 绕障题的命令验证图必须在过门前于指定障碍周围 0.35 m 内留下实测占据。仅接受低三位证据 2 至 4，单纯膨胀不够。实际轨迹穿过截面时横向偏离至少 0.40 m，连续相邻真值线段距实体点至少 0.35 m。
2. 林间题的两扇门必须按顺序正向穿过。四个树干均要在相应过门前的执行样条验证图中有实测占据。过门点在各真实树间连线的两端内侧至少 0.40 m，轨迹距茎干中心至少 0.35 m。
3. 未知题须先到达转角，再在实测三点条中心 0.50 m 内正向通过。首次已执行样条的验证图中，三格原始证据均为未知。逐帧核对同一会话、相交窗口、固定绝对索引、连续新鲜扫描和真实 0→1 转变。记录任何再失效或膨胀。实际过条命令的验证图和过条前最近图都要求三格为已观测自由且无膨胀，遮挡点另需先验实测占据。初始未知、出现空窗、静态遮挡或计划更新单独一项均不能证明已安全观测。

核验器检查几何与证据完整性。停车次数、速度、飞行时间、故障和组通过率仍由独立评分器计算。评分器调用 `bound_receipt(folder, route, mode, proof)` 时，会核对冻结清单中的见证摘要，重新读取独立静态核验侧档和原始飞行档，复算整份回执后比较规范化 JSON 的 SHA256。修改过门、占据、样条、应急、参考或会话等任何字段，即便重算回执自身摘要也不能通过。缺少侧档时，开发与留出组均不接受旧版回执。未见证的空间仍不可判定，不能由单次通过推断整张地图安全。
