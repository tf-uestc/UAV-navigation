# 固定航线封账后分析

运行环境只需项目 Python 和 NumPy。分析器不启动仿真，不重跑单飞评分，不读取原始大包或静态场景。所有批次都须先封完最后一题，包括失败与中断。分析器没有途中预览选项。

## 输入与运行

先在采集端运行完整的 `course status` 并留存结果，确认全部封账、没有活动任务且 verification 为 file_hashes。保存当时导出的最终 head 和预先冻结的 manifest、jobs、release 三个 SHA256。完成 flight_bundle 原包逐件复核后，单独保存 receipt.json 的 SHA256。五个外部摘要都要从独立留存的记录提供，避免把待核文件自报的值当成外部凭据。

- REVIEW 只需 receipt.json、review.tar.gz。原始大包继续在采集端留存。
- CONTROL 保留批次原始 freeze.json、jobs.json、ledger 全部文件、完整 pauses 和尚存的 STOP。无需复制 runs、logs、设计图或见证几何。供端应确认最终状态 stop_requested=false，五个摘要不能证明未传来的 STOP 是否存在。
- DEST 是两个输入目录以外的新目录，已有目录会被拒绝。

```sh
python -B -m tools.outdoor.flight_analysis REVIEW CONTROL DEST \
  --receipt-sha "$RECEIPT_SHA" --manifest-sha "$MANIFEST_SHA" --jobs-sha "$JOBS_SHA" \
  --release-sha "$RELEASE_SHA" --checkpoint "$FINAL_HEAD"
```

也可调用 `analyze(review, batch, *, receipt_sha, manifest_sha, jobs_sha, release_sha, checkpoint)` 取得字典，或调用 `export(review, batch, dest, **pins)` 写出结果。先检查每题 claim、flight、scene、seal 四阶段顺序、同一构建和最终链头。通过后核验轻包、冻结题序、原文件摘要、封存分数和批次矩阵。聚合浮点数允许不同系统数值库造成的末位差异，门控结果逐项精确比较。不能用中间链头解锁。

## 输出

- analysis.json 包含正式验收 acceptance、来源摘要、阈值、轻包复算矩阵 preregistered、逐飞 flights、按模式 by_mode、按类别 by_kind、交叉分组 by_mode_kind、逐路配对 pairs 和配对摘要 matched。
- flights.csv 按冻结作业编号每飞一行。pairs.csv 和 summary.csv 提供逐路线对照和分组统计。CSV 为带 BOM 的 UTF-8，空单元格或 JSON null 表示无结论。区间和交接详情保存在 JSON。hashes.json 保存四件导出文件的 SHA256。
- D 六条三模式为 18 次，开发压力面板七条只跑 E2 为 7 次，H 六类各四条三模式为 72 次。七条面板的另 14 个模式组合未排期。配对表标记 not_scheduled，不计作飞行失败。开发组不具正式留出资格。

## 报告口径

1. arrival 根据原评分器记录的依次过门、末端误差 ≤0.5 m 和末端稳停 ≥0.5 模拟秒判定。动态路线使用更新后的门序。轨迹覆盖不足或交叉检查失效时记未知。它可以与程序完成 program_complete、原分数 score_completed、score_passed 不同。启动有明确失败记录才记 startup_failure。缺记录的中断不会推断为启动失败。
2. completed 和 passed 为保留缺失分母的描述统计。封账缺件、轻包采集不全或无分数时记 status=missing，二者都不给成功信用。flight_code、capture_code、seal_status、program、missing、issues、errors 与原评分字段仍分列。缺失的碰撞和停车次数保持未知。单独漏封 release 时仅标明归档不全并排除相关配对。原件和独立摘要矛盾会拒绝分析。
3. **正式结论只读 `acceptance.by_mode[模式].actual_pass`，须并列展示 `final_eligible` 和 `reasons`。** preregistered 保留轻包原始复算矩阵，复算通过仍可能缺失原始 score.json。全批共享证据资格 acceptance.final_eligible 要求正式留出、原始分数封存且与复算相符、三阶段有有效出口、完整发布与采集、全部配对可比、安全证据完整且没有待确认停机。缺件编号见 blocking_jobs。已签收续跑保留资格，未确认 STOP 或多余暂停回执关闭资格。缺阶段、错链、已引用暂停件不符会在读成绩前直接拒绝。具备资格后各模式独立沿用原矩阵，完成率 ≥95%、巡航停车 0 次、碰撞 0 次。summary.csv 模式行的 original_passed、final_eligible、actual_pass、acceptance_reasons 可直接用于核对。逐飞 passed 计数与模式结论含义不同。未排期的故障验证不能宣称已验。
4. cruise_stops 是原始真速度低于 0.10 m/s 并持续 ≥0.5 模拟秒的巡航停车。position_cruise_stops 是位置差分的独立核对。两者不相加。low_speed_intervals 保留各阶段低速记录和邻近事件，不将时间邻近认作因果。position_intervals、stop_sensitivity 和冲突时的 velocity_only_cruise_stops 供复核。分组 collision 是观察到碰撞的航次数，须与 collision_unknown 同报。同一接触的连续采样不重复计数。
5. metrics.flight_s 为模拟飞行时间，metrics.wall_s 是原评分器定义的计时区间。wall_marker_s 为 flight_begin 至 flight_end 的单调墙钟，attempt_wall_s 包含启动清理。航程、速度、加速度、加加速度及跟踪误差保留原始统计。分组 per_flight 以可用单飞为单位，包含失败飞行的已观测部分。pooled_timing 与 pooled_handover 以事件为单位，另报失败求解延迟。各统计的 n 是实际观测数。
6. E0 的 e0_segments 统计 local_goal 请求，e0_clipped_segments 只计中间截断段。目标切换 goal_switches 和同目标已执行样条切换 same_goal_switches 分开。moving_replans、exact_c2_switches 来自原始执行交接。提议、重启、制动、恢复和急停样条事件另列。轻包已抽稀部分高频日志，所有运动指标取既有分数，未对稀疏事件插值。
7. 配对逐条核对任务、发布、构建、传感器、地图、限速和时钟。原始 map_sha 保留。common_map_sha 只剔除模式、停走开关与两项规划视距，剔除的配置在 mechanism 单列。可比的策略失败参与成功率和停车差值。速度、延迟、时间和里程差值限双方均完成的可比子集，方向为右侧模式减左侧模式，须同时给出 scheduled、comparable 和 both_completed 数量。图表可用 flight_figure 按 run_id 读取同一已核轻包。

离线回归命令为 `python -B -m unittest tests.outdoor.test_flight_analysis -v`。测试使用合成数据，包括原有 OGW 夹具经实际封账和轻包工具的完整路径。
