# 固定航线串行调度与进度复核

`tools.outdoor.course` 仅用于单机 CabinLake 的固定航线。每次发车由独立的 `tools.outdoor.flight` 进程接管整套 AirSim、PX4 SITL、MAVROS 和 EGO。浏览进度、冻结和测试不依赖 ROS。真实运行使用 Linux 专用主机、槽位 0 和已加载的 `env-rolling.sh`，从本次发布的项目根目录运行，不设置 `UAV_EGO_POOL`。

## 固定顺序和输入

- H 的直线、折线、绕障、林间、未知和动态各 4 条，必须有 24 个不同的几何任务。每条各跑 E0、E1、E2 一次，共 72 次。任务按类内 ID 排序，分四轮，每轮每类一条，类序逐轮轮换。每轮使用全部六种模式排列，各排列总计 4 次。同一类的前三轮中，每个模式在第一、第二和第三位置各一次。
- D 要求六类各一条，默认共 18 次。开发联调可以用 `--modes E2`、`--modes E0 E2` 等任意非重复子集。双模式时每个模式先飞各 3 次。兼容 `--e2-only`。选择只在冻结时生效。
- 调查目录须含原始规范 `manifest.json`、`design.json`、`witnesses.json` 和几何核验回执。优先使用 `verified-raw.json`，D 可用 `compact-verification.json`。H 必须已完成原始调查回放。冻结和运行只核对调查文件摘要和核验摘要，不复制原图。任务清单只允许公开的航点、动态任务、装配及控制字段和形如 `{id,sha256}` 的场景引用。私有调查路径只传给飞行后的独立取证进程。
- 运行目录必须全新，并与源码、调查、发布清单和 SITL 构建树分离。同一正式批次只使用同一目录和独立留存的摘要。手工另建一套目录会形成独立批次，不能用它替换首试。

## 冻结与分段执行

以下示例假定已设置调查目录 `DESIGN`、新批次路径 `BATCH` 和 `tools.outdoor.pack` 生成的源文件哈希清单 `RELEASE`。将冻结时的输出独立保存，尤其是 `manifest_sha`、`release_sha` 和 `jobs_sha`。启动时必须显式传回原先保存的三个值。

~~~sh
python -B -m tools.outdoor.course freeze "$DESIGN" "$BATCH" --release "$RELEASE"
~~~

批次根目录保存原字节发布清单 `release.json`、规范的 `manifest.json` 和 `jobs.json`、以及 `freeze.json`。作业仅含 `run_id`、`route_id`、`mode`，可以直接交给 `flight_bundle.load_jobs`。运行前先核对实际发布文件，首个占号绑定安装的 EGO、PX4 和发布清单，跨段不能更换。每个新进程还会按原逻辑自行核对发布清单。

~~~sh
python -B -m tools.outdoor.course run "$DESIGN" "$BATCH" \
  --manifest-sha "$MANIFEST_SHA" --release-sha "$RELEASE_SHA" --jobs-sha "$JOBS_SHA" \
  --max-jobs 8 --wall-s 7200 --min-free-gib 8
~~~

数量上限只计算本段新占号。后续每段仍用原命令，建议加上 `--checkpoint "$PREVIOUS_HEAD"`，确认上次独立保存的链头仍然存在。它可以是任一已完成的前缀，允许上次回显后进程又写入部分记录。外部留存的链头可用于发现本地整段回滚。只有本地散列不能证明无人同时重写全部记录。

## 限时与暂停

- 硬保护线是 2026 年 12 月 31 日 12 时 30 分 UTC，epoch 为 `1798720200`。每次发车必须同时满足本次墙时余额及硬保护线预算。预留航线超时、600 秒启动与兜底、110 秒清理、两次各 90 秒取证和评分、60 秒余量。标准 205 秒航线要求剩余时间严格超过 1,155 秒。每条只给自己的飞行进程发送超时退出信号，并等待回收。
- 运行盘至少保留 `--min-free-gib` 指定的空间，默认 8 GiB，参数最低 2 GiB。新题还需 2 GiB 写入余量，临时盘至少 2 GiB。时间、数量或空间不足只暂停新任务，分别报告 `time`、`limit` 或 `disk`。
- 常规策略失败、保护制动、碰撞、场景未通过都不触发补飞。连续两次缺失 `start_ok=true` 时落盘 `STOP` 并暂停，跨段计数。修复基础环境后用同一组启动参数并加 `--resume-stop "$STOP_SHA"`。只有与本次标记完全匹配的摘要才允许归档标记后继续，已经占号的任务不会重飞。
- 另一个终端可用下列命令阻止新题，已有飞行、清理和取证继续到退出。也可直接创建 `$BATCH/STOP`。发给调度进程的 SIGINT、SIGTERM 只请求当前批段结束。调度器不接管飞控急停。

~~~sh
python -B -m tools.outdoor.course --stop "$BATCH"
python -B -m tools.outdoor.course status "$BATCH" --fast
python -B -m tools.outdoor.course status "$BATCH" \
  --manifest-sha "$MANIFEST_SHA" --release-sha "$RELEASE_SHA" --jobs-sha "$JOBS_SHA"
~~~

`status` 只读，默认重新流式核对所有已封实验文件的 SHA256。`--fast` 对非 JSON 实验文件只查长度，仍核对台账、JSON 和子进程日志，不能代替续跑时强制的完整复核。H 未全部封存前，进度输出不显示策略成绩。逐次原始评分都已落盘，按实验纪律在整批结束后统一打开。程序没有对本地文件加密。完整核对与归档前仍需保留全部日志。

## 顺序、恢复和缺失

运行池为 `runs/<run_id>/`，日志为 `logs/`，只写回执为 `ledger/`，历史暂停标记保留在 `pauses/`。机器锁与批次锁由当前子进程继承。父进程意外退出时活跃子进程继续持锁，避免同时启动下一题。原有实例租约和端口保护也保留。

| 回执 | 已经固定的事实 |
| --- | --- |
| claim | 已占号，绑定任务、模式、顺序、上一条摘要和实际安装构建 |
| flight | 已检查仿真退出状态，封存原始文件白名单的字节数和 SHA256 |
| scene | 绕障、林间、未知调用 `evidence --write` 的结果和文件摘要，其他类记无需场景回执 |
| seal | 独立调用 `flight_score.score` 后一次性保存的 `score.json` 摘要、进程、证据及结果分类 |

每个阶段的回执先于下一阶段启动。断点恢复时先核验连续前缀、已封文件和全部回执。首个无法证明退出的阶段按中断记录，不重新执行该阶段，保留已有目录和半份输出。其后尚未起动的分析步骤才可继续。完全没有运行目录、缺进程、缺 OGW、缺关键场景证据或缺评分均记 `missing`，保留编号和分母。策略失败与缺失分开记录。没有目录时不会编造 `attempt.json` 或评分。损坏的台账、来源矛盾、已有未来目录、改动的已封文件或未退出的实例都会阻止继续发车。

每次写入 `seal` 之前重新核对当前题的全部阶段回执、原文件和工作进程日志。评分必须逐项绑定 attempt、route、manifest、settings、processes、events、trajectory 七件原档，三类场景还需绑定 evidence。场景证明必须覆盖这七件和所有 OGW。原生时钟回执须覆盖 attempt、telemetry.launch、events 和 trajectory。缺项、多项或摘要错误都记证据缺失。已封输入在评分期间变化会阻止当前题封存和下一次发车。

## 归档与回归

终局按照[固定路线离线存证](flight-bundle.md)核验全量运行池，原始归档目录置于批次之外，同时保留调度台账及独立保存的最终链头。

~~~sh
python -B -m tools.outdoor.flight_bundle pack "$BATCH/manifest.json" "$BATCH/runs" "$DEST" \
  --plan "$BATCH/jobs.json" --frozen-sha "$MANIFEST_SHA" --release "$BATCH/release.json"
python -B -m unittest tests.outdoor.test_course
~~~

单测使用合成清单和受控假进程，覆盖 72 个作业分九段运行、只读复核、摘要篡改、阶段中断、停发与恢复、已安装版本和截止保护。合成结果只验证调度机制，不提供实飞证据。

Linux 还应核对父进程退出后，存活的直接子进程仍持有批次锁和机器锁，直至自行退出。下列用例只使用临时锁和限时空进程，不需要仿真环境。

~~~sh
PYTHONPATH="tests/outdoor:${PYTHONPATH:-}" python -B -m unittest test_course.Child.test_linux_child_keeps_machine_lock_after_coordinator_exit
~~~

## D2 非完整类别的开发压力测试

另用显式 `--development-panel` 仅接受 D 组、至少缺少一类的开发清单。只发 E2，严格沿用清单原顺序，仍检查几何去重、传感器参数一致性、静态核验、三份冻结摘要和单次调度回执。完整六类 D 和 H 均不能使用这个开关。

~~~sh
python -B -m tools.outdoor.course freeze "$DESIGN_D2" "$BATCH_D2" --release "$RELEASE" --development-panel
UAV_COURSE_D2="$DESIGN_D2" python -B -m unittest tests.outdoor.test_course.DevelopmentPanel
~~~

开发清单 `route-D2/manifest.json` 的 SHA256 为 `a6f32a69efab6b5120b1227bf155b94b9d1ea74390f40d2fcff97a28ae8eb129`。对应 7 条 E2 作业的 `jobs_sha` 为 `03cf68aeedca202358d69f3f26308c18f82d7f9928fdbaf0da6971c4732e0655`。该回归只读公开任务和静态文件摘要，在临时目录内用假进程验证分段 3+4 后再次续跑发车数为零。后续运行和归档命令与标准批次相同。
