# 固定路线的离线存证

只在本批所有进程结束、日志关闭、场景证据落盘后运行。程序不启动仿真、不联网、不调用控制器、不改原目录。输出目录位于运行池外。保留原目录和全部原包，日常只传 review.tar.gz 和 receipt.json。另从首轮标准输出独立保存 receipt_sha。

## 输入和运行

每次尝试位于 RUNS_ROOT 下以 run_id 命名的一级目录。正式批次使用冻结的规范 JSON 路线清单和独立作业清单 jobs.json。后者为数组，每项严格包含 run_id、route_id、mode，按预排顺序登记所有成功、失败、中断、未执行和重试。每次尝试用独立 run_id。以下为开发例子。

~~~json
[
  {"run_id":"dline01","route_id":"D-straight-a19d0aedf355","mode":"E2"},
  {"run_id":"dline02","route_id":"D-straight-a19d0aedf355","mode":"E2"},
  {"run_id":"dlineE0a","route_id":"D-straight-a19d0aedf355","mode":"E0"}
]
~~~

~~~sh
python -B -m tools.outdoor.flight_bundle pack MANIFEST RUNS_ROOT DEST --plan jobs.json --frozen-sha SHA256 --release RELEASE.json
python -B -m tools.outdoor.flight_bundle verify DEST --receipt-sha RECEIPT_SHA256
python -B -m tools.outdoor.flight_bundle verify LOCAL_DEST --review-only --receipt-sha RECEIPT_SHA256
~~~

开发集 D 可省略清单摘要，或从混存目录精确点名已知的尝试。

~~~sh
python -B -m tools.outdoor.flight_bundle pack route-D/manifest.json RUNS_ROOT DEST --only dline01 dline02 dlineE0a
~~~

程序不枚举运行池。只有显式登记的名字可能被访问。名称不得含路径分隔符，不允许链接。尝试元数据须与作业、所在目录、路线和清单相符。作业清单已指定身份而 attempt.json 损坏时，只有冻结清单和对应路线同时相符才接收其余部分。错题、身份不明或目录缺失均保留编号。所有清单路线与三模式的笛卡尔积进入 matrix.json。以实际 started_ns 选首试，缺时间的已登记尝试使首试不确定。没有作业记录的额外重试无法由目录外推，应将 plan_sha 与独立执行台账核对。

正式批次将飞行时使用的发布清单原件以 --release 指定，多个构建可重复传这个参数。每份清单只能是项目相对文件名到十六进制 SHA256 的映射。工具不解析这些名称所指的文件。先核对 attempt.json 中 builds 的规范摘要与 build_sha，再用 builds.release 匹配清单原始字节摘要。仅匹配的清单以 release.json 写入对应的原包，不随轻包传源码或发布文件清单。不匹配或缺少清单时仍保存原始尝试，并在 release_missing 中按编号列出。

## 两层档案

- raw/000001.tar.gz 等按作业顺序编号，保留原始字节。白名单限 attempt、manifest、route、settings、field、ports、host、evidence、scene-verification 和已有 score、score_review 的 JSON，processes、resources、events、trajectory 的 JSONL，实际 MAVROS 配置 telemetry.launch，planner、px4、mavros、ue、ue-tail 的日志，witness 下 UUID 命名的 OGW，以及 sitl/log 或 sitl/rootfs/log 中标准时间或序号命名的 PX4 ULog。运行时未启用 ULog 时显式记录空表。命令、改目标、注入与故障响应随 events.jsonl 一并保留。
- v2 同时在原包和轻包保留实装的 telemetry.launch。正式批次、声明 native_clock 的开发批次及含 boot_sample 或时钟校验事件的尝试都要求该文件。diagnostics.json 中 native_clock 绑定 attempt.json、telemetry.launch、events.jsonl、trajectory.jsonl 的完整 SHA256，核对原始 boot_sample 条数、全部样本规范摘要、闭合状态及 15 ms 准入门槛。完整时钟复验只使用原包四文件。早期无该事件的 D 样本标记为无需核验。旧 v1 归档保留原件，不能作为 v2 复用。
- 只读所列实验文件。排除 ROS 环境转储、SITL 启动脚本、场景资源、其他目录、任意扩展名和凭据文件。白名单输入仍按块检查常见凭据格式，命中即隔离整次尝试，不回显内容。固定路线实验无模型调用，不能将模型会话或含秘密的通用运行目录充作固定路线尝试。
- review.tar.gz 内含 manifest.json、plan.json、index.json、matrix.json 和 scores.jsonl。分数按编号逐项重新计算，缺分保留 null。attempts/000001/ 下原样保留可用的轨迹、配置、进程、资源和证据文件。diagnostics.json 记录事件计数、OGW 会话、ULog、异常及失败日志尾部和警告摘录。
- events.key.jsonl 逐行原样保留全部 velocity_command、规划和切换、动态、故障、boot_reject、timesync_start 与 timesync_final 等事件。省去高频 lidar_sent 和 rolling_reference。boot_sample 仅留首尾、第 100、200 等帧及相同来源同一毫秒的冲突双方。boot_indices 是从零开始的原始事件文件行号。轻包不用于替代完整 OGW 或完整时钟审计。
- 绘图用 trajectory.jsonl 中的真实 sim_ns 减 flight_begin.sim_ns 后除以 1e9 得到秒。NED 转 ENU 取 [y,x,-z]，速度取 velocity_ned 的欧氏模。保留重复戳、全部碰撞、飞行前后和制动样本。控制发送时间 sent_s 独立采用单调时钟，禁止直接与仿真秒相减。

## 复核与判读

逐文件流式计算字节数和 SHA256。索引将清单摘要、作业摘要、每次状态和原包摘要依次连接。生成后重读每个压缩包和全部成员并核对摘要、边界、类型、名称、重复项、结束块及 gzip 校验，再发布完整目录。再次 pack 到同一目录会复核原包、轻包、源文件和重算结果，有变化即拒绝复用，绝不覆盖。独立 verify 仅需 Python 标准库。只验轻包会明确标记 review_only。未独立保存 receipt_sha 时只能验证内部一致性，无法防范整套文件连同回执一起替换。

| 字段 | 含义 |
| --- | --- |
| flight_code | 0 为程序报告完成，1 为程序失败，2 为预定故障响应通过，3 为无终态。 |
| capture_code | 0 为所需记录齐全，10 为缺少或无法确认部分数据，11 为目录缺失，12 为身份不明或不可读，13 为敏感或不安全来源，14 为评分器异常。 |
| score_passed | 独立飞行分数是否达标。0 次程序失败不代表满足巡航等约束。 |
| fully_captured | 所有固定路线与三模式均有登记且每次采集状态为 0。任何缺口关闭批次通过判定。 |
| archive_complete | 在完整采集基础上，所有尝试还有对应的发布清单原件。缺少发布清单会标记归档不全，不修改独立分数。 |

命令退出码 0 只表示所选范围的封包或复核操作成功，批次仍可能包含失败和缺口。退出码 4 表示输入、存储或校验错误。
