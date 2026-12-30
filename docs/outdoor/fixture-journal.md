# 静态采集的累计尝试与断点

主站 `acquire.process`、调用同一入口的二访 `revisit` 和侧站 `stereo_fixture.collect` 共用 `fixture_journal.py`。调用方式、传感器数值、参考定义、双目位移和后续估计方法保持原样。范围限于静架采集，独立地形测量和高分辨率装置沿用各自的记录格式。

## 复用原目录

每次使用相同冻结计划与原输出根目录。单根同时只允许一个写入者，`.capture.lock` 使用操作系统文件锁。重启时先核对规范化 `plan.json` 的字节和站名唯一性，再重放 `capture.jsonl`。主站及二访按 `id`，左右站各按自己的 `name` 计数。尝试从 1 开始连续递增。成功即封存，第三次失败也封存。其余站仍按计划采集，结束时有缺站则非零退出并列出缺件。重启不会再次启动已完成或耗尽的站。

每个 `ue-<纳秒>` 会话必须是单个 CabinLake 渲染进程。现场 RPC 设置与落盘设置一致，使用 ExternalPhysicsEngine、SimpleFlight、原雷达配置，禁止 PX4 或 EGO。原 `settings.json`、`processes.jsonl` 和规范化 RPC 回报 `reported.json` 的逐文件 SHA256 随每次预约保存。需要归档上述文件、根计划、总日志、完整 `.attempts` 和已发布数据，不能在拷贝时遗漏隐藏目录。

## 预约、封存和发布

- 站点采集前，独占新建 `.attempts/<站名>/<序号>/start.json`，写盘并同步。内容包含 `id` 或 `name`、`attempt`、`engine`、`engine_sha`、`started_ns`、`plan_sha`、`station_sha` 和 `prefix_sha`。摘要依次绑定计划、该行工单和此前总日志的完整字节。
- 当前尝试的传感和评估文件先落在该次目录。终态 `result.json` 保存预约字段、`elapsed_s`、主站 `stored` 或侧站 `ok` 及全部成功成员 `hashes`。失败记录错误与已有残件的 `partial_sha`，保留原件。总日志每次一行，内容是对应终态的规范 JSON 加单个换行。
- 先核验完整成员并同步总日志，再发布评估目录或侧站检查文件，最后发布 `sensor/<站名>`。正常消费方只读已发布的 sensor，不能读预约、评估或检查目录。已提交而缺少末行或中途断电时只恢复同一份回执及剩余发布，禁止覆盖或再拍。只有预约而没有终态则记为 `interrupted` 并用掉该序号。此时 `recovery_wall=true`，耗时含停机间隔，不能当作精确采集延迟。
- 第三次已经成像但参考仍不可靠时，按原规则保留传感和评估两部分。主日志单列 `reference_verified=false`、`unscorable_reference=true`。参考真值不决定算法能否看到观测。保留机会分母与缺参考项，不把该项视作有效精度样本。实际拍摄失败则不发布任何传感包。
- 旧格式只兼容预定 D 标识，逐项核已有有效记录并累计既有失败。旧侧站核原两件会话摘要，旧主站没有现场会话证据时不补造。H/J 不允许降级为旧记录。截断、站名或序号不符、双份文件、摘要不一致和多个未结预约均拒绝继续。目录内摘要不能替代独立留存的外部摘要。

离线合成回归命令为 `python -B -m unittest -v tests.outdoor.test_fixture_journal tests.outdoor.test_stereo_fixture`。覆盖首次预约后中断、双目录发布中断、旧记录恢复、耗尽、现场配置不符、文件或日志篡改、并发写与缺参考保留。
