# H、J 静架测距盲测调用核对表

本表依据 `212abbe` 的程序接口和合成回归编写。已按源码提取命令行定义，分别用 H 和 J 参数静态解析 12 个入口的 34 项调用。没有运行留出采集、查询或判分。
每行给出一次独立调用，默认均不执行。执行者先核验上一行的证据，再选下一项。
命令以仓库根目录、Linux 工作目录和既有实验环境为前提。各次标准输出、错误、退出码与时间单独封存，
盲测期间只对外报告完整性和支出核验，预测值、检测状态、选择分布和成绩不用于后续选择。
不把本表作为可整段运行的脚本。

## 一组一套目录和固定量

命令采用 Bash 语法。大写变量由执行者在上一步独立核准后逐项给定，路径填本组绝对路径。`${A:?}` 等写法在变量为空时中止当前调用。

| 占位符 | 含义 | 进入下一步前必核 |
|---|---|---|
| `G` | 单独取 H 或 J | H 为 14×19＝266 站，J 为 16×19＝304 站。预留 J 只在已有授权时启用 |
| `A`、`B` | 首站根和按 R3 请求的二站根，例如 H 与 H6 | 同一组的不同目录。H6、J6 指二站目录。每个目录下的公开观测子目录名均须为 `sensor` |
| `S`、`T` | 分别对应 A、B 的侧站根 | 每个中央曝光恰有 `-l`、`-r` 两个侧站。左右侧不能跨组或跨站复用 |
| `R`、`ASK`、`R2ND`、`SEL` | 首站 Q0 预测、冻结请求、二站 Q0 预测、R6 合并结果 | 都是独立目录。首站和二站同题同 ID，切勿混放 |
| `FA`、`FB`、`C`、`W` | 首站与二站的 Q2 测距预测、二站五张补票工作区、F8 回放工作区 | 四者分开且独立于采集目录、单站预测和评分目录。旧档只读 |
| `N`、`K` | 首站机会数、二站实际采得的不同 ID 数 | F8 须 `0 < K = 冻结 R3 请求数`，逐 ID 相等。不能把 D 的 228 和 197 代入 |
| `QA`、`QB` | A、B 全量 Q2 清单摘要 | 每个 ID 按字典序，拼接 `<consensus.json 原字节小写 SHA256>  sensor/<ID>/consensus.json` 加 LF，两个空格，整串 UTF-8 再做 SHA256 |
| `BUY`、`M`、`F` | C 的 manifest 文件 SHA256、W 的 manifest 文件 SHA256、W 全量验证的决策流摘要 | 分别对应 `C/manifest.json`、`W/manifest.json`、`W/summary.json` 中的 `stream_sha`。试跑流摘要不能替代全量 |

首站的 `plan.json` 原字节 SHA256 必须等于 `judge.FROZEN[G]`。H 为
`724879a2acd4169d5cb00e96baeb38cbf57bb017343a5d93e5d876f3b9b256e3`，J 为
`738865becaa90d9d2d2e331da433c048ca00949c1c3656a1fb3114fbb90ab799`。
每一组先钉住源码、运行环境、原始观测、既有模型与预算。所有目录、摘要和下述参数写入外部登记。
H、J 各自核全量 ID 集及逐图 SHA256，防止重复影像跨组。空扫描、参考未核实或分支没触发都不更换机会。已拍未核实的参考仍保留原始传感文件和机会，
由原评分器标为不可评分。缺站、错 ID、链断或无法核实的扣费要单列中止受影响的后续路径，不得缩减分母。

## 首站、Q0 和 R0 至 R7

| 顺序 | 单步调用 | 检查后再继续 |
|---|---|---|
| 1 | `python -B -m tools.outdoor.acquire "${A:?}" --group "${G:?}"` | 直接实采。已有档案只核验。无 `--group` 时默认为 D，禁用仅 D 适用的 `--calibrate` |
| 2 | `python -B -m tools.outdoor.grounding "${A:?}/sensor"` | 只报目录数，须为 N。另核实际工单、帧和预算 |
| 3 | `python -B -m tools.outdoor.grounding "${A:?}/sensor" --execute` | 首站 Q0 用原 JPEG。逐站核 `detector.json`、原请求摘要和账单。无框也是合法检测结果 |
| 4 | `python -B -m tools.outdoor.infer "${A:?}/sensor" "${R:?}" --receipt detector.json --modes R0 R1 R2 R3 R4 R5 R7 --base R3 --negative` | 每个首站恰有这七条预测。R7 的基础测距方法固定为开发集已定的 R3，同站核负控。R6 需独立的二站过程 |
| 5 | `python -B -m tools.outdoor.active "${A:?}/sensor" "${R:?}" "${ASK:?}" --base R3` | 冻结 N 个请求文件。每条核 ID、base、整份 R 预测的 SHA256、决策、耗时。按原计划顺序只列 `review=true` 的行 |
| 6 | `python -B -m tools.outdoor.revisit "${A:?}" "${ASK:?}" "${B:?}"` | 直接实采二站。先核验请求完备性，后核二站工单、ID、位移、朝向、时序与证据链。只有本次 Q0 和 R3 的一个请求可改变机位 |
| 7 | `python -B -m tools.outdoor.grounding "${B:?}/sensor"` | 预查 K 个二站。对照请求表、缺站表与真实存档，不能只凭打印数量 |
| 8 | `python -B -m tools.outdoor.grounding "${B:?}/sensor" --execute` | 二站先取得 Q0 原始 JPEG 检测，后续五个窗口沿用它 |
| 9 | `python -B -m tools.outdoor.infer "${B:?}/sensor" "${R2ND:?}" --receipt detector.json --modes R3` | 二站逐 ID 核 R3 的输入、帧龄和拒绝。缺站仍保留原请求和费用，禁止重拍替代 |
| 10 | `python -B -m tools.outdoor.active "${A:?}/sensor" "${R:?}" "${ASK:?}" --base R3 --second "${R2ND:?}" --out "${SEL:?}"` | 原决定逐项重算，核 N 份 R6 结果及其与初始、第二次检测的绑定。无可选二站时保留原输出 |

- `acquire` 和 `revisit` 采集入口没有试运行开关。只允许既有静架隔离环境。
  主站、二站、侧站均须独立核 `plan.json`、`capture.jsonl`、逐次预约、会话与原件摘要。
  H/J 不接受旧 D 例外，跨重启最多三次，成功或用尽不得重置。勿向测距工具传入 `evaluation`。
- 零扫要求原件 `lidar.npz` 存在、无成员，两个索引均空。保留 `nscans=0` 和 `age_ms=null`。
  R3 可以拒测并按原规则产生请求。零扫本身不增拍、不删题。带戳零行的旧合成帧不能代替真实零扫。
  R7 有框时检查 `none/near_false/far_false/nan`。已有激光输出不可变，按原实现保留假近距的专门对照。
- `infer` 会跳过已有且 identity 匹配的预测。该字段只含 `sensor.json` 和所选检测回执原字节。
  须另核激光、图像、深度、侧站和预测文件。程序改变应另开目录冻结和复算。
  `active` 按现存观测遍历，必须在外部对照全量计划，无需也不得另跑以 Q2 触发的 R6 或新定一组机位。

## 已测的二站复用于 F8

若首站六票、侧站或预测早已按同一版本封存并独立通过，则复用经核验的原件。每一步都须满足当前权限、
时限、剩余预算以及同一账本的约束。预查不承诺能够采集或付费。

| 顺序 | 单步调用 | 检查后再继续 |
|---|---|---|
| 11 | `python -B -m tools.outdoor.grounding "${A:?}/sensor" --scale 2` | 首站放大票数须覆盖 N |
| 12 | `python -B -m tools.outdoor.grounding "${A:?}/sensor" --scale 2 --execute` | 核每站同次 PNG 的 `scale2.json` 和账单 |
| 13 | `python -B -m tools.outdoor.tile_detect "${A:?}/sensor"` | 每站四个窗口，预查上限 4N |
| 14 | `python -B -m tools.outdoor.tile_detect "${A:?}/sensor" --execute` | 核 `tile0.json` 至 `tile3.json` 的像素变换、请求与账单 |
| 15 | `python -B -m tools.outdoor.consensus "${A:?}/sensor"` | 由六份原件聚合至 `consensus.json`，独立重建 QA |
| 16 | `python -B -m tools.outdoor.stereo_fixture "${A:?}/sensor" "${S:?}"` | 首站侧站数量为 2N，记录计划摘要 |
| 17 | `python -B -m tools.outdoor.stereo_fixture "${A:?}/sensor" "${S:?}" --execute` | 逐站核 `side.json`、左右图和会话，连同中央原文件摘要 |
| 18 | `python -B -m tools.outdoor.stereo_fixture "${B:?}/sensor" "${T:?}"` | 二站侧站数量为 2K，记录独立计划摘要 |
| 19 | `python -B -m tools.outdoor.stereo_fixture "${B:?}/sensor" "${T:?}" --execute` | 核对同一规则。两套正式侧站均不用 `--pilot`，它会截短并固定计划 |
| 20 | `python -B -m tools.outdoor.infer "${A:?}/sensor" "${FA:?}" --receipt consensus.json --modes F4 F4N --lateral "${S:?}/sensor" --negative` | 首站检查 N 个文件、侧站摘要与负控，F8 初始输出只读 F4 |

二站已有 Q0。余下五张补票只通过下表的 `second_calls` 处理。
不另开二站放大、切片或 F6 采购，不改原 Q0。下表始终用这一组位置和参数。

`A/sensor B/sensor R ASK C --count K --q2-sha QA`

| 顺序 | 单步调用 | 检查后再继续 |
|---|---|---|
| 21 | `python -B -m tools.outdoor.second_calls "${A:?}/sensor" "${B:?}/sensor" "${R:?}" "${ASK:?}" "${C:?}" --count "${K:?}" --q2-sha "${QA:?}" --prepare` | 生成全量冻结清单。核 N、请求 ID、K、`missing=[]`、上限和预算，再取 BUY |
| 22 | `python -B -m tools.outdoor.second_calls "${A:?}/sensor" "${B:?}/sensor" "${R:?}" "${ASK:?}" "${C:?}" --count "${K:?}" --q2-sha "${QA:?}" --manifest-sha "${BUY:?}" --execute --pilot` | 同一清单排序前八个实际二站，仅限经批准的采购 |
| 23 | `python -B -m tools.outdoor.second_calls "${A:?}/sensor" "${B:?}/sensor" "${R:?}" "${ASK:?}" "${C:?}" --count "${K:?}" --q2-sha "${QA:?}" --manifest-sha "${BUY:?}" --verify --pilot` | 复核试跑、票据和账单，核准后方可继续 |
| 24 | `python -B -m tools.outdoor.second_calls "${A:?}/sensor" "${B:?}/sensor" "${R:?}" "${ASK:?}" "${C:?}" --count "${K:?}" --q2-sha "${QA:?}" --manifest-sha "${BUY:?}" --execute` | 同一工作目录、账本及上限，复用试跑原票 |
| 25 | `python -B -m tools.outdoor.second_calls "${A:?}/sensor" "${B:?}/sensor" "${R:?}" "${ASK:?}" "${C:?}" --count "${K:?}" --q2-sha "${QA:?}" --manifest-sha "${BUY:?}" --verify` | 核 `count=complete=K`、`pending_units=0`、`missing=[]`，全量 `stream_sha` 必须等于独立计算的 QB |
| 26 | `python -B -m tools.outdoor.infer "${B:?}/sensor" "${FB:?}" --receipt consensus.json --modes F4 F4N --lateral "${T:?}/sensor" --negative` | K 份双模式预测须对应二站侧图与原生深度。检查有框时 F4N 五项负控及其 F4 原值 |

`second_calls` 的 `--count` 必须是正数。该工具允许记录未拍到的已请求站，F8 要求完整二站集合。
只要不齐，就保留全部请求和失败记录，不能把 K 缩小后冒充 F8 完整。
二站补票增量上限为 16,000,000 计费单位，即 1.6 元，且受跨实验总额及实际剩余授权约束。
`F8-<BUY>-` 为新增票前缀。账单摘要须唯一、实扣可查，历史 F6/F8 前缀的缓存还受
`f8._votes` 与 `freeze` 的归属校验。冲突时先核原始账单，不得改前缀或重复购买。

## 冻结 F8、F8V、F8N、F8VN

参数顺序固定。A、B、S、T 传 `sensor` 子目录，R、ASK、FA、FB、W 传目录本身。
程序只重放已有票据，共享账本以只读方式核验。

`A/sensor B/sensor R ASK FA FB S/sensor T/sensor W --consensus-sha QA --second-sha QB --purchase-sha BUY`

| 顺序 | 单步调用 | 检查后再继续 |
|---|---|---|
| 27 | `python -B -m tools.outdoor.f8 "${A:?}/sensor" "${B:?}/sensor" "${R:?}" "${ASK:?}" "${FA:?}" "${FB:?}" "${S:?}/sensor" "${T:?}/sensor" "${W:?}" --consensus-sha "${QA:?}" --second-sha "${QB:?}" --purchase-sha "${BUY:?}" --prepare --limit 8` | 清单仍为全组。核 `N`、`captured=K`、四条触发列表、代码与程序版本、Q2 及账单，取 M |
| 28 | `python -B -m tools.outdoor.f8 "${A:?}/sensor" "${B:?}/sensor" "${R:?}" "${ASK:?}" "${FA:?}" "${FB:?}" "${S:?}/sensor" "${T:?}/sensor" "${W:?}" --consensus-sha "${QA:?}" --second-sha "${QB:?}" --purchase-sha "${BUY:?}" --manifest-sha "${M:?}" --execute --limit 8` | 仅限前八个首站决策，保留 `pilot.json` |
| 29 | `python -B -m tools.outdoor.f8 "${A:?}/sensor" "${B:?}/sensor" "${R:?}" "${ASK:?}" "${FA:?}" "${FB:?}" "${S:?}/sensor" "${T:?}/sensor" "${W:?}" --consensus-sha "${QA:?}" --second-sha "${QB:?}" --purchase-sha "${BUY:?}" --manifest-sha "${M:?}" --verify --limit 8` | 校验所有原始输入与试跑决策 |
| 30 | `python -B -m tools.outdoor.f8 "${A:?}/sensor" "${B:?}/sensor" "${R:?}" "${ASK:?}" "${FA:?}" "${FB:?}" "${S:?}/sensor" "${T:?}/sensor" "${W:?}" --consensus-sha "${QA:?}" --second-sha "${QB:?}" --purchase-sha "${BUY:?}" --manifest-sha "${M:?}" --execute` | 全量产出 N 份决策，逐 ID 都须含四个分支 |
| 31 | `python -B -m tools.outdoor.f8 "${A:?}/sensor" "${B:?}/sensor" "${R:?}" "${ASK:?}" "${FA:?}" "${FB:?}" "${S:?}/sensor" "${T:?}/sensor" "${W:?}" --consensus-sha "${QA:?}" --second-sha "${QB:?}" --purchase-sha "${BUY:?}" --manifest-sha "${M:?}" --verify` | 复算 R3、F4、F4N、控制与决策流，核 `W/summary.json` 取 F。不可只采用首次执行输出 |

F4N 的有框负控包含 `none/near_false/far_false/nan/jitter`，无框时不伪造负控。
F8 的 `CODE` 固定多个源码摘要，并校验预测设置、OpenCV、输入及原始回执。
清单内代码、输入或已计费工单变化都应停止并追溯。确需获准的新复算在新 W 另行冻结，
不能覆盖原预测、改签旧清单或以新目录规避预算。无检测、无扫的真实站也在原目录中核验。

## 仅准许开封后独立评分

以下入口读取参考值且会打印结果。盲测阶段不得调用。评分输出分别放在空目录 `OUT0`、`OUT6` 和 `OUT8`。
每一步先核验所有上游封存摘要，完成后再核分母、失效和费用。普通 `judge` 遇到缺预测可记为 `missing_packet_or_receipt`，命令正常退出不能替代完整性核验。

| 评分范围 | 单步调用 | 易错点 |
|---|---|---|
| R0 至 R5、R7 | `python -B -m tools.outdoor.judge "${A:?}" "${R:?}" "${OUT0:?}"` | 禁用 `--select`，它只允许从完整 D 的 228 站选基础测距方法。普通判分另须外核冻结计划 |
| R6 | `python -B -m tools.outdoor.revisit "${A:?}" "${ASK:?}" "${B:?}" --decisions "${SEL:?}" --out "${OUT6:?}"` | 必须同时给 `--decisions` 与 `--out`。漏 `--out` 会进入实采。外核 ASK 与 B 工单，评分分支本身不重读 ASK |
| 四条 F8 分支 | `python -B -m tools.outdoor.f8_score "${A:?}" "${B:?}" "${S:?}" "${T:?}" "${W:?}" "${OUT8:?}" --manifest-sha "${M:?}" --stream-sha "${F:?}"` | 与推理相反，这里传四个完整根目录。程序核 `judge.FROZEN`、完整机会集合、二访行程、左右图和原始摘要 |

独立 F11 的 `single_replay` 默认计数仍为 D 的 228，不能用于核验本表的 R0–R7 与 F8。
若分开核 F11，使用独立预测目录，按已冻结清单显式给出 `--count`、`--sensor-sha` 和 `--sweeps`，
总扫数必须来自真实索引，不可默认每站五扫。
