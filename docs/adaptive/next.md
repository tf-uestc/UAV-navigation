# 下一阶段研究建议与在线实验指令

**优先问题**　原 A4 即将因无人可选或无站点结束时，B9 允许的一步恢复是否带来有效新观察及最终成功？主比较固定为 B9 对 B0。B8 对 B0 用来估计全程改写路线的收益和代价。三臂同题配对，不能用此次离线数值填入未来成绩。

## 已冻结的输入和判分

[机器可读协议](next/campaign.json)含全部 153 个作业、选定标注的摘要、参数和有序题号。[平面队列](next/queue.csv)和[时间费用表](next/forecast.csv)便于核对。B0 调用原 A，B9 仅接管中断，B8 完整组合。均使用 CabinLake、A、official4、qwen3.8-omni-flash、seed 42、150 动作、32 调用。不能以已知成败替换任何作业。

- 一题一组三臂，前 3 题为 45、29、25。26 组按 B0、B9、B8，25 组按 B8、B9、B0。B9 在中间，存在顺序混杂，实际完成顺序由动态调度决定。
- 三个动态槽位从 41451 起。温度达到 85 °C、剩余显存低于 512 MiB 或 CPU 占用达到 99% 等压力连续出现 6 次时，调度器降低容量。检查点恢复沿用清单和作业标识。基础设施错误按已有队列规则最多尝试 3 次，已完成的策略失败和误停不重跑。缺少完整封存时先调查。
- 主指标为原官方 SR，另报 OSR、SPL、DTS、碰撞、动作、调用、时间、转向、估费。报告同题的赢、输、平和配对区间、精确检验。另按开发与内部保留报告，不选最优子集。逐个核实 B9 新增观察能否产生合法目标框，是否出现误停或用尽预算。对比 B8 与 B9 时，指出两者同时改变多个模块。
- 核对模型返回、日志写入、评分和资源后再扩展场景。首三题属于正式队列，不重复计分。若任务未齐，应标明已完成分母、缺失题号和原因，不发布完整 51 题结论。

## 现在可以离线做的核查

在项目根目录，使用已装环境和本地标注。第二条验证清单，没有实际运行或费用。

```powershell
$Py = '..\uav-on\.venv\Scripts\python.exe'
& $Py run.py --platform airsim --scene CabinLake --mode official4 --variants B0 B9 B8 --schedule dynamic --workers 3 --tasks 51 --dry-run
& $Py tools/experiments/adaptive/online.py check --data outside/UAV-ON-data --out ../adaptive-navigation-results/reproducibility/dry
```

## 未来单独授权后的执行

只在已获授权的 x86 Linux GPU 环境执行。沿用[环境部署教程](../uav-on/pano90/deployment.md)准备 UE、AirSim 和数据。使用与本次核对一致的干净提交，设置 DATA、ENGINE、SETTINGS、OUT、UAV_ON_KEY_FILE 的私有路径。OUT 是本轮独立绝对路径，恢复时保持不变。UE_USER 默认 uavsim，CORES 默认 12。密钥文件保留在实例私有目录，不放到 OUT 或 Git。不能在 ARM 上运行 UE。

```bash
python3 tools/experiments/adaptive/online.py check --data "$DATA" --out "$OUT"
bash tools/experiments/adaptive/online.sh
```

仅在中断且原作业已停时恢复，禁止与上面的启动并行。

```bash
bash tools/experiments/adaptive/online.sh --resume
```

单独复核已封存的实际结果，核验任务标识、试次、哈希并重新评分。`online.sh` 也会在有结果时调用该脚本。

```bash
python3 tools/experiments/adaptive/online.py audit --campaign "$OUT" --out "$OUT/report"
```

审核 `progress.json` 中的 expected、sealed 和 pending。必须有 153 个唯一封存回合、三臂各 51 个且 pending 为空。`episodes.csv`、`totals.csv`、`paired_sr.csv` 和 `online.svg` 分别保存逐回合、汇总、配对和图形。检查中断时的全部尝试，成本还要加上未完成调用和准备时间。运行受阻时保持原始结果与队列，不放宽协议。

## 预算与外部验证

按历史 62 轮四视角和 102 轮补拍批次，以墙钟外推与理想三并发分别估计。153 回合约 4.04–6.17 小时，按 1.14 元/小时为 4.60–7.04 元，模型另约 3.15–4.07 元，合计约 7.75–11.11 元。以上未含初始化、排障、重试、服务涨价和低并发长尾。只是估算，不是本次支出或下次授权上限。若费用上限不足，先给出未覆盖风险。

完成 CabinLake 后，再从已授权的其他官方验证场景中选取一个开阔远距和一个密集遮挡场景。先固定标注版本、全体题号和分层，再冻结版本、预算和停止规则。保留 B0 与 B9 同题对照，按场景分别报告，再给出场景等权平均。不要用 CabinLake 的已知失败专门筛选外部任务。增加重复种子以分离模型服务和环境方差。

## 可粘贴的下一次 Goal

使用前填入本次单独授权的实例和硬性预算两项。不得将估算自动当作授权。

```text
/goal 请从 feat/adaptive-navigation 已核实的远端提交继续，阅读 docs/adaptive/next.md、report.md、next/campaign.json。仅使用我另行授权的 x86 Linux GPU 实例〔实例标识〕，租机与模型合计硬上限〔金额〕元。若这些授权缺失，只允许离线核查。禁止触碰真机、其他分支、原始数据及密钥内容。
在新目录核验官方环境、数据哈希和预算，用 online.py check 校验冻结队列。按 online.sh 对 CabinLake 的 B0、B9、B8 执行动态三并发 153 个正式回合，限制 150 动作和 32 调用，保持原判分。先检查最早完成的三个同题回合，保留其正式记录。遇中断按原清单 --resume，仅重试基础设施异常，模型失败计入成绩。控制流量，日志本地汇总，若预测将超支则安全停止并保留断点。
完成后用 online.py audit 复算所有封存记录，按 51 题配对报告成功变化、误停、退化、有效新增观察、资源与真实支出，标出缺失。仅增量回传小结果并校验哈希，确认数据持久化后按授权结束计费，保持 Jetson 状态不变。不要把离线或 Gazebo 成绩混入正式成绩。
```
