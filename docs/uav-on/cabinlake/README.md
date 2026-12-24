# CabinLake 单场景评测总结

在固定的 20 个任务中，A4 的成功率最高（6/20），同时平均用时最短（170 秒）。A8 有 10 轮进入过成功范围，只有 2 轮成功。D4、D8 分别比同视角的 A 少成功 2 轮。样本量小，每任务仅运行一次，且 D 同时增加重拍、历史信息与动态 Prompt，当前结果没有证明动态问题能提高成功率。

## 结果

| 组别 | 成功数 | SR | OSR | DTS（米） | SPL | 秒/轮 |
|---|---:|---:|---:|---:|---:|---:|
| A4 | 6 | 30% | 35% | 52.52 | 28.50% | 170 |
| A8 | 2 | 10% | 50% | 44.05 | 10% | 290 |
| D4 | 4 | 20% | 30% | 88.56 | 20% | 266 |
| D8 | 0 | 0% | 20% | 67.43 | 0% | 320 |

四项指标均通过作者 classify_metric.py 复核。作者脚本 OSR 行括号中的数字只列出仅满足 oracle 的额外任务数，百分比包含成功的任务。终止原因依据项目动作日志。官方脚本对自定义提前中止的分类不适合解释本项目的失败原因。

[原论文表 2](https://arxiv.org/pdf/2508.00288#page=8) 的 AOA-F 在全评测集上 SR 为 7.30%，OSR 为 17.50%，DTS 为 48.37，SPL 为 4.06%。本次保留首批 3 个任务，从同场景其余任务中选择距离在 (20, 50] 米的样本，按标注面积除以起距平方降序补足 17 个。样本难度、模型和观测条件不同，不能宣称超过论文结果。首批单独统计为 0/12，后补部分为 12/68。合并的 80 轮包含四个方法，不能当作一个算法的分数。

## 失败与下一步

- 37 轮步数耗尽，15 轮没有候选点，10 轮重复返回无效选点，1 轮其他输出校验失败，3 轮用尽调用额度，2 轮阈值外误停。没有碰撞或基础设施中断。
- 八视角完整扫描需消耗 21 步。A8、D8 转向占比分别约 89%、86%。建议优先在已见候选时测试局部复核，减少整圈重扫。
- 动态问题传递核实 206 次。下一轮加 C 组以隔离历史信息与动态 Prompt 的贡献。单独回放无候选及无效选点，分别验证几何回退与模型回复修复。

## 费用与数据

共 992 次模型请求。正式运行 5 小时 48 分 45 秒，租卡 ¥6.63，按[百炼公开价](https://help.aliyun.com/zh/model-studio/model-pricing)估算 API ¥1.95，未四舍五入合计约 ¥8.57。租卡按 ¥1.14/小时，不含环境配置、等待和核验时间。自首次成功 SSH 检查约 21:31 至次日 03:49 关机约 6 小时 18 分，含部署及核验的租卡加 API 估计约 ¥9.13，开机到首次登录的时间另计。以平台账单为准。


![四组轨迹终点与动作预算](overview.png)

## 复现

基于 f86ef48 加本分支的 SimpleFlight 起飞修复。飞行前等待落稳与起飞完成，释放默认位置保持，检查起点位置偏差不超过 0.5 米、偏航偏差不超过 3 度。四组 manifest 记录评测源码哈希和任务 ID。selection.txt 按实际顺序列出目标与距离。episodes.csv、diagnostics.csv 和 summary.csv 分别记录逐轮成绩、诊断和汇总。

按[部署说明](../README.md)准备 Python 3.8、官方源码、标注和 CabinLake 场景并以普通用户启动仿真器。以下命令在仓库根目录运行，使用独立结果目录。通过环境注入 VLM_API_KEY，模型固定为 qwen3.8-omni-flash。两条 run 会产生 API 费用。请使用全新输出目录进行独立复现，保留已有目录可断点续跑。

```bash
set -eo pipefail
export PYTHONPATH="$PWD/tools/phase2"
export CABINLAKE_OUT="$PWD/test-results/cabinlake"
T="$PWD/tools/experiments/cabinlake"
mkdir -p "$CABINLAKE_OUT"
python "$T/pilot.py" probe
python -u "$T/pilot.py" run | tee -a "$CABINLAKE_OUT/experiment.log"
python -u "$T/twenty.py" run | tee -a "$CABINLAKE_OUT/twenty.log"
python "$T/twenty.py" check
```

首批结果通过校验后复制至 twenty 目录，余下 68 轮按同一预算执行。原实验的图表脚本依赖本批次的日志格式和定价，interpretation20.html 为本批次人工分析，不能套用到新实验。重建本批次报告时进入含 twenty、experiment.log 和 twenty.log 的原始归档目录，依次运行以下命令。原始图像、模型回复与大型日志独立保存在本地。

```bash
python "$T/audit20.py"
python "$T/diagnose.py"
python "$T/overview.py"
python "$T/publish20.py"
```
