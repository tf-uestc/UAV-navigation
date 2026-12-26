# 从原始证据复核成绩

本批结果目录中的 `server` 是远端实验目录快照，含 `raw`、`state.db`、`manifest.json`、采样、日志和逐轮 CSV。`metrics` 与 `reports` 由本地分析脚本生成。版本库只保留汇总、代表性图片和重建工具，原始图像、完整提示及请求留在实验归档。

## 按顺序复算

从仓库根目录执行。将 `root` 换成 Windows 归档的实际位置。按[部署说明](deployment.md)准备官方源码和验证标注。建议在空的输出目录里复算，避免上一次的部分导出污染官方计数。命令不调用模型。Windows 使用 PowerShell 时请改用对应的环境变量与路径写法。

```bash
root=../uav-on-pano90-results
T=tools/experiments/pano90
export PYTHONUTF8=1
python "$T/verify_download.py" "$root/server"
python "$T/audit.py" "$root/server" "$root/metrics"
python "$T/stats.py" "$root/server" "$root/metrics" --hourly 1.14
python "$T/diagnostics.py" "$root/server" "$root/metrics"
```

1. [传输校验](../../../tools/experiments/pano90/verify_download.py)核对 102 个唯一组合、封存文件和服务器文件清单。每个增量包还单独检查传输前后的 SHA-256。最终包携带独立数据库副本及输出目录外的调度日志，包校验覆盖这些附加文件。
2. [逐轮审计](../../../tools/experiments/pano90/audit.py)检查数据库、配置、标注、文件哈希、动作、碰撞、重置、视角与时间戳、真实请求和接收问题。用项目评分代码重建每一步的轨迹和终止判定。分别导出两组数据，运行上游 `utils/classify_metric.py`，比对 SR、OSR、SPL 和 DTS。上游脚本使用导出目录分类，不会在仿真器内重新执行动作或独立检测碰撞。复算的是项目记录与官方汇总口径的一致性。
3. [统计脚本](../../../tools/experiments/pano90/stats.py)输出全量、排除阈值内起点和历史固定子集的三套配对统计。分类按初始方向、三维距离、标注尺寸及目标名。`scheduler.json` 同时记录真实调度与两次离线排队模拟。模拟使用同一领取顺序与实际有效耗时，不会额外启动导航。
4. [诊断脚本](../../../tools/experiments/pano90/diagnostics.py)在评分后使用标注做几何对照。`steps.csv` 逐观测记录选点、核验与偏差，`reviews.csv` 将复拍前的名义朝向映射到复拍后最接近的视角。`prompts.csv` 记录接收和生成的问题。精确请求体在单次尝试的 `calls` 中，以 gzip 保存，不含鉴权头。
5. 对未完成快照仅使用 `audit.py --partial`，单独写中间目录。`verify_download.py` 只接受最终快照。正式结果不能用部分模式替代。

## 生成论文图和本地报告

如需包含 A4、D4 的四视角全量对照，先执行[补集复算](official4.md)。仅复核补拍组时可以跳过，生成程序按目录自动识别。

作图环境使用 Python 3.12、Matplotlib 3.10.3、NumPy、Pillow 和微软雅黑或 Noto Sans CJK SC。将绘图依赖与仿真器的 Python 3.8 环境隔离。报告读取本次[研究说明](notes.json)和自动计算的统计量。变更样本或协议时，须先复核这些人工案例，另传 `--notes 文件`。

```bash
python "$T/figures.py" "$root/server" "$root/metrics" "$root"
python "$T/report.py" "$root/server" "$root/metrics" "$root"
node "$T/workbook.mjs" "$root/metrics" "$root/reports" "$root/logs/sheet-qa"
node "$T/check_html.mjs" "$root"
```

最后一步使用 Node 内置模块模拟本地报告的筛选、翻页和逐任务展开，检查 A、D 两条轨迹、地图、图片及表格链接。此检查覆盖交互逻辑和文件完整性，页面排版另行目检。

`workbook.mjs` 需使用提供 `@oai/artifact-tool` 的 Node 环境。Excel 核心汇总由逐轮数据公式生成，配对检验、分层和置信区间来自离线计算。脚本重新打开工作簿，核对表格、公式和费用参数。`reports/index.html` 无外部脚本或服务器依赖，需保留相邻目录结构。打开后可按目标名、任务编号、方向、大小和配对结果筛选，查看双轨迹、视角原图与选点记录。

## 离线测试

```powershell
$env:PYTHONUTF8='1'
$env:PYTHONPATH='tools/phase2'
foreach ($suite in 'uavon','refactor','offline','localization') {
    python -m unittest discover -s "tests/$suite" -v
    if ($LASTEXITCODE -ne 0) { throw "Failed $suite" }
}
```

`tests/uavon/test_scheduler.py` 覆盖共享队列 102 个模拟任务、并发认领、异常、超时、降档和恢复。`test_panorama.py` 检查视角外参、航向、地图、陈旧帧、中断与 D 组独立复拍。`test_analysis.py` 验证配对、置信区间、预算分母、排队模拟和重复任务拒绝。Windows 回归不能代替 Jetson 的在线飞行或 Gazebo 实测。
