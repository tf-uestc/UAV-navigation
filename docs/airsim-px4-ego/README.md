# AirSim 连续导航开发记录

建议先打开 [交互报告](reports/index.html) 理解原来的导航路线和本次变化。GitHub 网页会显示源码，可将单个 HTML 文件保存到本地直接打开，所有图表都已内嵌。

| 想解决的问题 | 入口 |
|---|---|
| AirSim 适配与 Gazebo 有什么关系 | [四类仿真证据](simulation/README.md) |
| 现有系统能运行到哪一步 | [研究与开发报告](reports/综合研究及开发报告.md) |
| 数字能否复核 | [试验清单](tests/验收清单.md) · [汇总数据](metrics/evidence.json) · [机载试验记录](jetson) |
| 如何在 Jetson 复验 | [复现与故障记录](reproducibility/复现.md) |
| 上 3080Ti 后先做什么 | [部署与实验教程](deployment/AutoDL部署与实验.md) · [实验队列](configs) |
| 如何继续下一轮 | [下一次 Goal 指令](下一次Goal.md) |

## 当前结论

原来的四相机导航现在可以输出连续运动意图。已在机载电脑验证 EGO 真实样条的读取、合成反馈跟踪、跨高度重建地图、受阻拒绝、只读仿真飞控遥测和原 Gazebo 闭环。AutoDL 本轮未启动，AirSim 打包场景尚未渲染，新后端没有可报告的正式任务成功率。请保留这条结论与实验表格一起引用。

完整开发资料保存在 Windows 独立结果目录 `airsim-px4-ego-results`。仓库只保留代码、精简证据和说明。
