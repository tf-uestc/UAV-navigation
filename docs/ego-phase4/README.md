# 第四阶段 · 连续导航补测

**新增 36 题**　P3 修复版 2/36，P1 修复加雷达 10/36。P1 修复加雷达多成功 8 题。

先看 [交互式报告](index.html)，选择同一题即可同步回放两条路径、距离曲线和决策过程。详细指标、配对变化和费用见 [研究报告](研究报告.md)。

**建议继续以原 P1 作为连续导航主基线。** 两个 P1 版本在 51 题上都成功 13 题。原 P1 的 SPL 为 23.71%，修复加雷达为 23.47%。修复加雷达把规划终止从 20 题降到 6 题，但平均航程从 75.5 米增至 113.3 米，平均每题多用 127.4 秒，合计多调用模型 45 次。建议保留这组做局部规划研究。两组修复方案之间的差异同时包含提示策略和传感器，不能单独归给雷达。

建议先看 [14 题](plots/case-14.svg) 的不确定性决策、[39 题](plots/case-39.svg) 的进圈后漏停和 [49 题](plots/case-49.svg) 的无候选补看。在交互报告里点“由胜转败”的题数，可以单独比较原版和修复版。

先比较第四阶段的 36 题，再查看第三阶段的 15 题。修复版本合计覆盖 51 题，其中旧 15 题地标字段必填，新增 36 题允许省略。原 P1 与原 P3 全部复用第一阶段。

![配置对照](plots/comparison.svg)

## 分题航迹

[00](plots/case-00.svg)　[01](plots/case-01.svg)　[02](plots/case-02.svg)　[03](plots/case-03.svg)　[04](plots/case-04.svg)　[05](plots/case-05.svg)　[06](plots/case-06.svg)　[07](plots/case-07.svg)　[08](plots/case-08.svg)　[09](plots/case-09.svg)　[10](plots/case-10.svg)　[11](plots/case-11.svg)　[12](plots/case-12.svg)　[13](plots/case-13.svg)　[14](plots/case-14.svg)　[15](plots/case-15.svg)　[16](plots/case-16.svg)　[17](plots/case-17.svg)　[18](plots/case-18.svg)　[19](plots/case-19.svg)　[20](plots/case-20.svg)　[21](plots/case-21.svg)　[22](plots/case-22.svg)　[23](plots/case-23.svg)　[24](plots/case-24.svg)　[25](plots/case-25.svg)　[26](plots/case-26.svg)　[27](plots/case-27.svg)　[28](plots/case-28.svg)　[29](plots/case-29.svg)　[30](plots/case-30.svg)　[31](plots/case-31.svg)　[32](plots/case-32.svg)　[33](plots/case-33.svg)　[34](plots/case-34.svg)　[35](plots/case-35.svg)　[36](plots/case-36.svg)　[37](plots/case-37.svg)　[38](plots/case-38.svg)　[39](plots/case-39.svg)　[40](plots/case-40.svg)　[41](plots/case-41.svg)　[42](plots/case-42.svg)　[43](plots/case-43.svg)　[44](plots/case-44.svg)　[45](plots/case-45.svg)　[46](plots/case-46.svg)　[47](plots/case-47.svg)　[48](plots/case-48.svg)　[49](plots/case-49.svg)　[50](plots/case-50.svg)

## 数据与复核

[协议](protocol.md)　·　[排队顺序](queue.csv)　·　[历史依据](history.md)　·　[逐题结果](tables/trials.csv)　·　[配对表](tables/pairs.csv)　·　[回执校验](tables/responses.csv)

下载 index.html 可离线运行。公开版不含原始图像、云端回执、私有访问配置或运行账本。
