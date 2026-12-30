# 测距的配对统计口径

`tools.outdoor.range_analysis` 仅读终审后的判分表、初始计划和独立参考摘要。给定每项方法的显示名、rows.json 路径、方法原始代码名三个参数。R0 到 R7 都必须列入。各方法有且只有同一初始清单的所有条目。R6 原始视觉账单必须和静态组一致，其他七个主对照不许补视。程序不发请求、不访问飞行器。统计不能取代对逐帧输入和参考掩码的独立复算。

## 输入与命令

~~~sh
python -B -m tools.outdoor.range_analysis D out/D \
  --group R0 D/full07-score/rows.json R0 --group R1 D/full07-score/rows.json R1 \
  --group R2 D/full07-score/rows.json R2 --group R3 D/full07-score/rows.json R3 \
  --group R4 D/full07-score/rows.json R4 --group R5 D/full07-score/rows.json R5 \
  --group R6 D/active-score/rows.json R6 --group R7 D/full07-score/rows.json R7 \
  --group Q2.F4 D/denseQ2-score/rows.json F4 --pair R3 R6 --pair R3 R7 --pair R3 Q2.F4
~~~

H 与 J 必须提供 `--pins 外部文件.json`。文件为 JSON 对象，包含独立审核的 `plan_sha`、`capture_sha` 和 `inputs`。其中 inputs 按事前登记的显示名索引，每项含 `source_sha` 与 `mode`。所有摘要均是原始文件字节的 SHA256。原清单、实际采集台账、逐项评分表三者分别保留。每一轮使用新的输出目录，不覆盖失败或早期记录。

## 输出

- methods.csv 统计全部初始机会，主指标使用原可观测分母。四类损失分别是没有框、错框、正确框却无距离、正确且已返回但误差超过半米。错误输出和初始缺席的返回另列，二者均不计有效。MAE 和 P95 条件于有效输出，有效为 0 时留空。总调用秒数和单法独用费用累加该方法的行记录，包含会复用的部分，不是用户账单增量。
- strata.csv 按初始真实表面距离、初始可见像素、相机和物体分别统计，任何补视不会把题目重新分组。距离分界为 3、6、12、20 m，各段包含上界。像素面积以 64、256、1024、4096 为各档下界。这里的像素量反映可见面积，无法单凭它区分远距小物体和遮挡。
- pairs.csv 按同一机会计增加、失去和保留。差的方向均为后者减前者。common_mae_delta 只比较双方均有效的同一批机会，own_mae_delta 是各法分别在自身有效集上的均值之差。两者各有独立区间。后者会混入覆盖变化。切换了观察位置时，各自在对应相机位置上与独立参考计算误差。
- analysis.json 还保留摘要、数据来源计数、类别、置信区间和额外信息。以物体为抽样单位，有放回抽取与该组原物体数相同的物体，每个被抽中的物体保留所有视角。固定种子 633429、10000 次抽取，各法共享抽样权重。报告 2.5 与 97.5 百分位，分母为零的重抽不参与对应区间。区间反映当前场景下的物体抽样波动。探索性重复比较未作多重性校正。
- descriptive_thresholds 只比较数值。正式结论另须版本、预注册方案、完整数据、独立审计与留出封存均通过。在 D 上不认定通过。
