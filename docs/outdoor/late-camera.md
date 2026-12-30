# Q4、Q5 与晚曝光

原生 1024 试拍与原始 512 拍摄使用相同镜头位姿，但是不同时间的曝光。树叶、行人、动物、反光和纹理细节都会变化。换用更高分辨率遇到的可用性损失必须进入分母。

## 一次性冻结

第二版原生相机方案的前三站保留全部七次记录。其后统一使用下列模式。在判读任何新曝光模型回执之前冻结准入。每站总计最多三次尝试，包含断点前的失败。只可将五种配准失败登记为无高分辨率观测，包含场景改变、缺少角点、角点覆盖不足、像素对齐失败、尺度或光心不一致。其他异常需先排查。保留失败图、时间、原始投影、渲染外参和相机回执。

~~~sh
python -B -m tools.outdoor.highres_fixture D/sensor D-high2 --bounded --execute
python -B -m tools.outdoor.highres_fixture D/sensor D-high2 --bounded --verify
~~~

先按独立采集核验工具回放所有成功和失败图，核对计划、起始日志、投影、相机配置、时间、缩放、位置和标定。独立保存 eligibility.json 摘要。检测端只收到传感器目录和按站编号冻结的准入列表，每站原始描述直接沿用。不读评测掩码、引擎诊断、类别编号、标注位置或评分。在原模型、原检测指令下，只为准入图申请真实请求。失败站没有账单编号，状态 no_registered_view。独立复核须重播原始检测输入和对账。全组 SHA 参数从复核输出取得。

~~~sh
python -B -m tools.outdoor.highres_detect D/sensor D-high2/sensor --workers 2 --eligibility-sha "$CHECKED_SHA" --execute
python -B highres_check.py D D-high2 --closed --detector --wallet "$WALLET" > detected-audit.json
python -B -m tools.outdoor.native_consensus D/sensor D-high2 detected-audit.json --audit-sha "$DETECT_AUDIT_SHA" --consensus-sha "$Q2_LIST_SHA"
~~~

合并入口拒绝未通过独立全图、账本与测站核验的输入。DETECT_AUDIT_SHA 为上述核验完成时留存的摘要。Q2_LIST_SHA 对应原始 Q2 的 consensus.sha256 清单，逐键排序，每行含文件摘要、两个空格、sensor 下相对路径和换行。Q5 在任何合并前核对原生登记表和 Q2、Q4 两份完整回执流，再逐次从实际像素与原查询重建输入，离线核账。模型耗时和采集耗时分别统计。

## 固定对照

* Q4 仅用经核验的晚曝光，未准入、格式错误或拒绝检测一律没有框。q4.json 为每站结果，native1024.json 只保存真实检测回执。投影几何按传感器中心像素和一致视场角配准。框坐标沿用 0–1000 的图像边界制，几何测距仍使用原曝光的传感器包。
* Q5 汇总 Q2 六个回执与可用的 Q4。保留原 Q2 权重和重叠门槛。Q4 与原整图放大版本权重相同。只有与未截断原始检测框重叠达到 0.35，且包含该晚曝光的新支持度优于原候选时，才用新候选替换原决策。无有效复核保留 Q2，原本没有框的站可能仍然没有框。全部输出均来自实际检测结果，保留组成、摘要、变动原因与分摊费用。
* 两个方法均按原分母分别计算。晚曝光额外采集、等待和请求成本另报，不能代表飞行中实时图像的测量。
