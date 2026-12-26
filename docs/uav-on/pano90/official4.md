# 补齐 CabinLake 官方四视角

## 取样和复核

历史 [20 个任务](../cabinlake/README.md) 已有 A4、D4 各一轮，含当时的全部失败。新增名单由 [cohort_ids](../../../benchmarks/uav_on/dataset.py) 在 0 至 50 中排除配置内的这 20 个编号得到，按编号升序，交替先 A 后 D 和先 D 后 A。两组同一任务均执行一次，未重新运行历史样本。补集为

```text
0 1 3 4 5 8 9 11 12 14 15 18 20 21 22 24 26 31 32 33 34 35 38 40 42 43 44 47 48 49 50
```

- `--cohort cabinlake31` 选择固定补集。只写 `--tasks 31` 会取随机排序后的前 31 条，有可能重复历史任务。
- 补跑代码为 `ac7ff34984ef5ee7a271f8461d41b1b22d217397`，与补拍组 `6c75f84` 的策略、模型请求、离散动作和评分逻辑相同。新增了名单选择、四视角原始 RGB、深度与时间戳留档、陈旧帧检查和补集校验。源代码哈希包含适配器与调度器，因此两批清单必须独立。
- 四视角每次同时采集前、左、右、下，不执行六步补拍。为取得真正的新帧，同一位置无动作的再次观测仍执行一次左转、一次右转，计入 150 步。D 继续保留独立复拍、历史和问题传递。官方四视角描述观测协议，A、D 均为本项目策略。
- 历史运行的随机性、机器环境与代码版本无法追溯到完全一致。全量 51 个编号作为覆盖性评测，新增 31 个编号作为同一实例上的对照。历史子集偏向容易任务，新增子集包含部分初始即达标任务，不能只比较这两个子集的原始成功率来判断版本优劣。

## 运行

先按[部署说明](deployment.md)设置模型凭据、场景和 Python 环境。以下命令专用于另一批次，须确认前一批已结束且 41451 至 41453 已释放。输出示例为全新目录，恢复时使用完全相同的代码与参数并附加 `--resume`。

```bash
export UAV_ON_REVISION="$(git rev-parse HEAD)"
out=/root/autodl-tmp/uav4remainder/exp
args=(--platform airsim --benchmark uav_on --scene CabinLake
      --policies A D --mode official4 --cohort cabinlake31 --tasks 31
      --seed 42 --max-actions 150 --call-limit 32 --model qwen3.8-omni-flash
      --schedule dynamic --workers 3 --data /root/autodl-tmp/uav12/repo/outside/UAV-ON-data
      --ue-bin "$bin" --ue-settings /tmp/uav12-ue/settings.json --out "$out")
python run.py "${args[@]}" --dry-run
nohup python -u run.py "${args[@]}" > "$out.full.log" 2>&1 < /dev/null &
python -m benchmarks.common.monitor "$out" --once
```

## 下载与复算

将本批下载到独立的 `official4/server`。远端打包命令同部署说明，四视角调用 `snapshot.py` 时必须增加 `--supplement`，防止错用 102 轮协议。先按[复核步骤](analysis.md)复算补拍组的 `metrics`。再运行下列命令，最后重建全套图表和报告。旧数据只读，`twenty` 是历史运行的原始归档目录，含 `CabinLake/A/official4` 和 `CabinLake/D/official4`。没有旧轨迹时可以只审计和报告新增 62 轮，不能凭汇总表伪造官方轨迹。

```bash
root=../uav-on-pano90-results
s="$root/official4"
T=tools/experiments/pano90
python "$T/verify_download.py" "$s/server" --supplement
python "$T/audit.py" "$s/server" "$s/metrics" --supplement
python "$T/supplement.py" ../uav12/twenty "$s" --hourly 1.14
```

最后一步对照历史任务哈希、推理设置、逐轮结果和轨迹，独立复算历史 40 轮和合并后的 102 轮。输出 `combined/comparison.csv`、`combined/episodes.csv`、`combined/tests.csv`、配对差值区间和两组官方结果。差值按右列减左列。各对比为探索性分析，未经多重比较校正。两批都有的编号才允许配对。租卡和 API 估算只计本轮新增工作。
