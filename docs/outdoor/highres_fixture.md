# Q4 原生高分辨率静架

本工具在独立静架上重拍一次 1024×1024 的 RGB 图，复用中央传感器记录中的相机编号、估计机体位置和航向。两次曝光时间不同，风、水面、光照和物体运动仍可能造成差异。报告时应把该条件列为同位姿重拍，并保留对齐失败数，不能把差异全部归因于分辨率。

## 操作与文件

初次不带操作开关仅核对输入、列出计划数量和摘要。实际渲染需在已有的独立 Linux 仿真环境执行，原始采集目录和新输出目录必须分开。

```sh
python -B -m tools.outdoor.highres_fixture runs/D/sensor runs/D-highres
python -B -m tools.outdoor.highres_fixture runs/D/sensor runs/D-highres --pilot 3 --execute
python -B -m tools.outdoor.highres_fixture runs/D/sensor runs/D-highres --pilot 3 --verify
python -B -m tools.outdoor.highres_fixture runs/D/sensor runs/D-highres --execute
python -B -m tools.outdoor.highres_fixture runs/D/sensor runs/D-highres --verify
```

- 原始目录只读每个子目录的 `sensor.json` 和 `image.png`，保存查询 UTF-8 摘要。工具不调用视觉模型。检测时应使用同一条原始查询、视觉指令及模型，直接输入新原图。归一化到 0–1000 的框不需要再乘二。
- 传感器文件为 `sensor/ID/image.png` 与 `sensor/ID/highres.json`。可用 `rig_plan(root)` 生成原记录，再调用 `load_sensor(out / "sensor" / row["sensor_id"], row)` 取得 `(meta, bgr)`。函数核验输入绑定、相机、时间、估计位姿、原生图像和解码后像素摘要。元数据含 `central_sha`、`exposure_sha`、`query_sha256`、`png_sha`、`bgr_sha`、`input_size` 和新 `time_ns`。
- `check/ID.json` 单独存放原始及新内参、像素坐标关系、原光心与轴系、渲染相机实际位姿、姿态偏差及图像核验结果。采集续跑与传感器读入都不读取其内容。独立的 `--verify` 对证据文件做字节摘要检查。
- `plan.json` 从试采开始冻结全组身份和源摘要。每次启动用独立 `ue-时间戳` 目录保存基础、实际启动和运行时回读配置及进程记录。`capture.jsonl` 按尝试保留结果、会话摘要、时间消耗和错误。一次运行每个位置最多尝试三次。若仍有缺项则明确报错，后续原命令可接续。已有原图的失败项保存于 `failed/`，失败时已有的核验记录保存于 `check/failed/`。不使用旧图补缺。
- 成功图和证据先暂存，再原子更新完整日志，最后发布。若在记录成功后中断，重跑会据日志继续发布，不再次拍摄。已确认的输入或会话摘要变化时中止。试采只限制本轮覆盖的计划前缀，完整运行可直接接续同一输出目录。

## 如何确认是原生曝光

局部的 Stack 子类只允许本次独立 SimpleFlight 静架启动 UE。读取原 Stack 校验过的临时配置，在另一份临时文件中启用 ExternalPhysicsEngine。保留原四路通道、全部外参、90° 视场和 Scene 其他参数，只将 RGB 分辨率改为 1024×1024，并且只请求未压缩 Scene。启动前后的设置按完整字典比对。原配置文件、公共启动代码、室内传感器和飞行配置均保持不变。

连续四次估计光心与光轴满足同位姿要求才采集。先清空三次读回，暂停独立静架，读取新的原生图和相机视场，在恢复运行前完成状态包围。曝光必须晚于原照片、预读帧及上一次成功帧。曝光前后估计光心相对原始估计最多偏离 0.012 m，轴系矩阵差的 Frobenius 范数至多 0.002。另查渲染光心相对新估计与原估计分别不超过 0.012 m、0.015 m，轴系差至多 0.003，视场角误差至多 0.02°。

512 原图焦距为 256 像素，主点坐标为 (255.5, 255.5)。1024 原图焦距为 512 像素，主点坐标为 (511.5, 511.5)。按像素中心计，旧图 (u, v) 在新图上应为 (2u+0.5, 2v+0.5)。核验时用稀疏采样排除常见软件放大结果，再对新图按面积降采样，比较原始 512 图。先检查整体曝光和 9×9、19×19 局部颜色变化，再用分布于至少六个网格的双向亚像素角点验证对应。要求至少 18 个可靠角点，横纵覆盖各至少 128 像素。在 512 坐标系中，位移中位数至多 0.75 像素，90% 分位至多 1.8 像素。无足够结构或局部明显变化时拒绝。检查不对待测原图配准重写，数值阈值也不能证明每个像素完全相同。

`python -B -m unittest tests.outdoor.test_highres_fixture` 使用合成纹理、临时文件及模拟 RPC 检查配置隔离、错位与伪图、时序、校验、断点和失败留存。单测不启动模拟器，不代表已完成场景实拍。
