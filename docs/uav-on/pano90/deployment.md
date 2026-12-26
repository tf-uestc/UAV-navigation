# 单机部署与复现

当前版本可在 Windows 离线预览和复算，在 Linux x86-64 上启动 CabinLake。直接使用[项目入口](../../../run.py)，不启动官方多场景服务。102 轮是同一张地图上的 51 个任务乘两种策略。模型调用和 GPU 租用会计费。

## 先检查计划

```bash
python run.py --platform airsim --benchmark uav_on --scene CabinLake --policies A D --mode panoramic90 --tasks 51 --workers 3 --schedule dynamic --dry-run
```

首次部署运行[旧版环境步骤](../README.md)中的 Python 3.8、AirSim 安装和上游源码准备。实际使用 Ubuntu 20.04.4、Python 3.8.10、NumPy 1.24.4、opencv-python-headless 4.10.0.84、requests 2.32.4、AirSim 1.8.1、msgpack-rpc-python 0.4.1、Tornado 4.5.3。先准备基础依赖再安装 AirSim。下面是从干净工作树开始的命令。已有相同环境时直接激活。

```bash
python3.8 -m venv .venv
source .venv/bin/activate
python -m pip install 'pip<25.1' wheel setuptools
python -m pip install -r tools/phase2/requirements-uavon.txt msgpack-rpc-python==0.4.1
python -m pip install --no-build-isolation --no-deps airsim==1.8.1
python -c 'import airsim, cv2, numpy'
git clone https://github.com/iLearn-Lab/ACMMM25-UAV_ON.git outside/UAV_ON
git -C outside/UAV_ON checkout --detach 91068321ddb10fdab1db977777fa3d787466b0d1
python -m benchmarks.uav_on.dataset fetch --scene CabinLake
python -m benchmarks.uav_on.dataset analyze --scene CabinLake
python -c 'from adapters.airsim.sim import settings; from pathlib import Path; print(settings("outside/UAV_ON","CabinLake",41451,Path("outside/settings.json")))'
```

只获取该地图的标注。另按[上游说明](https://github.com/iLearn-Lab/ACMMM25-UAV_ON/tree/91068321ddb10fdab1db977777fa3d787466b0d1)准备 CabinLake 的 Linux 场景包，解压至普通用户可遍历的独立目录。核查场景与标注一致，不要把大型文件提交到 Git。本次用现成的场景和 Python 虚拟环境。持久化输出放在数据盘，避免将唯一副本留在 /tmp。

## 设备与权限

控制器在支持切换用户的 Linux 容器内运行。本次以 root 启动控制器，`--ue-user uavsim` 指定已有的非 root 用户运行离屏 UE。不要以 root 身份直接运行 UE。若没有该账号，先由容器管理员创建。程序只操作自身创建的子进程。核对 41451 至 41453 无占用，避免同时手动启动第二套 UE。

```bash
nvidia-smi
id uavsim
runuser -u uavsim -- vulkaninfo --summary
df -h . /tmp
ss -ltn | grep -E ':(41451|41452|41453) ' || true
```

实测 RTX 3080 Ti，12 GiB，12 核，驱动 580.76.05。原容器曾缺少匹配的 libnvidia-gpucomp 及 NVIDIA Vulkan ICD。已补齐用户态文件并刷新动态链接缓存。重建环境时须重验普通用户能看到硬件设备，不能仅凭 nvidia-smi 正常推断 UE 可渲染。不要替换宿主内核驱动。之前的一至五并发短测依次通过 1/1、8/8、12/12、7/8、3/5。四、五并发出现起点偏差或起飞失败，故本批上限为三。

## 设置本次参数

以下用 Bash。按本机路径设置场景二进制、标注根目录、模板和输出目录。`UAV_ON_REVISION` 记录实际部署提交。用归档部署时应明确传入归档对应的提交，不能冒用旧版本。正式实验固定使用 `6c75f8475f6f02b2cc65a0f7a4ff02d1992d608f` 的导航和调度代码。若要精确恢复，须使用这个提交的独立工作树。后续的 Windows 文件锁重试修复改变了源码哈希，未部署到本次 Linux 队列，当前版本只能在新目录另开实验。

```bash
set -eu
export PYTHONUTF8=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export UAV_ON_REVISION="$(git rev-parse HEAD)"
export UAV_ON_KEY_FILE=/dev/shm/uav90/key
test -s "$UAV_ON_KEY_FILE"
bin=/tmp/uav12-ue/CabinLake/CabinLake/Binaries/Linux/CabinLake-Linux-Shipping
test -x "$bin"
runuser -u uavsim -- test -x "$bin"
common=(--platform airsim --benchmark uav_on --scene CabinLake --mode panoramic90
        --seed 42 --max-actions 150 --call-limit 32 --model qwen3.8-omni-flash
        --schedule dynamic --data "$PWD/outside/UAV-ON-data" --ue-bin "$bin"
        --ue-settings "$PWD/outside/settings.json" --ue-user uavsim --cores 12)
batch=(--policies A D --tasks 51)
out=/root/autodl-tmp/uav90/exp
```

先通过安全输入准备 `UAV_ON_KEY_FILE`，文件仅控制器账号可读，目录权限 700，文件权限 600。禁止把密钥写入命令参数、仓库、控制台日志或报告。实例重启后内存文件消失，需重新注入。不要向策略传入场景目标标注。本次复用 `.../uav12/repo/outside/UAV-ON-data` 和 `/tmp/uav12-ue/settings.json`。恢复时路径与哈希均需匹配原始清单。

## 四种用法

1. 单任务，只跑 A。它会额外计费，输出到独立目录，不能并入正式结果。

```bash
python run.py "${common[@]}" --policies A --tasks 1 --workers 1 --out test-results/single
```

2. 以正式的 102 条清单启动，双并发先完成 45、29、25 的两组验证。需要完整双并发时可在新目录省略 `--pilot`。

```bash
python run.py "${common[@]}" "${batch[@]}" --workers 2 --pilot --out "$out"
```

3. 验证通过后沿用同一目录。只移除 `--pilot`、更改容量并增加 `--resume`。若整批从零跑，可选用空目录并移除 `--resume`。后台记录 PID，避免 SSH 断开时中断。

```bash
nohup python -u run.py "${common[@]}" "${batch[@]}" --workers 3 --resume --out "$out" > "$out.full.log" 2>&1 < /dev/null &
echo $! > "$out.full.pid"
python -m benchmarks.common.monitor "$out" --once
```

4. 断点恢复时先检查 PID、状态和端口。只有控制器已经退出，才使用原环境、同一路径和同一参数再次启动第 3 步。需保留先前的日志，可为新日志增设时间后缀。持续监看用 `python -m benchmarks.common.monitor "$out"`。若清单不匹配，检查代码、标注、模板和二进制，绝不通过手改清单绕过。

## 结果出库

逐次运行将生成请求、响应、原图、深度、动作和轨迹。每十轮保存 `trials-NNN.csv`。Windows 增量传输按任务 ID 排除已经校验的目录。将 [snapshot.py](../../../tools/experiments/pano90/snapshot.py) 置于 `exp` 同级目录，从该级运行 `python snapshot.py --have` 打第一批包。下载 `exchange/snapshot.tar` 比对脚本输出的 SHA-256，再解包到独立 `server` 目录。后续在 `--have` 后列出已核实的 ID，直到 backlog 为零。结束后加 `--final` 同步日志、数据库副本与完整清单，仅在控制器退出且 102 轮完整时使用。云端核对完成、备份校验通过、临时密钥清理后关机，保留数据盘。后处理见[复核步骤](analysis.md)。
