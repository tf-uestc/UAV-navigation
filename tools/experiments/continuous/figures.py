"""Render portable SVG diagrams and plots directly from local experiment receipts."""
import argparse
from collections import Counter
import csv
import json
from pathlib import Path
from xml.sax.saxutils import escape

import cv2
import numpy as np

from adapters.airsim.geometry import cloud, planar
from navigation_core.storage import write_json

INK, MUTED = "#142f40", "#526a78"
TEAL, BLUE, GOLD, RED = "#007867", "#2459ad", "#ae5704", "#ac424a"
WASH, PALE = "#e7f5f0", "#eff4fb"


def file(path):
    return json.loads(path.read_bytes())


def svg(title, content, width=1120, height=460):
    return f'''<svg xmlns="http://www.w3.org/2000/svg" role="img" viewBox="0 0 {width} {height}">
<title>{escape(title)}</title>
<defs><marker id="arr" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="6" markerHeight="6" orient="auto"><path d="M0 0L10 5L0 10Z" fill="#547b8e"/></marker></defs>
<rect width="100%" height="100%" rx="16" fill="white"/>
<g font-family="Microsoft YaHei, Noto Sans CJK SC, sans-serif">{content}</g></svg>'''


def text(x, y, s, size=17, color=INK, bold=False, anchor="start"):
    return (f'<text x="{x}" y="{y}" fill="{color}" font-size="{size}" font-weight="{650 if bold else 400}" '
            f'text-anchor="{anchor}">{escape(str(s))}</text>')


def rect(x, y, w, h, color, rx=8):
    return f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="{rx}" fill="{color}"/>'


def arrow(x, y, b, d):
    return f'<path d="M{x} {y} L{b} {d}" stroke="#547b8e" stroke-width="2" marker-end="url(#arr)"/>'


def diagram(title, sub, lanes):
    head = text(34, 42, title, 25, INK, True)+text(34, 74, sub, 16, MUTED)
    for j, (label, items) in enumerate(lanes):
        y = 98+j*112
        color = [TEAL, BLUE, GOLD, INK][j]
        head += rect(32, y, 119, 87, color)
        head += text(91, y+49, label, 17, "white", True, "middle")
        w = (917-(len(items)-1)*34)/len(items)
        for i, (name, note) in enumerate(items):
            x = 170+i*(w+34)
            head += rect(x, y, w, 87, [WASH, PALE, "#fff3e5", "#f0f4f6"][j])
            head += text(x+w/2, y+34, name, 18, color, True, "middle")
            head += text(x+w/2, y+62, note, 14, INK, False, "middle")
            if i:
                head += arrow(x-29, y+44, x-7, y+44)
    return svg(title, head, height=104+112*len(lanes))


def diagrams():
    yield "architecture", diagram("从任务指令到飞行反馈", "每轮只向策略开放指令、观测、估计位姿和记忆。评价程序单独读取标注。", [
        ("任务与感知", [("任务调度", "场景 · 题号 · 预算"), ("仿真传感器", "四视角彩色图与深度"), ("定位与同步", "曝光时刻的机体位姿")]),
        ("语义决策", [("视觉语言模型", "找目标或比较候选"), ("语义地图与历史", "只累计已观测证据"), ("高层意图", "访问 · 补看 · 复核 · 停止")]),
        ("运动闭环", [("局部目标", "远航点分段"), ("守护式规划", "未知或占用时拒绝"), ("仿真轨迹跟踪", "位置误差与速度限制"), ("反馈", "里程计 · 更新地图")]),
        ("独立评测", [("任务轨迹", "按时间采样世界坐标"), ("离线对齐", "读取任务允许的目标集合"), ("研究结果", "成功 · 路程 · 耗时 · 费用")])])
    yield "comparison", diagram("保留原来的两条路线，增加连续运动", "场景负责渲染与物理。运动模式负责如何把高层意图变成运动。", [
        ("原离散", [("AirSim", "SimpleFlight"), ("固定动作", "前进 5 m · 转向 15°"), ("原评价", "保留 150 动作上限")]),
        ("原连续", [("Gazebo", "深度相机与仿真状态"), ("EGO 局部规划", "已知空间检查与轨迹"), ("PX4 软件在环", "原飞行执行器 · 已回归")]),
        ("新航点", [("AirSim", "四视角与状态估计"), ("可变长度航段", "不再量化为 5 m"), ("仿真接口", "SimpleFlight 或 PX4")]),
        ("新轨迹", [("AirSim", "四视角与独立规划深度"), ("EGO 局部规划", "原始样条 · 会话隔离"), ("PX4 软件在环", "需在渲染器内验收")])])
    yield "wire", diagram("同机通信与控制权", "所有进程放在同一台 x86-64 主机。默认一次一题，拒绝占用中的端口。", [
        ("仿真物理", [("AirSim 服务", "TCP 4560"), ("PX4 实例 0", "仿真传感器与反馈"), ("AirSim 物理更新", "SteppableClock 锁步")]),
        ("遥测", [("PX4 端口 18570", "独立地面站链路"), ("MAVROS 14550", "只加载遥测插件"), ("ROS 主站 11331", "里程计与 EGO 话题")]),
        ("轨迹命令", [("仿真跟踪器", "只接收当前会话样条"), ("AirSim RPC 41451", "受管本地车辆"), ("PX4 仿真 API", "UDP 14540 ↔ 14580")])])
    yield "frames", diagram("六类坐标及其用途", "NED 指北、东、地。ENU 指东、北、天。FRD 指前、右、下，FLU 指前、左、上。", [
        ("导航定位", [("仿真世界 NED", "起点按场景原点给定"), ("PX4 局部 ENU", "估计位置与朝向"), ("任务地图 ENU", "起点刚体配准 · 导航使用")]),
        ("相机观测", [("机体 FRD", "右轴与下轴反号"), ("机体 FLU", "相机安装位置随姿态变换"), ("光学坐标", "右 · 下 · 前，深度取前轴")]),
        ("局部地图", [("PX4 局部 ENU", "不更改实际仿真高度"), ("平移地图原点", "新图机体 z 为 1.45 m"), ("规划坐标 map", "目标 z 仍限 0.5～2.4 m")]),
        ("只读评分", [("世界 NED 采样", "独立记录位置和碰撞"), ("标注坐标", "目标集合与参考距离"), ("评价指标", "结果不回传策略")])])
    yield "sensors", diagram("同一批相机数据，两条处理路径", "历史四相机用于语义策略。新规划相机只为可执行空间提供几何证据。", [
        ("决策观测", [("前、左、右、下", "彩色 512² · 深度 256²"), ("原视图协议", "距离量化与投影"), ("候选与复核", "一次四视角计一次观测")]),
        ("曝光定位", [("读取前后时钟", "检查往返时延与单调性"), ("里程计包围曝光", "位置线性插值 · 姿态球插值"), ("同步变换", "机体 → 相机 → 光学坐标")]),
        ("运动感知", [("前置 0.15 m", "规划专用相机 · 待渲染核验"), ("射线距离转光轴深度", "无效样本标为 1 mm"), ("EGO 地图", "已知空间检查 · 失败则重观测")])])


def chart(title, subtitle, series, labels, colors, ytitle, xunit="秒", limits=None):
    data = text(34, 42, title, 24, INK, True)+text(34, 72, subtitle, 16, MUTED)
    a, b, c, d = 85, 114, 1070, 373
    points = np.concatenate(series)
    xmin, ymin = points.min(axis=0)
    xmax, ymax = points.max(axis=0)
    if limits is None:
        margin = max((ymax-ymin)*.12, .08)
        ymin, ymax = min(0., ymin-margin), ymax+margin
    else:
        ymin, ymax = limits
    def xy(x, y):
        return a+(x-xmin)*(c-a)/(xmax-xmin), d-(y-ymin)*(d-b)/(ymax-ymin)
    for y in np.linspace(ymin, ymax, 5):
        _, v = xy(xmin, y)
        data += f'<path d="M{a} {v}H{c}" stroke="#dce6eb"/>'
        data += text(a-14, v+5, f"{y:.1f}", 14, MUTED, anchor="end")
    for x in np.linspace(xmin, xmax, 6):
        u, _ = xy(x, ymin)
        data += text(u, d+24, f"{x:.1f}", 14, MUTED, anchor="middle")
    data += text(a, 102, ytitle, 14, MUTED)
    data += text(c, 435, xunit, 15, MUTED, anchor="end")
    for j, points in enumerate(series):
        pts = " ".join("%.1f,%.1f" % xy(x,y) for x,y in points)
        data += f'<polyline fill="none" stroke="{colors[j]}" stroke-width="2.4" points="{pts}"/>'
        x = a+j*235
        data += rect(x, 420, 22, 6, colors[j], 3)+text(x+33, 430, labels[j], 15, INK, True)
    return svg(title, data)


def depth_chart(step):
    with np.load(str(step/"view0.npz")) as npz:
        z = planar(npz["depth_perspective"])
    canvas = text(34, 42, "真实历史观测中的深度与空间几何", 24, INK, True)
    canvas += text(34, 72, "CabinLake · 第 0 题 · 首次前视。色块为光轴深度，灰色为缺测。右图每隔 6 像素取一点。", 16, MUTED)
    canvas += rect(44, 101, 348, 348, "#d4dce0", 0)
    canvas += rect(481, 101, 591, 348, "#f0f5f7")
    colors = ["#d5863b", "#b1a961", "#228d81", "#367da7", "#26538a", "#253e61"]
    def color(v):
        return colors[int(np.searchsorted([2, 5, 10, 20, 35], v))]
    for j in range(64):
        for i in range(64):
            v = z[4*j+2, 4*i+2]
            if np.isfinite(v):
                canvas += rect(44+i*5.4375, 101+j*5.4375, 5.6, 5.6, color(v), 0)
    for i in range(5):
        canvas += text(451, 437-i*80, i*10, 14, MUTED)
        canvas += f'<path d="M481 {433-i*80}H1072" stroke="#cedce1"/>'
    for x, _, distance in cloud(z, 6):
        if 0 <= distance < 40 and abs(x) < 36:
            canvas += '<circle cx="%.1f" cy="%.1f" r="2.2" fill="%s"/>' % (
                776+x*8, 433-distance*8, color(distance))
    canvas += text(776, 472, "前向距离（米） ↑     横轴为相机左右方向", 15, MUTED, anchor="middle")
    canvas += text(218, 472, "光轴深度 · 64 × 64 抽样", 15, MUTED, anchor="middle")
    for j, lab in enumerate(["小于 2 m", "2～5 m", "5～10 m", "10～20 m", "20～35 m", "35 m 以上"]):
        canvas += rect(69+j*170, 504, 21, 14, colors[j], 3)+text(100+j*170,517,lab,15)
    return svg("光轴深度与点云", canvas, height=547)


def rows(path):
    return np.loadtxt(str(path), skiprows=1, delimiter=",")


def generate(root, old):
    j = root/"jetson"
    fig, arch = root/"figures", root/"architecture"
    for name, graphic in diagrams():
        (arch/(name+".svg")).write_text(graphic, encoding="utf-8")
    with (old/"baseline/index.csv").open(encoding="utf-8-sig") as f:
        sample = next(r for r in csv.DictReader(f) if r["group"] == "A4" and r["episode"] == "0")
    (fig/"depth.svg").write_text(depth_chart(old/sample["folder"]/"step-000"), encoding="utf-8")
    motion = rows(j/"motion.csv")
    loads = [json.loads(s) for s in (j/"load.jsonl").read_text().splitlines()]
    grid = np.array([[r["s"], r["cpu_pct"], r["gpu_pct"], r["ram_mib"]] for r in loads])
    charts = {}
    charts["motion"] = chart("从静止到连续跟踪两个局部目标",
        "合成速度积分反馈，未运行渲染器。首个目标前向 1.50 m，第二个 2.65 m，墙面位于 4.40 m。",
        [motion[:, [0, i]] for i in (1, 2, 4)], ["前向位置（米）", "侧向位置（米）", "前向速度（米/秒）"],
        [BLUE, TEAL, GOLD], "米或米/秒")
    charts["load"] = chart("15 分钟持续建图与规划期间的主机负载",
        "每 2 秒采样全机负载，含桌面与其他进程。GPU 数值来自 Jetson 驱动，不代表 EGO 单独占用。",
        [grid[:, [0,1]], grid[:, [0,2]]], ["CPU 使用率", "GPU 使用率"], [TEAL, BLUE], "%", limits=(0,100))
    lat = rows(j/"latency.csv")
    charts["latency"] = chart("规划请求到成功回执的耗时",
        "共 %d 次有效规划。中位数 %.2f ms，95%% 分位数 %.2f ms，最长 %.2f ms。" % (
            len(lat), *np.percentile(lat, [50,95,100])),
        [np.column_stack((np.arange(len(lat))+1, lat))], ["请求至回执"], [TEAL], "毫秒", "规划序号")
    pts = [rows(j/("gz0%d.csv" % i)) for i in range(2,6)]
    charts["gazebo"] = chart("原 Gazebo 闭环回归的局部高度",
        "四项独立试验均有仿真里程计。阻挡场景的预期结果是停止。各试验均在落地且解除仿真解锁后结束。",
        [x[:, [0,3]] for x in pts], ["直线", "静态障碍", "长距离", "动态阻挡"],
        [BLUE, TEAL, GOLD, RED], "米")
    climb = j/"climb.csv"
    if climb.exists():
        seq = rows(climb)
        charts["climb"] = chart("三段上升中的局部地图切换",
            "相对起点的位置曲线。仅使用合成里程计和墙面深度，保留已知空间与膨胀检查。",
            [seq[:, [0,1]], seq[:, [0,3]]], ["前向位移", "高度变化"], [BLUE, TEAL], "米")
    for name, plot in charts.items():
        (fig/(name+".svg")).write_text(plot, encoding="utf-8")
    replay = file(j/"A4.json")
    for s in (root/"replay/windows.jsonl").read_text(encoding="utf-8-sig").splitlines():
        replay.update(json.loads(s))
    sums = Counter()
    for rec in replay.values():
        sums.update(rec["counts"])
    terminal = Counter((r["variant"], r["intent"]) for r in (
        json.loads(s) for s in (root/"replay/terminals.jsonl").read_text(encoding="utf-8-sig").splitlines()))
    result = dict(replay=replay, counts=sums, terminal={"/".join(k): v for k,v in terminal.items()},
                  stable=file(j/"wall-03.json"), resources=file(j/"wall-03-load.json"),
                  gazebo=[dict(scenario=r["scenario"], passed=r["passed"], disarmed=not r["final_armed"],
                               elapsed=r["elapsed"], load=r["load"]) for r in [
                                   file(j/("gz0%d.json" % i)) for i in range(2, 6)]])
    write_json(root/"metrics"/"evidence.json", result)
    print(dict(sums))


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("results", type=Path)
    p.add_argument("previous", type=Path)
    args = p.parse_args()
    generate(args.results, args.previous)
