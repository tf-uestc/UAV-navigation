"""Versioned comparisons and a checked manifest for the complete set of plates."""
from pathlib import Path
import csv
import json

from figures import (FIG, ROOT, TEAL, ORANGE, GOLD, SLATE, INK, GRAY, PALE, BLUE,
                     data, plate, write, np, plt)


def version(n):
    if n == 4:
        return "文献矩阵    /    2026.12"
    if n in (5, 6, 15):
        return "CabinLake    /    历史实测"
    if n in (25, 26, 27, 31):
        return "Gazebo    /    3422c90"
    if n == 28:
        return "历史补拍对照    /    旧几何"
    if n == 29:
        return "几何版本对照    /    8cd4da4 → cb7a487"
    return "CabinLake    /    cb7a487    ·    单格锚定"


def panel(fig, index, title, limit, labels):
    ax = fig.add_axes([.115+.46*index,.18,.334,.485])
    ax.set_title(title, pad=19)
    ax.set(xlim=(0,limit), ylim=(len(labels)-.45,-.55), yticks=range(len(labels)), yticklabels=labels)
    ax.grid(axis="x", color=PALE)
    return ax


def horizontal(ax, values, color=TEAL, percent=False):
    for idx, val in enumerate(values):
        ax.barh(idx, val, height=.49, color=color if isinstance(color,str) else color[idx])
        label = f"{val:.1%}" if percent else str(val)
        ax.annotate(label, (val,idx), xytext=(5,0),textcoords="offset points",va="center",weight="bold")


def versions():
    x = [v for v in data("metrics/versions.json") if v["variant"]=="B9" and v["split"]=="all"]
    assert [s["version"] for s in x] == ["frozen","corner-audit","sensor","anchor"]
    fig = plate(29,"离线几何   /   同一批终态","起点如何获得通行证据，会改变恢复判断",
                "按版本依次加入拐角检查、取消默认自由圆盘、仅锚定机体所在格。每行均来自同一批 22 个终态。",
                "左图分解获准平移。右图显示余下终态的原地补拍提议。尚无分歧后的新图像或成功判分。")
    labels = ["8cd4da4","1b79774","e75d4fd","cb7a487"]
    ax = panel(fig,0,"平移数       拒选 / 空站",15,labels)
    for i, r in enumerate(x):
        a, b = r["repair"], r["escape"]
        ax.barh(i,a,color=TEAL,height=.49)
        ax.barh(i,b,left=a,color=SLATE,height=.49)
        for value, position in [(a,a/2),(b,a+b/2)]:
            ax.text(position,i,str(value),color="white",weight="bold",va="center",ha="center")
        ax.text(a+b+.35,i,str(a+b),va="center",weight="bold")
    horizontal(panel(fig,1,"补拍提议数",20,labels),[s["looks"] for s in x],ORANGE)
    write(fig,"geometry")


def stress():
    r = [t for t in data("ablations/anchor/pose_stress.json") if t["variant"]=="B9-recovery"]
    fig = plate(30,"位姿误差   /   10 条 B9 新增平移","位置偏差 0.25 m、航向偏差 3° 时，6 条路线通过所有方向",
                "固定历史地图和动作，平移起点并绕起点旋转路线。分别检查每条路线是否在全部方向仍可通行。",
                "平移采用八个方向，航向采用正负偏差。右图先对每条路线求通过比例，再等权平均。方向样本并不独立。",h=8)
    y = [f"{t['radius_m']:g} m   /   {t['degrees']}°" for t in r]
    colors = [SLATE]+[TEAL]*6+[ORANGE]*2
    horizontal(panel(fig,0,"全方向通过的路线数",11.6,y),[s["all_pass"] for s in r],colors)
    ax = panel(fig,1,"平均方向通过率",1.21,y)
    ax.set_xticks([0,.25,.5,.75,1],["0","25%","50%","75%","100%"])
    horizontal(ax,[s["mean_ratio"] for s in r],colors,True)
    write(fig,"pose")


def triples():
    fig = plate(31,"附加实验   /   同一组 8 对","三种策略都成功 7 次，失败发生在不同任务",
                "每列共享环境、种子及镜像布局。B3 为主实验后补跑的预登记子集，时间顺序可能影响比较。",
                "11 号 B0 与 12 号 B8 耗尽观察预算。13 号 B3 两次返回空站点和空目标，未通过校验。主结果仍以原 16 对为准。")
    ax = fig.add_axes([.065,.18,.86,.51])
    ax.set(xlim=(-1.5,9.1),ylim=(3.22,-1.1))
    ax.axis("off")
    rows = data("jetson/summary/triples.json")
    for i in range(8):
        ax.text(i,-.68,f"配对 {i+7:02d}",color=GRAY,ha="center")
    for y, name in enumerate(("B0","B3","B8")):
        ax.text(-1.28,y,name,va="center",weight="bold")
        group = sorted([t for t in rows if t["variant"]==name],key=lambda t:t["pair"])
        for t in group:
            x = t["pair"]-7
            ok = t["success"]
            ax.add_patch(plt.Rectangle((x-.44,y-.41),.88,.82,color=TEAL if ok else ORANGE))
            ax.text(x,y,"成功" if ok else "失败",ha="center",va="center",weight="bold",color="white")
        ax.text(8.14,y,f"{sum(t['success'] for t in group)} / {len(group)}",va="center",weight="bold")
    write(fig,"triples")


def gaps():
    r = [s for s in data("metrics/anchor/stop_gap.json") if not s["guard"]]
    fig = plate(32,"停止诊断   /   7 个被否决的历史停止","两次定位很接近，也可能跟错了目标",
                "横轴为连续两次目标估计的三维间距。圆点是原正确停止，菱形是误停。保留集里没有误停样本。",
                "虚线为关联门槛的一半。若额外放行线左侧的情况，可保留全部 11 次正确停，也会重新放行任务 32 的误停。仅作事后诊断。")
    ax = fig.add_axes([.137,.22,.77,.48])
    ax.axvline(1.625,color=GRAY,ls="--",lw=1.35)
    ax.text(1.655,1.18,"1.625 m",color=GRAY)
    for i, row in enumerate(sorted(r,key=lambda v:v["gap"])):
        ok = row["correct"]
        x = row["gap"]
        y = ok + (.08 if i%2 else -.08)
        ax.scatter(x,y,s=105,c=TEAL if ok else ORANGE,marker="o" if ok else "D")
        ax.annotate(f"{int(row['episode']):02d}",(x,y),xytext=(0,12 if i%2 else -19),
                    textcoords="offset points",ha="center",weight="bold")
    ax.grid(color=PALE,axis="x")
    ax.set(yticks=[0,1],yticklabels=["误停","正确停"],xlim=(0,2.6),ylim=(-.52,1.53),xlabel="相邻估计间距    /    m")
    write(fig,"stop-gap")


def prefixes():
    rows = [t for t in data("metrics/anchor/prefix.json") if t["split"]=="all"]
    fig = plate(33,"严格前缀   /   相同的 51 条 A4 历史","B9 走完全部历史动作，只在 22 条记录结束后尝试继续",
                "遇到动作或观测请求不一致，立即停止使用历史帧。右列只统计原 11 条成功中能完全复现的条数。",
                "完整一致包含失败。B7 与 B8 的 10 条原成功轨迹发生分歧，之后是否成功仍需在线测量。")
    ax = fig.add_axes([.113,.175,.66,.48])
    ax.set(yticks=range(4),yticklabels=[s["variant"] for s in rows],xlim=(0,51),ylim=(3.52,-.54))
    ax.set_xticks([0,10,20,30,40,51])
    ax.grid(color=PALE,axis="x")
    bottom = np.zeros(4)
    for i,(k,name,c) in enumerate([("same","完整一致",TEAL),("terminal_extension","超出记录",BLUE),
                                    ("action_diff","动作分歧",ORANGE),("observation_diff","观测分歧",SLATE)]):
        x = [s[k] for s in rows]
        ax.barh(range(4),x,left=bottom,color=c,height=.56)
        for y,v in enumerate(x):
            if v:
                ax.text(bottom[y]+v/2,y,str(v),ha="center",va="center",color="white",weight="bold",fontsize=9)
        fig.text(.113+i*.153,.712,"■  "+name,color=c,weight="bold")
        bottom += x
    assert np.all(bottom==51)
    fig.text(.816,.712,"原成功同终",color=GRAY)
    for y,r in enumerate(rows):
        ax.text(57,y,f"{r['ok_same']} / 11",weight="bold",va="center",ha="center")
    write(fig,"prefixes")


def index():
    sources = [("configs/adaptive.yaml", "模块")]*3 + [("literature/literature.csv","方法")]
    sources.extend([("diagnostics/episodes.csv","任务")]*2)
    for key in ["11-00","11-00","23-02","23-02","23-02","23-02","6-06","23-02","8-06",
                "23-02","26-04","23-08","18-04"]:
        sources.append(("maps/anchor/"+key+"/record.json","m / 格 / 动作"))
    sources.extend([("metrics/anchor/tracking.csv","m")]*2)
    sources.extend([("metrics/anchor/stop_decisions.csv","任务"),("metrics/anchor/variants.csv","状态"),
                    ("ablations/anchor/sensitivity_deltas.csv","状态"),("videos/frames.csv","s"),
                    ("jetson/summary/trajectories.csv","m"),("jetson/summary/resources.csv","% / MiB / s"),
                    ("metrics/rear_control.csv","m / m²"),("metrics/versions.csv","状态"),
                    ("ablations/anchor/pose_stress.csv","m / ° / %"),("jetson/summary/triples.csv","回合"),
                    ("metrics/anchor/stop_gap.csv","m"),("metrics/anchor/prefix.csv","任务")])
    extra = {7:"metrics/depth_control.csv",8:"maps/anchor/11-00/depth.npz",15:"trajectories/CabinLake-A4-8.csv",
             27:"jetson/summary/calls.csv"}
    records = []
    for n,(src,unit) in enumerate(sources,1):
        p, = FIG.glob(f"{n:02d}-*.json")
        meta = json.loads(p.read_bytes())
        paths = [src]
        if n in extra:
            paths.append(extra[n])
        if 7<=n<=19:
            paths.append(src.replace("record.json","geometry.npz"))
        for path in paths:
            assert (ROOT / path).is_file() or Path(path).is_file(), path
        assert meta["version"]==version(n)
        row = dict(number=n, title=meta["title"], version=version(n), unit=unit,
                   sources=" | ".join(paths), command="python tools/experiments/adaptive/figures.py all")
        for ext in ("png","svg","json"):
            file = p.with_suffix("."+ext)
            assert file.stat().st_size > 100
            row[ext] = file.relative_to(ROOT).as_posix()
        records.append(row)
    (FIG/"index.json").write_text(json.dumps(records,ensure_ascii=False,indent=2),encoding="utf8")
    with (FIG/"index.csv").open("w",encoding="utf-8-sig",newline="") as f:
        writer = csv.DictWriter(f,fieldnames=list(records[0]))
        writer.writeheader()
        writer.writerows(records)


def render():
    versions()
    stress()
    triples()
    gaps()
    prefixes()
    index()
