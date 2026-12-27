"""Generate thesis plates from frozen data. Run after audit.py and closed_summary.py."""
import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
from matplotlib import patches, pyplot as plt
from matplotlib.colors import ListedColormap
import numpy as np

from tools.experiments.adaptive.figures import INK,GRAY,TEAL,ORANGE,GOLD,BLUE,PALE,BG,VIOLET

OUT = Path("../adaptive-navigation-results/round2")
FIG = OUT/"figures"
COLORS = {"B9":INK, "rank":VIOLET, "B10":BLUE, "B11":TEAL, "no-look":ORANGE}
NAMES = {"B9":"B9 原接管", "rank":"仅重排", "B10":"B10 可截短", "B11":"B11 双约束", "no-look":"禁用补看"}
plt.rcParams.update({"svg.hashsalt":"adaptive-r2","axes.grid":False,"axes.unicode_minus":False})
GEOM = ["#edf1f3","#ecdac1","#acdad1","#344d64"]


def read(name):
    return json.loads((OUT/(name+".json")).read_bytes())


def data(name,**conds):
    return [r for r in read("metrics/"+name) if all(r[k]==v for k,v in conds.items())]


def one(name,**conds):
    d = data(name,**conds)
    if len(d)!=1:
        raise ValueError((name,conds,len(d)))
    return d[0]


def plate(num,slug,tag,title,description,note,version,sources):
    fig = plt.figure(figsize=(12.8,7.2))
    fig.text(.055,.944,"UAV    /    R2     %02d      %s"%(num,tag),color=TEAL,size=11,weight="bold")
    fig.text(.945,.944,version,size=9.5,color=GRAY,ha="right")
    fig.text(.053,.862,title,size=21.5,weight="bold")
    fig.text(.055,.810,description,size=11.5,color=GRAY)
    fig.add_artist(plt.Line2D([.055,.945],[.094,.094],lw=1,color=PALE,transform=fig.transFigure))
    fig.text(.055,.046,note,color=GRAY,size=10)
    fig.meta = dict(number=num,slug=slug,title=title,unit=description,version=version,note=note,
                    sources=sources,command="python -m tools.experiments.adaptive.round2.plates")
    return fig


def finish(fig):
    row = fig.meta
    base = "%02d-%s"%(row["number"],row["slug"])
    FIG.mkdir(exist_ok=True,parents=True)
    for ext in ("png","svg"):
        name = base+"."+ext
        fig.savefig(FIG/name,dpi=200,metadata={"Date":None} if ext=="svg" else None)
        row[ext] = "figures/"+name
    row["json"] = "figures/"+base+".json"
    (OUT/row["json"]).write_text(json.dumps(row,ensure_ascii=False,indent=2),encoding="utf8")
    plt.close(fig)


def title(fig,x,y,s):
    fig.text(x,y,s,weight="bold",size=12.5)


def blank(ax):
    ax.spines["bottom"].set_visible(False)
    ax.tick_params(pad=7)


def routes():
    fig = plate(1,"transfer","选路","抗扰收益与未知空间收益并不同步",
                "四图统一模拟拒选  ·  288 个获准平移状态，44 个任务等权  ·  点为相对 B9 的差，线为任务重抽 95% 区间",
                "重档包含 32 个平移和偏航组合。仅重排禁止短段。未知比例取执行终点周围的 17.5 m 射线。两者均非任务成功率。",
                "H4 + H10    /    621c679  ·  70378b7","metrics/routes.json | metrics/guard-stats.json")
    for j,(key,label) in enumerate([("heavy","重档通过率差"),("gain","未知空间比例差")]):
        start = [.065,.54][j]
        ax = fig.add_axes([start+.085,.263,.31,.4])
        base = one("routes",stratum="all",arm="B9",metric=key)["mean"]
        title(fig,start,.715,"%s    /    B9 为 %.2f%%"%(label,100*base))
        for i,a in enumerate(("rank","B10","B11")):
            row = one("guard-stats",stratum="all",metric=key) if a=="B11" else one(
                "routes",stratum="all",arm=a,metric=key)
            v,l,h = [row[k]*100 for k in ("estimate","low","high")]
            c = COLORS[a]
            ax.plot([l,h],[2-i]*2,c=c,lw=3,solid_capstyle="round")
            ax.scatter([v],[2-i],s=110,color=c,edgecolor="white",zorder=3)
            ax.text(v,2-i+.24,"%+.2f"%v,color=c,ha="center",weight="bold")
        ax.set_yticks([2,1,0],[NAMES[a] for a in ("rank","B10","B11")])
        ax.axvline(0,color=GRAY,lw=1)
        ax.set(xlim=((-1,14) if not j else (-5.4,1.4)),ylim=(-.4,2.65),xlabel="百分点")
        ax.grid(axis="x",color=PALE)
        blank(ax)
    finish(fig)


def rear():
    sensors = [one("transitions", stratum="all", outcome=k) for k in ("sensor_only","paid","post_move")]
    vals = [sensors[0]["before"]]+[s["after"] for s in sensors]
    fig = plate(2,"fifth","补看","第五图增加了可走面积，平移机会几乎持平",
                "A4-90 与 D4-90 的 469 次非复核扫描  ·  保持过去观测固定  ·  每次左转 6 步共 90°",
                "同一任务的两个首帧都可能计入。新增 4 次覆盖 3 个任务。原获准的 288 套 B9 命令在新地图中均保留几何支持。",
                "H5    /    4c80d9e","metrics/scans.json | metrics/transitions.json")
    title(fig,.055,.707,"逐项计入观察代价    /    可平移状态数")
    ax = fig.add_axes([.08,.24,.455,.4])
    ax.set(xlim=(-.2,3.2),ylim=(283,297))
    ax.set_xticks(range(4),["四图","加后图","再扣 6 步","再改航向"])
    ax.set_yticks([284,288,292,296])
    ax.plot(range(4),vals,color=INK,lw=2.1)
    ax.grid(axis="y",color=PALE)
    blank(ax)
    for i,v in enumerate(vals):
        ax.scatter(i,v,s=120,color=TEAL if i==1 else INK,edgecolors="white",zorder=3)
        ax.text(i,v+1.2,str(v),ha="center",weight="bold",size=13)
        if i:
            ax.text(i-.5, min(v,vals[i-1])-1.2,"%+d"%(v-vals[i-1]),color=TEAL if i==1 else ORANGE,ha="center")
    title(fig,.61,.707,"更新地图后的平均面积变化")
    for i,(key,label) in enumerate([("seen_m2","有观测区域"),("free_m2","可走区域")]):
        r=one("transitions",stratum="all",outcome=key)
        y=.58-i*.208
        fig.text(.61,y,label,color=GRAY)
        fig.text(.61,y-.087,"%+.1f m²"%r["estimate"],size=21,color=TEAL,weight="bold")
        fig.text(.81,y-.078,"[%.1f, %.1f]"%(r["low"],r["high"]),color=GRAY,size=10)
    fig.text(.61,.18,"按 51 题等权，方括号为 95% 区间",size=10,color=GRAY)
    finish(fig)


def inset(fig,rect,key,limit,paths=("B9",)):
    m = read("diagnostics/"+key)
    with np.load(OUT/"diagnostics"/(key+".npz")) as z:
        raster = z["mask"]
    a = fig.add_axes(rect)
    a.imshow(raster,origin="upper",extent=(-50.25,50.25,-50.25,50.25),
             cmap=ListedColormap(GEOM),vmin=0,vmax=3,interpolation="nearest")
    a.set(xlim=(-limit,limit),ylim=(-limit,limit))
    a.set_xticks([]); a.set_yticks([])
    blank(a)
    for arm in paths:
        if m[arm]["kind"]!="visit":
            continue
        x,y = np.array(m[arm]["points"]).T
        color = ORANGE if arm=="B9" else BLUE
        a.plot(x,y,color=color,lw=3.6 if arm=="B9" else 2.5,solid_capstyle="round")
        a.scatter(x[-1],y[-1],s=65,marker="s" if arm=="B9" else "o",color=color,edgecolors="white",zorder=4)
    a.scatter(0,0,s=55,c=INK,edgecolor="white",zorder=5)
    a.plot([-limit+1,-limit+6],[-limit+1.5]*2,color=INK,lw=2)
    a.text(-limit+1,-limit+2.3,"5 m",fontsize=8.5)
    return m


def maps():
    fig = plate(3,"terminals","真实中断","B10 在三个中断点换路，另七个沿用原动作",
                "真实 A4 录像末端  ·  橙色方块为 B9，蓝色圆点为 B10，深色圆点为机体  ·  百分比为重档通过率",
                "绿色为受支持自由区，浅棕为观测到的受限区，深蓝灰为障碍，灰白为未知。显示的是将执行的命令路径，无后续飞行实测。",
                "H4    /    A4   ·   10 条可移动","metrics/terminals.json | diagnostics/end-*")
    for j,k in enumerate(("7","23","26")):
        x = .052+.303*j
        m = inset(fig,[x,.26,.286,.47],"end-"+k,14,("B9","B10"))
        fig.text(x+.143,.195,"任务 %s     %.1f%%   →   %.1f%%"%(k,100*m["B9"]["heavy"],100*m["B10"]["heavy"]),
                 weight="bold",ha="center")
    finish(fig)

    fig = plate(4,"pairs","视角案例","新视野可以打开通道，也可能用尽剩余步数",
                "同一采集位置的前四图与完整五图对照  ·  A4-90 历史机位  ·  橙线表示在模拟拒选后 B9 获准的平移",
                "任务 49 新增 183 m² 可走区域。任务 25 的原路径仍有几何支持，但 150 步上限只剩 2 步，无法支付原路线与复查。",
                "H5    /    A4-90   ·   2 组配对","metrics/scans.json | diagnostics/extra-*")
    for j,k in enumerate(("49","25")):
        title(fig,.064+j*.458,.706,["任务 49    /    首次观察","任务 25    /    第七次观察"][j])
        for n,phase in enumerate(("pre","post")):
            x = .052+.457*j+.219*n
            m = inset(fig,[x,.296,.21,.36],"extra-"+k+"-"+phase,17)
            act = dict(look="建议补看",visit="可平移",halt="无动作")[m["B9"]["kind"]]
            fig.text(x+.105,.244,("四图" if not n else "五图")+"  ·  "+act,weight="bold",ha="center")
            fig.text(x+.105,.184,"还剩 %d 步"%(150-m["offset"]),color=GRAY,size=10,ha="center")
    finish(fig)


def stopping():
    fig = plate(5,"stop","停止诊断","拦截误停也会挡住正确停止",
                "34 次实际停止来自 20 个任务  ·  28 次正确，6 次错误  ·  每行单独应用一条判据",
                "6 次错误均出现在开发组。重复机位不提供平移证据。同帧两种模型回答相关。被拦截后能否找回目标尚未知。",
                "H6 + H7a    /    原模型回执","metrics/verification.json | metrics/stops.json")
    rules = ["repeat","baseline","angle","veto","surface","same_view","near"]
    labels = ["重复三维点","再要求位移","再要求角差","无深度冲突","有深度支持","同帧视角一致","同帧三维一致"]
    frames = [one("verification",stratum="all",rule=k) for k in rules]
    for j,(label,key,n,col) in enumerate([("保留正确停止","kept",28,TEAL),("拦截错误停止","blocked",6,ORANGE)]):
        x = [.186,.593][j]
        title(fig,x,.724,label)
        ax = fig.add_axes([x,.156,.345,.53])
        for i,r in enumerate(frames):
            a = r[key]
            sizes = np.arange(n)+.5
            ax.scatter(sizes,[6-i]*n,c=[col]*a+[PALE]*(n-a),s=48 if not j else 99,linewidths=0)
            ax.text(n+.48,6-i,"%d / %d"%(a,n),weight="bold",va="center",size=10)
        ax.set_xlim(-.2,n*1.23+1); ax.set_ylim(-.55,6.55)
        ax.set_yticks(range(7),labels[::-1] if j==0 else [""]*7)
        ax.set_xticks([]); blank(ax)
    finish(fig)


def witness():
    fig = plate(6,"witness","外部复查","其他策略的相机只能看到少部分拟行路线",
                "仅用同一任务的其他策略，排除重复机位  ·  以 0.5 m 间隔采样  ·  每题等权",
                "参考段已实际通过，仍有 91 / 172 条没有外部证据。图中未支持的路线点包括遮挡与不可见位置，不能推断发生碰撞。",
                "H9    /    独立机位深度","metrics/witness.json | metrics/witness-summary.json")
    labels = ["实走参考   172 条","真实中断   B9   10 条","真实中断   B10   10 条","四图处理   B9   288 条","四图处理   B10   288 条"]
    rows = [("control","factual"),("terminal","B9"),("terminal","B10"),("four","B9"),("four","B10")]
    ax=fig.add_axes([.252,.208,.63,.49])
    for j,(metric,label,color) in enumerate([("fraction","整条路线",BLUE),("first","首个 5 m",TEAL)]):
        vals = [100*one("witness-summary",study=s,arm=a,metric=metric)["mean"] for s,a in rows]
        y = np.arange(5)[::-1]+.17-.34*j
        ax.barh(y,vals,height=.25,label=label,color=color)
        for a,b in zip(vals,y):
            ax.text(a+.45,b,"%.1f%%"%a,va="center",size=9.5,color=color)
    ax.set_yticks(np.arange(5),labels[::-1]); ax.set_xlim(0,36)
    ax.grid(axis="x",color=PALE); blank(ax); ax.set_xlabel("至少有一次自由空间支持的采样点比例（%）")
    ax.legend(ncols=2,loc="lower left",bbox_to_anchor=(-.02,.975))
    finish(fig)


def power():
    fig = plate(7,"power","未来计划","51 题对小幅成功率差异的检验能力有限",
                "B9 对 B0 的双侧精确 McNemar 检验  ·  显著性水平 0.05  ·  仅为未来试验的设计计算",
                "不一致率指两个方案在同题一胜一负的概率。计算假设任务独立同分布。图中概率不来自本次实测，不能推断预计成功率。",
                "规划    /    153 个作业保持冻结","metrics/power.json | metrics/discordant.json")
    ax=fig.add_axes([.083,.23,.42,.46])
    for j,(disc,c) in enumerate(zip((.1,.2,.3),(TEAL,BLUE,VIOLET))):
        d=[100*one("power",discordance=disc,effect=effect)["power_51"] for effect in (.05,.10)]
        ax.bar(np.arange(2)+.235*(j-1),d,width=.207,color=c,label="%d%% 不一致"%(disc*100))
        for i,v in enumerate(d):
            ax.text(i+.235*(j-1),v+1,"%.1f"%v,color=c,ha="center",size=10)
    ax.set_xticks([0,1],["真实差 5 个百分点","真实差 10 个百分点"])
    ax.set_ylim(0,49); blank(ax); ax.grid(axis="y",color=PALE)
    ax.legend(loc="lower left",bbox_to_anchor=(-.04,.98),ncols=3,fontsize=9)
    ax.set_ylabel("检出概率（%）")
    title(fig,.58,.702,"51 题中至少需要多赢几题")
    for i,loss in enumerate((0,1,2,3)):
        n=min(r["wins"] for r in data("discordant",losses=loss,reject=True) if r["wins"]>loss)
        y=.593-.109*i
        fig.text(.585,y,f"输 {loss} 题",color=GRAY)
        fig.text(.703,y,f"至少赢 {n} 题",weight="bold",color=TEAL)
        fig.text(.867,y,f"净增 {n-loss} 题",size=10,color=GRAY)
    finish(fig)


def index():
    files = [json.loads(p.read_bytes()) for p in sorted(FIG.glob("[0-9][0-9]-*.json"))]
    with (FIG/"index.csv").open("w",encoding="utf-8-sig",newline="") as f:
        writer = csv.DictWriter(f,fieldnames=list(files[0]))
        writer.writeheader()
        writer.writerows(files)
    print(len(files),"plates")


def main():
    p = argparse.ArgumentParser()
    p.add_argument("which",choices=("base","late","all"),nargs="?",default="all")
    a = p.parse_args()
    if a.which!="late":
        for render in (routes,rear,maps,stopping,witness,power):
            render()
    if a.which!="base":
        from .late_plates import render_late
        render_late()
    index()


if __name__ == "__main__":
    main()
