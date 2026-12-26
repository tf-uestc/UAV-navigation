"""Chinese thesis plates, generated from audited snapshots. Requires matplotlib and Pillow."""
import argparse
import csv
import json
from pathlib import Path
import textwrap

import matplotlib
matplotlib.use("Agg")
from matplotlib import font_manager, patches, pyplot as plt
from matplotlib.colors import ListedColormap, LinearSegmentedColormap
import numpy as np

ROOT=Path("../adaptive-navigation-results")
FIG=ROOT/"figures"
SANS=next((s for s in ["Microsoft YaHei","Noto Sans CJK SC","Source Han Sans SC","SimHei"]
           if any(f.name==s for f in font_manager.fontManager.ttflist)),None)
if not SANS:
    raise RuntimeError("install a CJK font to render Chinese charts")
INK="#172f44"
GRAY="#52697d"
TEAL="#087c73"
ORANGE="#c15225"
GOLD="#de9829"
BLUE="#3060a8"
SLATE="#53648d"
PALE="#e6eef3"
BG="#f8fafb"
AQUA="#cce9e3"
WARM="#ffebd8"
VIOLET="#855084"
RAMP=LinearSegmentedColormap.from_list("sensor",["#132c4c","#185074","#087f82","#5ebba8","#fff0a0"])
plt.rcParams.update({"font.family":[SANS,"DejaVu Sans"],"svg.hashsalt":"nav1226","axes.spines.left":False,
   "axes.spines.right":False,"axes.spines.top":False,"axes.edgecolor":PALE,"axes.titlecolor":INK,
   "axes.titlesize":13,"font.size":11,"axes.titleweight":"bold","axes.titlelocation":"left",
   "xtick.color":GRAY,"ytick.color":GRAY,"text.color":INK,"axes.labelcolor":GRAY,
   "xtick.major.size":0,"ytick.major.size":0,"figure.dpi":100,"axes.unicode_minus":False,
   "legend.frameon":False,"axes.titlepad":10,"axes.axisbelow":True,"figure.facecolor":"white"})


def data(name):
    return json.loads((ROOT/name).read_bytes())


def csvrows(name):
    with (ROOT/name).open(encoding="utf-8-sig",newline="") as f:
        return list(csv.DictReader(f))


def plate(n,tag,title,subtitle,foot="",h=7.12):
    fig=plt.figure(figsize=(12.8,h))
    fig.text(.057,1-.44/h,f"UAV   /   {n:02d}     {tag}",fontsize=11,weight="bold",color=TEAL)
    from fig_release import version
    fig.text(.944,1-.44/h,version(n),ha="right",fontsize=9,color=GRAY)
    fig.text(.054,1-1.01/h,title,fontsize=22,weight="bold")
    fig.text(.056,1-1.39/h,subtitle,color=GRAY,fontsize=11.5)
    fig.add_artist(plt.Line2D([.055,.945],[.66/h,.66/h],lw=1,color=PALE,transform=fig.transFigure))
    fig.text(.056,.31/h,foot,fontsize=10,color=GRAY)
    fig._desc=dict(version=version(n),index=n,tag=tag,title=title,subtitle=subtitle,note=foot)
    return fig


def write(fig,slug):
    FIG.mkdir(exist_ok=True,parents=True)
    info=fig._desc
    basename="%02d-%s"%(info["index"],slug)
    for ext in ("png","svg"):
        fig.savefig(FIG/(basename+"."+ext),dpi=200,metadata={"Date":None} if ext=="svg" else None)
    (FIG/(basename+".json")).write_text(json.dumps(dict(info,name=basename),ensure_ascii=False,indent=2),encoding="utf8")
    plt.close(fig)
    print(basename,flush=True)


def mapdata(key):
    p=ROOT/"maps/anchor"/key
    with np.load(str(p/"geometry.npz")) as z:
        return {k:z[k] for k in z.files},json.loads((p/"record.json").read_bytes())


def simple(ax,mode="x"):
    ax.grid(axis=mode,color=PALE,lw=.85)
    ax.tick_params(pad=8)


def caption(ax,value,x=0,y=1.03,**kw):
    ax.text(x,y,value,transform=ax.transAxes,weight="bold",va="bottom",**kw)


def dots(fig,items,x,y,dx):
    for i,(s,c) in enumerate(items):
        fig.add_artist(patches.Circle((x+i*dx,y),.005,color=c,transform=fig.transFigure))
        fig.text(x+i*dx+.012,y,s,color=GRAY,fontsize=10,va="center")


def box(ax,x,y,w,h,title,sub,c=TEAL,fill="#e6f4f1"):
    ax.add_patch(patches.FancyBboxPatch((x,y),w,h,boxstyle="round,pad=0.007,rounding_size=.017",
                                        facecolor=fill,edgecolor="none"))
    ax.text(x+.017,y+h*.674,title,weight="bold",color=c,va="center",fontsize=13)
    ax.text(x+.017,y+h*.29,sub,color=INK,va="center",fontsize=10)


def arrow(ax,a,b,c=GRAY):
    ax.annotate("",xy=b,xytext=a,arrowprops=dict(arrowstyle="-|>",color=c,lw=1.4))


def overview():
    for base in (True,False):
        n=1 if base else 2
        fig=plate(n,"原始算法   /   A4" if base else "探索算法   /   B8",
                  "A4 如何从四路图像走到下一步" if base else "把检测证据、路线可行性和停机判断分开",
                  "每次决策只接收当前和过去的观测。任务真值只供独立评价器使用。" if base else
                  "保留四路传感器、原始模型输入和官方离散动作。各模块可单独关闭。",
                  "实线表示决策顺序。执行后获取新图像，触发停止或达到预算时结束。" if base else
                  "B9 只在拒选或无站点时介入。Gazebo 使用共享的连续探索模块和原有独立终点控制器。")
        ax=fig.add_axes([.055,.14,.89,.605]);ax.axis("off")
        seq=([("01   当前观测","前、左、右、下 RGB-D"),
              ("02   几何地图","高度带投影与障碍膨胀"),("03   候选站点","信息增益、路径、历史分支"),
              ("04   模型建议","偏好站点、目标框与地标"),("05   独立核验","外观复核与三维反投影"),
              ("06   行动或停止","前往站点、接近或连续确认")] if base else
             [("01   观测与提议","同一输入下允许模型拒选"),("02   分离证据","当前确认与历史实例分开"),
              ("03   停止或接近","量测范围、视差与创新量"),("04   几何约束","预演转向和位移，查有限深度"),
              ("05   软偏好排序","信息、语义、记忆、代价和风险"),("06   有界恢复","验证短段、局部脱困、按需补看")])
        loc=[(.01,.666),(.36,.666),(.71,.666),(.71,.284),(.36,.284),(.01,.284)]
        for i,((x,y),(title,sub)) in enumerate(zip(loc,seq)):
            color,fill=(TEAL,"#e4f4f1") if i<3 else (BLUE,"#eaf0fa")
            box(ax,x,y,.28,.25,title,sub,color,fill)
        for x in (.29,.64):
            arrow(ax,(x,.79),(x+.07,.79))
            arrow(ax,(x+.07,.41),(x,.41))
        arrow(ax,(.85,.667),(.85,.535))
        ax.text(.89,.595,"探索",color=GRAY,fontsize=10,va="center")
        ax.text(.012,.09,"终止条件" if base else "独立预算",color=ORANGE,weight="bold",fontsize=13)
        ax.text(.146,.09,("无法选点、无候选、步数或调用用尽，或满足停止条件。" if base else
                           "150 个动作，32 次模型调用。每次主动补拍先转 6 步，后续再观测，最多两次。"),fontsize=12)
        write(fig,"baseline" if base else "controller")
    fig=plate(3,"对照设计   /   B0 · B9 · B8","相同输入下，三种方案何时改变动作",
              "B0 保留原始 A4。B9 只接管两类终止。B8 也会更改原本能继续的探索和停止决策。",
              "本图描述离线和待测策略。B9 继承原有路线选择的风险，未对原始成功轨迹重新作安全认证。")
    ax=fig.add_axes([.054,.14,.90,.59]);ax.axis("off")
    for j,(title,c,values) in enumerate([
        ("决策情形",GRAY,["已选站点","两次拒选","无站点","距离与连续性达标"]),
        ("B0   原始",SLATE,["执行原路线","结束","结束","停止"]),
        ("B9   仅恢复",TEAL,["执行原路线","短段或局部路线","脱困或按需补拍","停止"]),
        ("B8   完整",ORANGE,["量化检查并重排","短段或局部路线","脱困或付费补拍","还需独立位置支持"])]):
        x=.01+j*.25
        ax.text(x,.89,title,color=c,weight="bold",fontsize=14)
        for i,s in enumerate(values):
            y=.695-i*.185
            if not j:
                ax.axhline(y-.08,color=PALE,lw=.9)
            ax.text(x,y,s,va="center",fontsize=12.4,color=c if j and (i in (1,2) or j==3) else INK)
    write(fig,"changes")
    fig=plate(4,"论文阅读   /   方法矩阵","从研究问题选择可借鉴的模块","筛选 28 篇，精读 15 篇。表内优先列出与本次实验有关的设计，不跨基准排名。",
              "完整作者、版本、论文链接、原实验条件和开源地址见 literature.csv 及中文调研报告。",h=8.25)
    ax=fig.add_axes([.054,.105,.897,.69]);ax.axis("off")
    places=[.01,.235,.502,.781]
    for x,s in zip(places,["方法","主要机制","在本项目中的检验","证据类型"]):
        ax.text(x,.962,s,color=TEAL,weight="bold",fontsize=12)
    methods=[
        ("UAV-ON","空中目标导航与评分","保持四视角和离散动作","历史轨迹"),
        ("VLFM","语义价值与前沿选择","把模型偏好作为软分数","权重消融"),
        ("FUEL","分层规划与局部视点","路径、转向开销及近端短段","动作预演"),
        ("SG-Nav","图关系与候选目标复核","检查错误实例与停止门槛","反例分析"),
        ("I-FBE","探索效用与语义信息","分开测未知信息和语义","组件消融"),
        ("FSMP","采样与前沿协作","多尺度可达性筛查","局部恢复"),
        ("ESC","常识引导探索","降低硬依赖模型的代价","拒选案例"),
        ("SemExp","目标语义与地图分层","坐标化地标与历史证据","记忆消融"),
        ("VoroNav","候选路径的拓扑连接","检查路径而非只看端点","几何验证"),
        ("UAV-ON 2.0","遮挡与动态风险","分开报告到达和安全达成","待跨域验证")]
    for i,line in enumerate(methods):
        y=.87-i*.089
        ax.axhline(y-.04,color=PALE)
        for j,(x,s) in enumerate(zip(places,line)):
            ax.text(x,y,s,fontsize=11.55,weight="bold" if not j else "normal",color=TEAL if not j and i<5 else INK,va="center")
    write(fig,"reading")


if __name__=="__main__":
    # Keep all modules on the same style object even when run by file name.
    import sys
    sys.modules["figures"]=sys.modules[__name__]
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("part",choices=["all","overview","maps","charts","jetson","release"])
    args=p.parse_args()
    if args.part in ("overview","all"):
        overview()
    if args.part in ("maps","all"):
        import fig_maps
        fig_maps.render()
    if args.part in ("charts","all"):
        import fig_charts
        fig_charts.render()
    if args.part in ("jetson","all"):
        import fig_jetson
        fig_jetson.render()
    if args.part in ("release","all"):
        import fig_release
        fig_release.render()
