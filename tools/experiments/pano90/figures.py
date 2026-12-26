"""Render data-backed overview plates, annotated cases, and paper-ready PNG/SVG files."""
import argparse
from collections import defaultdict
import math
from pathlib import Path
import textwrap

import matplotlib
matplotlib.use("Agg")
from matplotlib import font_manager
import matplotlib.pyplot as plt
from matplotlib.patches import Wedge, Circle, Rectangle, Patch
from matplotlib.colors import ListedColormap
from matplotlib.ticker import PercentFormatter
import numpy as np
from PIL import Image

from audit import read, lines, records

INK="#172d43"
LIGHT="#e0e9ed"
MUTED="#486177"
A="#0a827c"
D="#ac4a23"
BLUE="#4267bb"
COLORS=[A,D]
LAB=["A4-90","D4-90"]
for face in ["Microsoft YaHei","Noto Sans CJK SC","SimHei","WenQuanYi Zen Hei"]:
    if any(f.name==face for f in font_manager.fontManager.ttflist):
        plt.rcParams["font.family"]=[face,"DejaVu Sans"]
        break
plt.rcParams.update({"axes.spines.top":False,"axes.spines.right":False,"axes.spines.left":False,
                     "axes.edgecolor":LIGHT,"axes.titlelocation":"left","axes.titleweight":"bold",
                     "axes.titlepad":14,"font.size":11,"axes.unicode_minus":False,
                     "axes.labelcolor":MUTED,"xtick.color":MUTED,"ytick.color":MUTED,
                     "axes.titlecolor":INK,"text.color":INK,"figure.dpi":110,"svg.hashsalt":"pano90"})


def write(fig, path):
    path.parent.mkdir(parents=True,exist_ok=True)
    for ext in ("png","svg"):
        fig.savefig(path.with_suffix("."+ext),dpi=180,bbox_inches="tight",pad_inches=.18,
                    facecolor="white",metadata={"Date":None} if ext=="svg" else None)
    plt.close(fig)


def header(fig,title,note):
    fig.text(.05,.971,title,fontsize=18,weight="bold",va="top")
    fig.text(.05,.9,note,fontsize=10,color=MUTED,va="top")
    fig.subplots_adjust(left=.075,right=.975,top=.77,bottom=.12,wspace=.35,hspace=.62)


def grid(ax):
    ax.grid(axis="y",color=LIGHT,lw=.8)
    ax.set_axisbelow(True)
    ax.tick_params(length=0,pad=6)


def bar(ax,title,vals,labels=LAB,percent=False,decimals=1,upper=None,colors=COLORS):
    grid(ax)
    ax.set_title(title,fontsize=12)
    top=upper or max(vals+[.01])*1.25
    pos=np.arange(len(vals))
    ax.bar(pos,vals,.54,color=colors)
    ax.set_xticks(pos,labels)
    ax.set_ylim(0,top)
    if percent:
        ax.yaxis.set_major_formatter(PercentFormatter(1,decimals=0))
    for x,y in enumerate(vals):
        s=f"{y:.1%}" if percent else f"{y:.{decimals}f}"
        ax.text(x,y+top*.027,s,ha="center",weight="bold",fontsize=10)


def sensors(out):
    fig,axs=plt.subplots(1,3,figsize=(12,5.1))
    header(fig,"一个观测点的三种采集方式","俯视示意图，机头初始朝上。扇区表示名义水平视场。下视相机只以中心圆点表示。")
    for i,(ax,label,angles,caption) in enumerate(zip(axs,
            ["原四相机","旋转八视角","四相机加后视补拍"],
            [[0,90,180],list(range(0,360,45)),[0,90,180,270]],
            ["水平 270°，0 步","前视相机，每隔 45° 采集，21 步","左转 6 × 15°，左相机补拍后方"])):
        ax.set_aspect("equal")
        ax.set_xlim(-1.26,1.26); ax.set_ylim(-1.28,1.25)
        ax.axis("off")
        ax.add_patch(Circle((0,0),1,facecolor="#f3f6f8",ec=LIGHT))
        for j,deg in enumerate(angles):
            c=D if i==2 and deg==270 else A
            ax.add_patch(Wedge((0,0),1,deg-45,deg+45,facecolor=c,alpha=.20,ec=c,lw=1))
            x=math.cos(math.radians(deg)); y=math.sin(math.radians(deg))
            ax.annotate("",(.81*x,.81*y),(0,0),arrowprops=dict(arrowstyle="-|>",color=c,lw=1.5))
            if i!=1:
                ax.text(1.1*x,1.1*y,{90:"前",180:"左",0:"右",270:"后"}[deg],color=c,ha="center",va="center")
        if i!=1:
            ax.add_patch(Circle((0,0),.135,fc=INK))
            ax.text(0,0,"下",color="white",ha="center",va="center",fontsize=9)
        if i==0:
            ax.text(0,-.68,"后方盲区",ha="center",color=MUTED)
        if i==2:
            ax.annotate("",(-.45,.08),(-.05,.5),arrowprops=dict(arrowstyle="->",color=D,lw=2,connectionstyle="arc3,rad=.4"))
        ax.set_title(label,loc="center",fontsize=13)
        ax.text(.5,-.035,caption,transform=ax.transAxes,ha="center",fontsize=10)
    write(fig,out/"01-cameras")


def scene(root,row,out):
    folder=root/row["folder"]/"step-000"
    fig,axs=plt.subplots(2,5,figsize=(15.2,7.1))
    header(fig,f"任务 {row['episode_id']}   {row['name']} 的起点观测",
           "上排为仿真器原始 RGB，下排为沿像素射线的距离。颜色范围 0 至 100 米，由深到浅表示由近到远。")
    fig.subplots_adjust(left=.035,right=.985,top=.76,bottom=.075,wspace=.045,hspace=.05)
    for j,t in enumerate(["前视  0","左视  1","右视  2","下视  3","后方补拍  4"]):
        ax=axs[0,j]
        with Image.open(folder/f"view{j}.png") as photo:
            ax.imshow(photo)
        ax.set_title(t,color=D if j==4 else INK,fontsize=12,pad=8)
        with np.load(folder/f"view{j}.npz") as block:
            depth=block["depth_perspective"]
        im=axs[1,j].imshow(depth,cmap="viridis",vmin=0,vmax=100)
        ax.axis("off");axs[1,j].axis("off")
    cb=fig.colorbar(im,cax=fig.add_axes([.72,.04,.25,.014]),orientation="horizontal")
    cb.ax.tick_params(labelsize=8)
    write(fig,out/("02-observation-"+row["episode_id"]))


def tracks(root,rows,out):
    samples={}
    for r in rows:
        folder=root/r["folder"]
        trace=read(folder/"actions.json")
        path=np.array([s["ned"] for s in trace])
        truth=np.array([s["ned"] for s in lines(folder/"physical.jsonl")])
        task=read(folder/"task.json")
        goal=np.atleast_2d(task["pose"])
        samples[r["policy"]]=path,truth,goal
    allp=np.vstack([data for triple in samples.values() for data in triple])
    center=(allp.min(axis=0)+allp.max(axis=0))*.5
    span=max(30,max(np.ptp(allp[:,:2],axis=0))*.60+5)
    fig,axs=plt.subplots(1,2,figsize=(11.6,6.9))
    header(fig,f"任务 {rows[0]['episode_id']}   {rows[0]['name']} 的两条轨迹",
           "北向上。圆点为起点，方块为终点，星号为目标。虚线圈仅示意 20 米水平半径，正式评分按三维距离计算。")
    fig.subplots_adjust(left=.07,right=.97,wspace=.25)
    for ax,r in zip(axs,rows):
        path,truth,goals=samples[r["policy"]]
        color=COLORS["AD".index(r["policy"])]
        ax.set_title(f"{r['policy']}4-90     {REASONS.get(r['cause'],r['cause'])}     终距 {float(r['dts']):.1f} m",fontsize=12)
        ax.set_aspect("equal")
        ax.set_xlim(center[1]-span,center[1]+span)
        ax.set_ylim(center[0]-span,center[0]+span)
        ax.set_xlabel("东向 / m");ax.set_ylabel("北向 / m")
        ax.grid(color=LIGHT,lw=.7)
        for x,y,z in goals:
            ax.add_patch(Circle((y,x),20,ls="--",ec="#8fa1b0",fc="#e9f0f7",alpha=.55))
            ax.scatter(y,x,marker="*",s=210,c=INK,zorder=6)
        ax.plot(path[:,1],path[:,0],".-",color=color,lw=2.4,ms=5,label="指令轨迹")
        ax.plot(truth[:,1],truth[:,0],ls="--",color=INK,lw=.9,label="仿真位姿")
        ax.scatter(path[0,1],path[0,0],marker="o",s=100,c="white",edgecolors=color,lw=2,zorder=4)
        ax.scatter(path[-1,1],path[-1,0],marker="s",s=45,c=color,zorder=5)
    fig.legend(*axs[0].get_legend_handles_labels(),loc="upper right",bbox_to_anchor=(.96,.87),ncol=2,frameon=False,fontsize=9)
    write(fig,out/("task-"+rows[0]["episode_id"]))


def evidence(root,row,out):
    folder=root/row["folder"]
    for step in sorted(folder.glob("step-*/recognition.json"),key=lambda p:p.parent.name):
        det=read(step)["response"].get("target")
        if not det:
            continue
        n=det["view"]
        f=step.parent
        if not (f/"map.png").exists():
            continue
        fig,axs=plt.subplots(1,3,figsize=(13,5.8))
        header(fig,f"任务 {row['episode_id']}   {row['policy']}4-90   {f.name}   视角 {n}",
               "橙框为模型输出。中图为传感器栅格与候选点。右图基于地标投影，坐标相对观测点，未标注的区域表示缺少记录。")
        fig.subplots_adjust(top=.77,bottom=.12,left=.015,right=.985,wspace=.19)
        with Image.open(f/f"view{n}.png") as ph:
            axs[0].imshow(ph)
            scale=np.array([*ph.size,*ph.size])/1000
        x,y,r,b=np.array(det["box"])*scale
        axs[0].add_patch(Rectangle((x,y),r-x,b-y,lw=2,fill=False,ec="#ff5722"))
        axs[0].axis("off")
        with Image.open(f/"map.png") as ph:
            axs[1].imshow(ph)
        axs[1].axis("off")
        ax=axs[2]
        origin=np.array(read(f/"views.json")["origin"][:2])
        ax.scatter(0,0,marker="^",color=INK,s=80)
        ax.axvline(0,lw=.6,color=LIGHT);ax.axhline(0,lw=.6,color=LIGHT)
        landmarks=read(f/"decision.json").get("landmarks",[]) if (f/"decision.json").exists() else []
        for i,(label,point) in enumerate(landmarks[:8]):
            u,v=np.array([point["x"],point["y"]])-origin
            ax.scatter(u,v,color=A,s=28)
            ax.annotate(str(i+1),(u,v),xytext=(3,4),textcoords="offset points",color=A,fontsize=8)
        candidates=read(f/"choices.json") if (f/"choices.json").exists() else []
        for item in candidates:
            u,v=np.array([item["x"],item["y"]])-origin
            ax.scatter(u,v,color=BLUE,marker="s",s=32)
            ax.annotate(item["id"],(u,v),xytext=(3,4),textcoords="offset points",color=BLUE)
        hit=read(f/"identity.json").get("subject") if (f/"identity.json").exists() else None
        label="未得到三维确认"
        if hit:
            u,v=np.array([hit["x"],hit["y"]])-origin
            ax.scatter(u,v,marker="*",s=170,color=D)
            label="目标 ENU (%.1f, %.1f, %.1f) m"%(hit["x"],hit["y"],hit["z"])
        ax.set_title(label,fontsize=10)
        ax.set_box_aspect(1)
        ax.set_aspect("equal",adjustable="datalim")
        ax.margins(.23)
        ax.set_xlabel("东向 / m")
        ax.set_ylabel("北向 / m")
        legend="   ".join(str(i+1)+" "+str(v[0])[:26] for i,v in enumerate(landmarks[:8]))
        fig.text(.04,.008,legend[:138] or "本次观测没有提取到可绘制的地标。",fontsize=9,color=MUTED)
        write(fig,out/("detection-"+row["episode_id"]+"-"+row["policy"]))
        return True
    return False


REASONS={"success":"成功","collision":"碰撞","wrong_stop":"误停","step_limit":"步数耗尽",
         "schema_failure":"回复不合规","no_site":"无候选点","call_limit":"调用耗尽"}


def outcomes(dest,out,groups,pairs,rows):
    fig,axs=plt.subplots(1,4,figsize=(13,5.4))
    header(fig,"相同任务下的导航成绩","每组柱上方为均值。成功率的误差线为 Wilson 95% 区间。DTS 越低越好，其余指标越高越好。")
    fig.subplots_adjust(wspace=.45)
    for ax,(k,title) in zip(axs,[("sr","成功率  SR"),("osr","曾到达率  OSR"),("spl","路径加权成功率  SPL"),("dts","终点距离  DTS / m")]):
        vals=[float(g[k]) for g in groups]
        bar(ax,title,vals,percent=k!="dts",upper=1.08 if k!="dts" else None)
        if k=="sr":
            ax.errorbar([.23,1.23],vals,yerr=[[v-float(g["low"]) for v,g in zip(vals,groups)],
                                           [float(g["high"])-v for v,g in zip(vals,groups)]],
                        color=INK,linestyle="none",capsize=4)
    write(fig,out/"03-outcomes")
    fig,axs=plt.subplots(2,1,figsize=(13.2,5.1))
    header(fig,"逐任务配对结果","按任务编号排列，蓝绿色为成功，浅灰为失败。格内是结束时与目标的距离，单位为米，四舍五入。")
    for ax,subset in zip(axs,[pairs[:26],pairs[26:]]):
        if not subset:
            ax.axis("off")
            continue
        m=np.array([[int(r[p+"_sr"]) for r in subset] for p in "AD"])
        ax.imshow(m,cmap=ListedColormap(["#edf1f5",A]),vmin=0,vmax=1,aspect="auto")
        ax.set_xticks(range(len(subset)),[r["episode"] for r in subset],fontsize=10)
        ax.set_yticks([0,1],LAB)
        ax.tick_params(length=0,pad=7)
        for j,r in enumerate(subset):
            for i,p in enumerate("AD"):
                ax.text(j,i,f"{float(r[p+'_dts']):.0f}",color="white" if m[i,j] else MUTED,ha="center",va="center",fontsize=9)
            ax.axvline(j+.5,color="white",lw=2)
        ax.axhline(.5,color="white",lw=2)
    write(fig,out/"04-tasks")
    cats=records(dest/"categories.csv")
    fig,axs=plt.subplots(1,3,figsize=(13.8,5.5))
    header(fig,"哪些任务更容易完成","每组第一根柱为 A4-90，第二根柱为 D4-90。横轴标出各层任务数，柱上为成功次数。小样本只作描述。")
    order=["front","side","rear","0-20","20-40","40-60","60+","small","mid","medium","middle","big","large"]
    for ax,(key,label) in zip(axs,[("direction","起始方向"),("distance_bin","起始距离 / m"),("size","目标尺寸")]):
        data={(r["value"],r["group"]):r for r in cats if r["dimension"]==key}
        keys=sorted({k for k,p in data},key=lambda k:order.index(k) if k in order else 99)
        x=np.arange(len(keys))
        ax.set_title(label,fontsize=12)
        def label_count(k):
            counts=[data.get((k,p),{}).get("n","0") for p in LAB]
            return counts[0] if counts[0]==counts[1] else "/".join(counts)
        ax.set_xticks(x,[f"{k}\n(n={label_count(k)})" for k in keys],fontsize=10)
        grid(ax)
        ax.set_ylim(0,1.12)
        ax.yaxis.set_major_formatter(PercentFormatter(1,decimals=0))
        for i,p in enumerate(LAB):
            buckets=[data.get((k,p),{}) for k in keys]
            bars=ax.bar(x+(i-.5)*.38,[float(d.get("sr",np.nan)) for d in buckets],.35,color=COLORS[i],label=p)
            ax.bar_label(bars,labels=[d.get("success","") for d in buckets],padding=3,fontsize=10)
    fig.subplots_adjust(bottom=.21)
    write(fig,out/"05-strata")
    causes=sorted({r["cause"] for r in rows if r["cause"]!="success"},
                  key=lambda k:(-sum(r["cause"]==k for r in rows),k))
    fig,ax=plt.subplots(figsize=(10,5.7))
    header(fig,"失败时最后发生了什么","每个失败任务只计一次。这里展示程序终止原因，不能单凭这一项判断最早出错的模块。")
    fig.subplots_adjust(left=.16)
    y=np.arange(len(causes))
    for i,p in enumerate("AD"):
        v=[sum(r["cause"]==k and r["policy"]==p for r in rows) for k in causes]
        ax.bar_label(ax.barh(y+(i-.5)*.38,v,.34,color=COLORS[i],label=LAB[i]),padding=5)
    ax.set_yticks(y,[REASONS.get(c,c) for c in causes])
    ax.invert_yaxis()
    ax.set_xlabel("任务数")
    ax.legend(loc="lower right",bbox_to_anchor=(1,1.01),ncol=2,frameon=False,fontsize=9)
    ax.xaxis.set_major_locator(matplotlib.ticker.MaxNLocator(integer=True))
    ax.tick_params(length=0,pad=6)
    write(fig,out/"06-endings")
    fig,axs=plt.subplots(1,4,figsize=(13,5.2))
    header(fig,"获得一次任务结果需要多少资源","按有效轮取平均，包含导航失败。Token 含输入和输出。费用按记录用量估算，未核对服务商账单。")
    fig.subplots_adjust(wspace=.53)
    for ax,(k,title) in zip(axs,[("elapsed_s","总用时 / s"),("vlm_calls","模型调用 / 次"),("tokens","Token / 千"),("estimated_cny","模型费用 / 元")]):
        vals=[float(g[k]) if k!="tokens" else (float(g["input_tokens"])+float(g["output_tokens"]))/int(g["n"])/1000 for g in groups]
        bar(ax,title,vals,decimals=4 if k=="estimated_cny" else 1)
    write(fig,out/"07-inference")
    if (dest/"historical.csv").exists():
        hist=records(dest/"historical.csv")
        fig,axs=plt.subplots(2,2,figsize=(12.4,8.2))
        header(fig,"历史 20 个任务上的六组结果","同编号历史比较。绿色为策略 A，橙色为策略 D。代码和运行条件存在差异，不能单独归因于新增视角。")
        fig.subplots_adjust(top=.81,hspace=.52,bottom=.065,wspace=.24)
        for ax,(k,title) in zip(axs.flat,[("sr","SR"),("osr","OSR"),("spl","SPL"),("dts","DTS / m")]):
            bar(ax,title,[float(g[k]) for g in hist],[g["group"] for g in hist],
                percent=k!="dts",colors=COLORS*3)
        write(fig,out/"08-history")


def timeline(root,dest,out,rows):
    schedule=read(dest/"scheduler.json")
    start=schedule["sessions"][0][0]
    def minutes(x):
        return (float(x)-start)/60
    notes="横轴为自首轮验证开始经过的分钟数，包含验证与正式队列之间的停顿。"
    fig,ax=plt.subplots(figsize=(14,5.3))
    header(fig,"动态队列的实际任务分配",notes+" 白色间隙包括等待、环境准备与重启。")
    attempts=records(root/"attempts.csv")
    for r in attempts:
        if not r["ended"]:
            continue
        x=minutes(r["began"])
        y=int(r["slot"])
        length=minutes(r["ended"])-x
        c=COLORS["AD".index(r["id"][-1])] if r["state"]=="COMPLETED" else "#e2b52c"
        ax.barh(y,length,.58,left=x,color=c,ec="white",lw=.5)
        if r["state"]!="COMPLETED":
            ax.plot(x,y-.36,"v",color="#d29c00",markersize=7)
        if length>minutes(schedule["sessions"][-1][1])*.021:
            ax.text(x+length/2,y,r["id"].split("-")[1],ha="center",va="center",color="white",fontsize=8)
    ax.set_yticks([1,2,3],["W1","W2","W3"])
    ax.set_ylim(3.65,.3)
    ax.set_xlim(left=0)
    ax.set_xlabel("经过时间 / min")
    ax.legend(handles=[Patch(color=c,label=name) for c,name in zip(COLORS+["#e2b52c"],LAB+["环境异常"])],
              loc="lower right",bbox_to_anchor=(1,1.01),ncol=3,frameon=False,fontsize=9)
    write(fig,out/"09-dispatch")
    fig,axs=plt.subplots(2,1,figsize=(12.6,7.4),sharex=True)
    header(fig,"计算资源使用情况",notes)
    fig.subplots_adjust(top=.81,hspace=.2)
    data=records(dest/"resources.csv")
    for i,(s,e,_) in enumerate(schedule["sessions"]):
        group=[r for r in data if s<=float(r["t"])<=e]
        x=[minutes(r["t"]) for r in group]
        for ax,key,c,label in ((axs[0],"cpu_pct",D,"CPU"),(axs[0],"gpu_pct",A,"GPU"),(axs[1],"vram_mib",BLUE,"显存")):
            ax.plot(x,[float(r[key]) if r.get(key) else np.nan for r in group],
                    lw=1.1,alpha=.89,color=c,label=label if not i else None)
    for ax,label,top in zip(axs,["利用率 / %","显存 / MiB"],[105,12288]):
        grid(ax)
        ax.set_ylabel(label)
        ax.set_ylim(0,top)
        ax.legend(loc="upper right",ncol=2,fontsize=9)
    axs[1].set_xlabel("经过时间 / min")
    write(fig,out/"10-usage")
    fig,axs=plt.subplots(1,2,figsize=(12.5,5.2))
    header(fig,"实验完成进度与累计成功率","按各组实际完成时间更新。早期任务少，曲线易受个别任务影响，不能据此判断效果趋稳。")
    for j,p in enumerate("AD"):
        arm=sorted([r for r in rows if r["policy"]==p],key=lambda r:float(r["ended"]))
        x=[minutes(r["ended"]) for r in arm]
        n=np.arange(1,len(arm)+1)
        for ax,vals in zip(axs,[n,np.cumsum([int(r["sr"]) for r in arm])/n]):
            grid(ax)
            ax.step(x,vals,where="post",color=COLORS[j],label=LAB[j],lw=2)
            ax.set_xlabel("经过时间 / min")
            ax.legend(frameon=False)
    axs[0].set_ylabel("已完成 / 轮")
    axs[0].yaxis.set_major_locator(matplotlib.ticker.MaxNLocator(integer=True))
    axs[1].yaxis.set_major_formatter(PercentFormatter(1,decimals=0))
    axs[1].set_ylim(0,1.02)
    write(fig,out/"11-progress")


def evolution(root,dest,out):
    group=defaultdict(list)
    for p in records(dest/"prompts.csv"):
        group[p["id"]].append(p)
    candidates=[id for id,chain in group.items() if len(chain)>1]
    if not candidates:
        return
    case="CabinLake-29-D" if "CabinLake-29-D" in candidates else max(candidates,key=lambda k:len(group[k]))
    steps=group[case][:4]
    row=next(r for r in records(dest/"episodes.csv") if r["id"]==case)
    folder=root/row["folder"]
    fig=plt.figure(figsize=(12.6,2.15+1.72*len(steps)))
    fig.text(.05,.954,f"任务 {row['episode_id']}   D4-90 的核验问题如何变化",fontsize=18,weight="bold",va="top")
    fig.text(.05,.873,"按时间顺序列出模型生成的原文节选。绿色标记表示本轮核验确实接收了之前生成的问题。",color=MUTED)
    for i,p in enumerate(steps):
        y=.777-i*.74/len(steps)
        step=folder/p["step"]
        result=read(step/"recognition.json")["response"] if (step/"recognition.json").exists() else {}
        fig.text(.05,y,p["step"],weight="bold")
        fig.text(.05,y-.05,("已接收" if p["received"] else "首轮"),color=A if p["received"] else MUTED)
        fig.text(.27,y,"核验结果  "+result.get("status","无有效回复"),color=D,weight="bold")
        txt=textwrap.fill(p["generated"] or "未生成新问题",width=79,max_lines=4,placeholder="…")
        fig.text(.27,y-.023,txt,va="top",fontsize=10,linespacing=1.5,parse_math=False)
    write(fig,out/"12-prompts")


def recheck(root,rows,out):
    """Compare a direction through two independent scans. No oracle box is drawn."""
    row=next((r for r in rows if r["id"]=="CabinLake-29-D"),None)
    if not row:
        return
    folder=root/row["folder"]
    first=folder/"step-000"
    fresh=folder/"step-000-review"
    if not (fresh/"views.json").is_file():
        return
    det=read(first/"recognition.json")["response"].get("target")
    if not det or det["view"]!=4:
        return
    fig,axs=plt.subplots(1,3,figsize=(13.5,6.25))
    header(fig,"任务 29   同一个方向在复拍时换了编号",
           "餐车位于前两幅图左下部。橙框来自首轮核验。复拍再次左转，视角 4 改为面向树林。图中角度为地图坐标下的名义航向。")
    fig.subplots_adjust(left=.025,right=.975,wspace=.045,top=.72,bottom=.06)
    for i,(step,n,txt) in enumerate(((first,4,"初次后视"),(fresh,1,"复拍左视"),(fresh,4,"复拍后视"))):
        view=read(step/"views.json")["frames"][n]
        yaw=(math.degrees(view["pose"][3])+180)%360-180
        ax=axs[i]
        with Image.open(step/f"view{n}.png") as ph:
            ax.imshow(ph)
            if i==0:
                x,y,r,b=np.array(det["box"])*np.array([*ph.size,*ph.size])/1000
                ax.add_patch(Rectangle((x,y),r-x,b-y,lw=2,fill=False,ec="#e74b1c"))
        ax.axis("off")
        ax.set_title(f"{txt}   ·   view {n}   ·   {yaw:+.1f}°",fontsize=12,color=A if i!=2 else D)
    write(fig,out/"13-recheck")


def protocols(path,out):
    rows=records(path)
    fig,axes=plt.subplots(1,3,figsize=(14.4,5.4))
    header(fig,"相同任务下，四视角与补拍的成功率",
           "各面板按相同编号比较。横线表示 95% Wilson 区间。全量四视角由历史 20 个与新增 31 个任务合并。")
    for ax,split,title in zip(axes,["history20","new31","all51"],["历史编号 · 20 个","新增编号 · 31 个","全部任务 · 51 个"]):
        data={r["group"]:r for r in rows if r["split"]==split}
        for j,key in enumerate(("A4","A4-90","D4","D4-90")):
            r=data[key]
            c=A if j<2 else D
            y=3-j
            ax.plot([float(r["low"]),float(r["high"])],[y,y],color=c,lw=2)
            ax.scatter(float(r["sr"]),y,color=c if j%2 else "white",edgecolor=c,s=85,lw=2,zorder=3)
            ax.text(1.02,y,f'{r["success"]}/{r["n"]}',transform=ax.get_yaxis_transform(),va="center",fontsize=10)
        ax.set_yticks([3,2,1,0],["A4","A4-90","D4","D4-90"])
        ax.set_title(title)
        ax.set_xlim(-.025,max(.6,max(float(r["high"]) for r in rows)+.03))
        ax.set_ylim(-.5,3.5)
        ax.set_xticks([0,.2,.4,.6])
        ax.xaxis.set_major_formatter(PercentFormatter(1,decimals=0))
        ax.grid(axis="x",color=LIGHT)
        ax.tick_params(length=0,pad=7)
    fig.subplots_adjust(right=.94,wspace=.52)
    write(fig,out/"14-four-vs-sweep")


def render(root,dest,output):
    rows=records(dest/"episodes.csv")
    pairs=records(dest/"paired-all.csv")
    groups=[r for r in records(dest/"summary.csv") if r["cohort"]=="all"]
    out=output/"figures"
    sensors(out)
    for ep in ("29","45"):
        r=next((r for r in rows if r["episode_id"]==ep and r["policy"]=="A"),None)
        if r:
            scene(root,r,out)
    outcomes(dest,out,groups,pairs,rows)
    timeline(root,dest,out,rows)
    evolution(root,dest,out)
    recheck(root,rows,out)
    comparison=output/"official4/combined/comparison.csv"
    if comparison.exists():
        protocols(comparison,out)
    for pair in pairs:
        cohort=sorted([r for r in rows if r["episode_id"]==pair["episode"]],key=lambda r:r["policy"])
        tracks(root,cohort,output/"trajectories")
        for r in cohort:
            evidence(root,r,output/"semantic_maps")
    print(f"Rendered {len(pairs)} paired trajectories and overview plates in {output}")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("root",type=Path)
    p.add_argument("dest",type=Path)
    p.add_argument("output",type=Path)
    args=p.parse_args()
    render(args.root,args.dest,args.output)
