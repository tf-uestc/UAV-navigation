"""Diagnostic and validation plates with paired episode denominators."""
from collections import Counter

from figures import (np, patches, INK, GRAY, TEAL, ORANGE, GOLD, BLUE, SLATE, PALE,
                     AQUA, WARM, BG, VIOLET, data, csvrows, plate, write)


def historical():
    rows=csvrows("diagnostics/episodes.csv")
    groups=["A4","D4","A4-90","D4-90"]
    causes=["success","no_site","step_limit","schema_failure","call_limit","wrong_stop"]
    labels=["成功","无候选","动作用尽","回复无效","调用用尽","错误停止"]
    colors=[TEAL,ORANGE,SLATE,GOLD,VIOLET,INK]
    fig=plate(5,"历史成绩   /   CabinLake · 204 轮","四组共 176 次失败，82 次耗尽动作预算",
              "每组跑同样的 51 个任务，按最后一项终止原因互斥计数。柱段数字为任务数。",
              "A4 和 D4 采用官方四视角，后缀 -90 的策略额外旋转补拍。所有数据均按保存的真实动作重算。")
    ax=fig.add_axes([.145,.20,.79,.48])
    ax.set(xlim=(0,51),ylim=(-.55,3.55),xticks=[0,10,20,30,40,51],yticks=range(4),yticklabels=groups)
    ax.invert_yaxis()
    for i,g in enumerate(groups):
        h=Counter(r["cause"] for r in rows if r["group"]==g)
        assert sum(h.values())==51
        x=0
        for j,(cause,c) in enumerate(zip(causes,colors)):
            if not h[cause]:
                continue
            ax.barh(i,h[cause],left=x,height=.62,color=c,edgecolor="white",lw=.95)
            ax.text(x+h[cause]/2,i,str(h[cause]),color=INK if c==GOLD else "white",weight="bold",
                    ha="center",va="center",fontsize=13)
            x+=h[cause]
    for i,(label,c) in enumerate(zip(labels,colors)):
        fig.text(.144+i*.134,.724,"■   "+label,fontsize=11.7,weight="bold",color=c)
    write(fig,"failures")
    fig=plate(6,"历史成绩   /   A4 · 40 次失败","8 次失败只做了一次决策，其中 7 次没有站点",
              "按最后一次决策之前已经执行的动作数分段。只有一次决策的任务单独列出，避免把起点故障与后期探索混在一起。",
              "矩阵显示次数。终止原因只描述任务怎样结束，不能证明上游根因。动作耗尽任务中有 10 个超过一半动作用于旋转。")
    a=[t for t in rows if t["group"]=="A4" and t["sr"]=="0"]
    stages=["initial","early","middle","late"]
    ax=fig.add_axes([.059,.15,.881,.58])
    ax.axis("off")
    for i,t in enumerate(["阶段","首次决策","其余 0–49","50–99","100 及以上","总数"]):
        ax.text(.013 if i==0 else .071+.154*i,.959,t,ha="left" if not i else "center",color=GRAY,weight="bold")
    for j,reason in enumerate(causes[1:]):
        h=Counter(t["stage"] for t in a if t["cause"]==reason)
        y=.81-.167*j
        ax.text(.013,y,labels[j+1],va="center",fontsize=12)
        for i,stage in enumerate(stages):
            x=.225+.154*i
            val=h[stage]
            ax.add_patch(patches.Rectangle((x-.074,y-.076),.148,.15,color=BG))
            ax.add_patch(patches.Rectangle((x-.074,y-.076),.148,.15,color=TEAL,alpha=(val/11)**.7))
            ax.text(x,y,str(val),color="white" if val>=5 else INK if val else GRAY,va="center",
                    ha="center",fontsize=13.5,weight="bold" if val else "normal")
        ax.text(.841,y,str(sum(h.values())),fontsize=14.5,weight="bold",ha="center",va="center")
        ax.text(.98,y,f"{sum(h.values())/40:.1%}",ha="right",color=GRAY,va="center")
    write(fig,"stage")


def estimates():
    obs=data("metrics/anchor/tracking.json")
    paired={(o["episode"],o["step"]):{} for o in obs}
    for o in obs:
        paired[o["episode"],o["step"]][o["variant"]]=o
    errors=np.array([[v[k]["target_error"] for k in ("B0","B8")] for v in paired.values()])
    assert errors.shape==(132,2)
    fig=plate(20,"证据融合   /   06 · A4","一次跳变没有拖走此前的实例，近处误差仍会波动",
              "取出实际 A4 轨迹中有目标估计的 6 次观测。两条序列使用相同历史，逐状态计算。每个点表示一次估计。",
              "索引 03 的量测与原实例相距超过 3.25 m，单独关联。融合坐标只使用当时已有观测。真值仅用于右图评价。")
    p=[v for (ep,k),v in sorted(paired.items()) if ep=="6"]
    for i,title in enumerate(["主实例的平面坐标    /   m","与真值的三维距离    /    m，对数轴"]):
        ax=fig.add_axes([.081+.464*i,.206,.37,.49])
        ax.grid(color=PALE)
        ax.set_title(title)
        for j,(name,c) in enumerate([("B0",SLATE),("B8",TEAL)]):
            t=[d[name] for d in p]
            x=np.array([int(o["step"][-3:]) for o in t])
            if i==0:
                xy=np.array([o["predicted"] for o in t])[:,:2]
                pos=xy[x!=3]
                ax.plot(*pos.T,c=c,lw=1.3,marker="o",ms=7 if j==0 else 5,linestyle="--" if not j else "-")
                if j==0:
                    for ind,(u,v) in zip(x[x!=3],pos):
                        ax.annotate(f"{ind:02}",(u,v),xytext=(4,6),textcoords="offset points",color=c)
                ax.set(xlim=(146.7,150.7),ylim=(-45.9,-43.25),xlabel="东向坐标    ·    索引 03 超出此窗口")
            else:
                ax.plot(x,[o["target_error"] for o in t],marker="o",ms=9 if j==0 else 4,c=c,lw=2.3 if j==0 else 1.6)
                ax.set(xticks=x,yscale="log",ylim=(.6,65),xlabel="观测索引")
                ax.set_yticks([1,2,5,10,20,40],[1,2,5,10,20,40])
        if i:
            ax.text(3.24,36,"34.87 m",color=ORANGE,va="center",weight="bold")
    fig.text(.397,.755,"●   原始估计",color=SLATE,weight="bold")
    fig.text(.514,.755,"●   多次融合",color=TEAL,weight="bold")
    write(fig,"track")
    fig=plate(21,"位置误差   /   132 次估计","融合略微改变均值，中位误差仍为 18.80 m",
              "从历史 A4 全部带目标估计的决策状态取出配对误差，两条累计分布曲线几乎重合。",
              "误差包含识别错误、选错实例及位置估计偏差。反复观测存在相关性，132 个状态不等同于 132 个独立任务。")
    ax=fig.add_axes([.11,.20,.46,.51])
    ax.grid(color=PALE)
    for i,(c,label) in enumerate([(SLATE,"原始估计"),(TEAL,"融合估计")]):
        ax.step(np.sort(errors[:,i]),np.arange(1,133)/132,where="post",c=c,lw=3 if i==0 else 1.7,
                ls="--" if i==1 else "-",label=label)
    ax.set(ylim=(0,1.04),xlim=(0,170),xlabel="三维误差   /   m")
    ax.set_yticks(np.arange(6)/5,[f"{i*20}%" for i in range(6)])
    ax.legend(loc="lower right")
    ax.axvline(5,c=GOLD,ls=":",lw=1.3)
    d=errors[:,0]-errors[:,1]
    for i,(a,b) in enumerate([("38.83 → 38.79 m","平均误差，绝对变化约 4 cm"),
                              ("45 / 132","两种方法在 5 m 内的数量相同"),
                              (f"{sum(d>1e-6)} 改善   ·   {sum(d< -1e-6)} 退化",f"其余 {sum(abs(d)<=1e-6)} 次误差差异小于百万分之一米")]):
        fig.text(.636,.636-.183*i,a,color=TEAL if i<2 else INK,fontsize=17,weight="bold")
        fig.text(.636,.584-.183*i,b,color=GRAY)
    write(fig,"errors")


def stop():
    rows=[s for s in data("metrics/anchor/stop_decisions.json") if s["variant"]=="B6"]
    rows.sort(key=lambda r:(-r["history_success"],int(r["episode"])))
    fig=plate(22,"停止判断   /   A4 → B6","挡下 3 次误停，同时推迟 4 次正确停止",
              "只在 A4 实际发出停止指令的位置检查 B6。下一次复核的结果未知，不能计为挽救或新增失败。",
              "11 次原本正确的停止中，17、27、31、45 被延后。3 次原本错误的停止全部来自开发集，缺少独立误停案例。")
    ax=fig.add_axes([.058,.153,.886,.58])
    ax.set(xlim=(-2.45,13.6),ylim=(-.6,3.75))
    ax.axis("off")
    for x,label,c in [(0,"原来正确    11 次",TEAL),(11,"原来错误    3 次",ORANGE)]:
        ax.text(x-.39,3.27,label,color=c,weight="bold",fontsize=13)
    for k,label in enumerate(["任务编号","原始 A4","加入 B6","变化"]):
        ax.text(-2.33,2.64-.712*k,label,color=GRAY,va="center",weight="bold")
    for x,s in enumerate(rows):
        ax.text(x,2.64,s["episode"].zfill(2),ha="center",va="center",weight="bold")
        for j,(lab,c) in enumerate([("停止",AQUA if s["history_success"] else WARM),
                                    ("复核" if s["veto"] else "停止",PALE if s["veto"] else AQUA)]):
            y=1.928-.712*j
            ax.add_patch(patches.Rectangle((x-.456,y-.31),.912,.62,facecolor=c))
            ax.text(x,y,lab,va="center",ha="center",fontsize=10.6)
        val="延后" if s["history_success"] else "拦截"
        ax.text(x,.504,val if s["veto"] else "—",ha="center",va="center",
                color=(ORANGE if s["history_success"] else TEAL) if s["veto"] else GRAY,fontsize=10.5)
    ax.axvline(10.5,0,1,color=GRAY,ls=":",lw=1)
    write(fig,"stop")


def ablation():
    rows=[s for s in data("metrics/anchor/variants.json") if s["split"]=="all"]
    fig=plate(23,"单步消融   /   51 任务 · 359 状态","把平移、补拍与其他可执行决策分开统计",
              "B4 的可执行数主要来自补拍提议。B9 只干预了 22 个原有终止状态。",
              "每个状态独立从历史开始。灰色含原地复核和停止。补拍每次消耗 6 步转向，后续观测未知。",h=8)
    ax=fig.add_axes([.216,.139,.625,.583])
    labels=["原始","拒选恢复","重排","脱困","主动补拍","目标融合","停止复核","探索组合","完整","仅恢复"]
    ax.set(yticks=range(10),yticklabels=[f"B{i}   {v}" for i,v in enumerate(labels)],ylim=(9.6,-.65),xlim=(0,360))
    ax.set_xticks([0,60,120,180,240,300,359])
    ax.grid(axis="x",c=PALE)
    for i,(c,t) in enumerate([(TEAL,"可走平移"),(GOLD,"补拍提议"),(SLATE,"其他可执行")]):
        fig.text(.216+.158*i,.759,"■   "+t,color=c,weight="bold")
    fig.text(.871,.759,"可执行总数",color=GRAY,weight="bold")
    for i,t in enumerate(rows):
        assert t["variant"]==f"B{i}"
        start=0
        for k,(count,color) in enumerate([(t["move_ok"],TEAL),(t["looks"],GOLD),
                                         (t["executable"]-t["move_ok"]-t["looks"],SLATE)]):
            ax.barh(i,count,left=start,height=.66,color=color)
            if count>=23 or i==9 and k==1:
                ax.text(start+.5*count,i,str(count),color=INK if k==1 else "white",fontsize=8 if count<23 else 10.2,
                        ha="center",va="center",weight="bold")
            start+=count
        ax.text(394,i,str(t["executable"]),ha="center",va="center",weight="bold")
    write(fig,"ablation")
    rows={s["setting"]:s for s in data("ablations/anchor/sensitivity_deltas.json")}
    params=[("semantic-0","关闭模型偏好"),("gain-0","关闭信息增益"),("memory-0","关闭记忆"),
            ("risk-0","关闭风险惩罚"),("turn-0","关闭转向代价"),("prefix_steps-0","禁用短段"),
            ("prefix_steps-1","只执行一步短段"),("prefix_steps-3","至多三步短段"),
            ("look_limit-0","禁止补拍"),("min_departure-3.5","禁从膨胀区出发")]
    fig=plate(24,"开发集敏感性   /   33 任务 · 232 状态","禁用短段改变 59 个状态的动作，关闭记忆只改变 1 个",
              "只改动一个参数。比较 B8 默认配置与改动后产生不同动作或路线的状态数。",
              "最右列为通过检查的平移数量变化。改路线不代表改对。完整权重、视差、补拍和 75 / 100 / 125 步预算见独立表。",h=8)
    ax=fig.add_axes([.251,.145,.58,.578])
    ax.set(yticks=range(len(params)),yticklabels=[s for k,s in params],xlim=(0,78),ylim=(9.55,-.55))
    ax.grid(axis="x",color=PALE)
    fig.text(.25,.755,"与默认动作不同的状态数",weight="bold")
    fig.text(.868,.755,"平移增减",weight="bold")
    for i,(k,_) in enumerate(params):
        t=rows[k]
        ax.barh(i,t["paths_different"],height=.56,color=TEAL if i<5 else SLATE)
        ax.text(t["paths_different"]+1.2,i,str(t["paths_different"]),va="center",weight="bold")
        ax.text(88,i,str(t["admitted_delta"]),va="center",ha="center",
                color=ORANGE if t["admitted_delta"] else GRAY,weight="bold")
    write(fig,"sensitivity")


def rear():
    r=data("metrics/rear_control.json")
    fig=plate(28,"同一起点   /   51 组真实补拍","增加后方画面后，重新生成的候选路线明显变长",
              "从 A4-90 的第一次采集中移除第五视角，保留同一组前四张图。恢复第五张后，有限深度通行面积的变化中位数为 +179.75 m²。",
              "此图只评价几何。两端均有 172 条候选，8 个起点两端均无站点。图左取各任务站点路径均长，图右计数通过整段检查的路线。")
    ax=fig.add_axes([.085,.206,.318,.504])
    for s in r:
        if s["truncated_mean_path"] is not None:
            a,b=s["truncated_mean_path"],s["fixed_mean_path"]
            ax.plot([0,1],[a,b],lw=1,alpha=.31,c=BLUE)
            ax.scatter([0,1],[a,b],s=23,alpha=.42,c=[TEAL,ORANGE])
    ax.set(xticks=[0,1],xticklabels=["原四图","加入后方并重选"],xlim=(-.23,1.26),ylim=(0,63))
    ax.set_title("43 个非空起点    /    路线均长，m")
    ax.grid(axis="y",color=PALE)
    ax.text(.095,2,"中位 6.75",weight="bold",color=TEAL)
    ax.text(.546,57,"中位 53.0",weight="bold",color=ORANGE)
    ax=fig.add_axes([.63,.206,.295,.504])
    labels=["只用原四图","加图保留旧路线","再计入新朝向","加图并重新选点"]
    ax.set(yticks=range(4),yticklabels=labels,ylim=(3.59,-.56),xlim=(0,69))
    ax.set_title("通过全程几何检查的路线数")
    ax.grid(axis="x",color=PALE)
    for i,k in enumerate(["truncated_admitted","carried","turned","fixed_admitted"]):
        y=sum(s[k] for s in r)
        ax.barh(i,y,height=.53,color=[TEAL,SLATE,SLATE,ORANGE][i])
        ax.text(y+1,i,str(y),weight="bold",va="center")
    write(fig,"rear")


def render():
    historical()
    estimates()
    stop()
    ablation()
    rear()
