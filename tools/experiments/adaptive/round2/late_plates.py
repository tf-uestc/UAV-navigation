"""Final plates. Values are read only from verified device measurements."""
import numpy as np
from .plates import (BLUE, COLORS, GRAY, INK, NAMES, ORANGE, PALE, TEAL, OUT, blank,
                     data, finish, one, patches, plate, read, title)


def closed():
    fig = plate(8,"closed","几何闭环","连续拒选后，新观察能覆盖多少原先不可见区域",
                "机载 CPU  ·  48 张独立布局，四种策略，两个执行条件  ·  同一地图配对，误差线为重抽 95% 区间",
                "每回合至多 60 个离散命令、12 次观察。可见格点按无遮挡、35 m 和水平视场计数。几何试验不评价语言识别或任务成功。",
                "H11    /    384 回合    ·    70378b7","metrics/closed-stats.json | metrics/closed.csv")
    for col,condition in enumerate((False,True)):
        x=.06+col*.457
        base=one("closed-stats",family="all",arm="B9",noisy=condition,metric="fraction")["mean"]
        title(fig,x,.712,("有执行偏差" if condition else "无执行偏差")+f"    /    B9 覆盖 {base*100:.2f}%")
        ax=fig.add_axes([x+.084,.23,.316,.43])
        points = [(family,arm) for family in ("all","cabins","aisles","courtyards")
                  for arm in ("no-look","B10","B11")]
        span = 0.
        for j,(family,arm) in enumerate(points):
            row=one("closed-stats",family=family,arm=arm,noisy=condition,metric="fraction")
            y = 3-j//3+.21-.21*(j%3)
            v,l,h = [row[k]*100 for k in ("estimate","low","high")]
            c=COLORS[arm]
            span = max(span,abs(l),abs(h))
            ax.plot([l,h],[y,y],c=c,lw=2)
            ax.scatter(v,y,color=c,s=45,zorder=3,label=NAMES[arm] if j<3 else None)
        ax.axvline(0,c=GRAY,lw=1)
        ax.grid(axis="x",color=PALE)
        ax.set_yticks(range(4),["开口围墙","货架通道","散布建筑","全部布局"])
        blank(ax)
        ax.set_ylim(-.47,3.5)
        ax.span=span
    common=max(1.,max(a.span for a in fig.axes)*1.12)
    for ax in fig.axes:
        ax.set_xlim(-common,common)
    fig.text(.068,.132,"相对 B9 的覆盖率差（百分点）",color=GRAY)
    fig.axes[0].legend(loc="lower right",bbox_to_anchor=(.94,.132),bbox_transform=fig.transFigure,
                       ncols=3,fontsize=10,borderaxespad=0)
    finish(fig)


def timing():
    fig=plate(9,"timing","排序耗时","用剩余通过次数的上界提前结束无望候选",
              "同一候选池、同一并列顺序  ·  每状态预热后交替计时，各取 3 次中位数  ·  原选路与加速选择逐项对照",
              "时间只含重排。两种平台的负载、系统及任务组成不同，不能直接比较计算能力。中断样本为同一组 10 条获准平移的路线。",
              "H12    /    de8dd4f","metrics/timing.json | metrics/crosscheck.json")
    rows=data("timing")
    labels=[r["platform"]+(" 四图" if r["scope"]=="four" else " 中断")+" · "+r["arm"] for r in rows]
    pos=np.arange(len(rows))[::-1]
    title(fig,.066,.705,"实际完成的扰动检查比例")
    ax=fig.add_axes([.18,.22,.285,.44])
    vals=[100*r["checked"]/r["full"] for r in rows]
    ax.barh(pos,[100]*len(rows),height=.45,color=PALE)
    ax.barh(pos,vals,height=.45,color=[COLORS[r["arm"]] for r in rows])
    for y,v in zip(pos,vals):
        ax.text(min(85,v+2),y,"%.1f%%"%v,va="center",fontsize=10)
    ax.set_yticks(pos,labels,fontsize=10)
    ax.set_ylim(-.55,5.55);ax.set_xlim(0,100);ax.set_xlabel("完整枚举为 100%");blank(ax)
    title(fig,.55,.705,"每次选路的排序耗时中位数")
    ax=fig.add_axes([.55,.22,.39,.44])
    ref=[r["full_ms_p50"] for r in rows]
    opt=[r["bounded_ms_p50"] for r in rows]
    for i,(v,w) in enumerate(zip(ref,opt)):
        ax.plot([v,w],[pos[i]]*2,color=PALE,lw=4)
        ax.scatter([v,w],[pos[i]]*2,c=[INK,TEAL],s=56,zorder=3)
        ax.annotate("%.1f"%v,(v,pos[i]),xytext=(8,0),textcoords="offset points",va="center",size=9)
        ax.annotate("%.1f"%w,(w,pos[i]),xytext=(-8,0),textcoords="offset points",ha="right",va="center",
                    size=9,color=TEAL)
    ax.set(xlim=(-max(ref)*.12,max(ref)*1.17),ylim=(-.55,5.55),xlabel="毫秒    /    深蓝为完整枚举，绿色为提前终止")
    ax.grid(axis="x",color=PALE);ax.set_yticks([]);blank(ax)
    finish(fig)


def paths():
    from .dashboard import track
    from .closed_summary import receipt
    records = receipt(OUT/"checks/paired.json.gz")["rows"]
    layouts = read("metrics/layouts")
    fig = plate(10,"layouts","仿真案例","不同布局中，路线如何随新观察改变",
                "每类取编号最小的布局及有偏差条件  ·  每幅图边长 108 m  ·  百分数为之后覆盖的原不可见格点比例",
                "黑点为起点，实线为实际完成的平移，圆点为采集位置，灰色为几何障碍。原地转动不会表现为平移。完整 48 组可在导览中切换。",
                "H11    /    固定示例    ·    70378b7","metrics/traces.json | metrics/layouts.json")
    for i,seed in enumerate(list(layouts)[::16]):
        y = .551-.203*i
        fig.text(.057,y+.104,["散布建筑","货架通道","开口围墙"][i],weight="bold",fontsize=12)
        fig.text(.057,y+.058,seed,color=GRAY,fontsize=9)
        for j,arm in enumerate(("B9","no-look","B10","B11")):
            x = .191+.19*j
            ax=fig.add_axes([x,y,.123,.18])
            r=next(t for t in records if str(t["key"])==seed and t["noisy"] and t["arm"]==arm)
            if i==0:
                fig.text(x+.011,.755,NAMES[arm],color=COLORS[arm],weight="bold")
            for a,b,c,d in layouts[seed]:
                ax.add_patch(patches.Rectangle((a,b),c-a,d-b,facecolor="#b8c9d1",lw=0))
            trace=track(r)
            ax.plot(*np.asarray(trace["line"]).T,color=COLORS[arm],lw=1.5)
            ax.scatter(*np.asarray(trace["stops"])[:,:2].T,s=12,c=COLORS[arm],zorder=3)
            ax.scatter([0],[0],s=19,c="#112535",zorder=4)
            ax.set(xlim=(-54,54),ylim=(-54,54),aspect="equal");ax.set_axis_off()
            fig.text(x+.118,y+.10,"%.1f%%"%(100*r["fraction"]),size=10,color=COLORS[arm],weight="bold")
            fig.text(x+.118,y+.051,"%d 步"%r["actions"],size=9,color=GRAY)
    finish(fig)


def render_late():
    closed()
    timing()
    paths()
