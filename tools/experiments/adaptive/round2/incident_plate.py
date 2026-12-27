"""Visual comparison of recorded geometric support and independent rectangle geometry."""
import numpy as np
from matplotlib.colors import ListedColormap

from .plates import BLUE, GEOM, GRAY, INK, ORANGE, OUT, TEAL, blank, finish, patches, plate, read, title


def incident():
    r=read("metrics/incident")
    with np.load(OUT/"diagnostics/incident.npz") as z:
        wall,seen,free,thin = (z[k].astype(bool) for k in ("wall","seen","free","thin"))
    p=np.asarray(r["route"])-r["origin"][:2]
    x,y=p[-1]
    a,b,c,d=r["rectangle"]
    fig=plate(11,"incident","失败复核","离最近的已测障碍很远，落点仍可能在墙内",
              "种子 2026122831  ·  货架通道，无执行偏差  ·  同一条路径在三种方案中触发接触，只算一个失效案例",
              "深色为已测墙体，绿色为支持区，橙色虚线围出实际货架。单像素线宽只用于解释反例，未改变已报告的原始地图与结果。",
              "H11 + H13    /    开发用例","metrics/incident.json | diagnostics/incident.npz")
    for i,(mode,caption) in enumerate([("full","原三段路径"),("zoom","最终落点附近"),("thin","单像素射线复查")]):
        x0=.052+i*.304
        title(fig,x0+.013,.72,caption)
        ax=fig.add_axes([x0,.25,.285,.44])
        z=np.zeros(seen.shape,int)
        z[seen]=1;z[free]=2
        if mode=="thin":
            z[~thin]=0
        z[wall]=3
        ax.imshow(z,extent=(-50.25,50.25,-50.25,50.25),cmap=ListedColormap(GEOM),vmin=0,vmax=3,interpolation="nearest")
        ax.add_patch(patches.Rectangle((a-r["origin"][0],b-r["origin"][1]),c-a,d-b,
                                       facecolor="#de69331a",edgecolor=ORANGE,lw=2,ls="--",zorder=2))
        ax.plot(*p.T,color=BLUE,marker="o",ms=5,lw=2,zorder=3)
        ax.scatter(x,y,color=ORANGE,s=90,edgecolor="white",zorder=4)
        if mode=="full":
            ax.set(xlim=(-8,7),ylim=(-13.5,1.5))
            ax.scatter(0,0,color=INK,s=52,zorder=4)
        else:
            ax.set(xlim=(x-2,x+2),ylim=(y-2,y+2))
            u,v=r["end_cell"]
            ax.add_patch(patches.Rectangle(((u-100)*.5-.75,(100-v)*.5-.75),1.5,1.5,
                                           fill=False,edgecolor=INK,lw=1.5,zorder=5))
        ax.set_xticks([]);ax.set_yticks([]);blank(ax)
        fig.text(x0+.143,.178,["地图最小净距 3.5 m","九格里有 3 格缺少支持","落点中心失去支持"][i],
                 color=GRAY,ha="center")
    finish(fig)


if __name__=="__main__":
    incident()
