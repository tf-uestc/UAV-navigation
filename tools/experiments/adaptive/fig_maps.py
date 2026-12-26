"""Inspect real A4 observations and locally predicted steps. Never draw post-divergence frames."""
import json
from pathlib import Path

from PIL import Image
from figures import (np, ROOT, plt, ListedColormap, patches, INK, GRAY, TEAL, ORANGE,
                     BLUE, GOLD, SLATE, RAMP, PALE, AQUA, data, csvrows, plate, write)

EXT=(-50.25,50.25,-50.25,50.25)
VOID="#e7edf1"
SEA="#a1dcd0"
BAR="#f3ce99"


def get(key):
    path=ROOT/"maps/anchor"/key
    with np.load(path/"geometry.npz") as z:
        g=dict(z)
    return g,data(path/"record.json")


def base(ax,g,kind="safe",lim=50,ticks=None,head=None):
    area=np.zeros(g["known"].shape,dtype=int)
    if kind=="occupied":
        area[g["seen"]]=1
        colors=[VOID,SEA,INK]
    elif kind=="known":
        area[g["seen"]]=1
        area[g["known"]]=2
        colors=[VOID,BAR,SEA,INK]
    elif kind=="safe":
        area[g["seen"]]=1
        area[g["finite"]]=2
        area[g["allowed"]]=3
        colors=[VOID,"#fff",BAR,SEA,INK]
    else:
        colors=[VOID,INK]
    area[g["wall"].astype(bool)]=len(colors)-1
    ax.imshow(area,extent=EXT,cmap=ListedColormap(colors),vmin=0,vmax=len(colors)-1,interpolation="nearest")
    if head:
        ax.set_title(head)
    ax.set(xlim=(-lim,lim),ylim=(-lim,lim))
    if ticks is None:
        ticks=[-lim,-lim/2,0,lim/2,lim]
    ax.tick_params(labelsize=9)
    ax.set_xticks(ticks)
    ax.set_yticks(ticks)
    for sp in ax.spines.values():
        sp.set_visible(False)


def drone(ax,r):
    yaw=r["origin"][3]
    ax.scatter(0,0,marker=(3,0,np.rad2deg(yaw)-90),s=140,facecolor=ORANGE,
               edgecolor="white",lw=1.3,zorder=12)


def sites(ax,r,paths=False):
    o=np.array(r["origin"][:2])
    for s in r["sites"]:
        x,y=np.array([s["x"],s["y"]])-o
        if paths:
            a=np.array([o]+s["route"])-o
            ax.plot(*a.T,ls="--",lw=1.35,color=SLATE)
        ax.scatter(x,y,marker="o",color=BLUE,ec="white",s=120,lw=1,zorder=4)
        ax.text(x,y,s["id"],color="white",fontsize=8,va="center",ha="center",zorder=5,weight="bold")


def choice(ax,r,v):
    o=np.array(r["origin"][:2])
    a=np.array([o.tolist()]+[p[:2] for p in r["actions"][v]["poses"]])-o
    ax.plot(*a.T,color=ORANGE,lw=2.4)
    ax.scatter(*a[-1],s=90,color=ORANGE,ec="white",lw=1,zorder=7)
    drone(ax,r)


def notes(fig,lines,x=.51):
    for i,(s,a) in enumerate(lines):
        y=.684-i*.595/len(lines)
        fig.text(x,y,s,color=TEAL if i==0 else INK,fontsize=14.3,weight="bold")
        fig.text(x,y-.056,a,color=GRAY,fontsize=11.1)


def one(fig,g,r,lim=50,k="safe"):
    ax=fig.add_axes([.057,.154,.40,.586])
    base(ax,g,k,lim)
    drone(ax,r)
    return ax


def start():
    g,r=get("11-00")
    row=next(t for t in data("metrics/depth_control.json") if t["episode"]=="11")
    fig=plate(7,"起点诊断   /   11 · 00","地图上有大片空地，飞机所在的格子却被标为障碍",
              "下视相机的近距离深度经量化后落在中心格。恢复模块拒绝穿越该格，也没有沿未知区域前进。",
              "局部东、北坐标，单位 m。橙色三角形为机头，深蓝为障碍，浅棕为安全边界，绿色为原图可走区。")
    ax=one(fig,g,r,8,"known")
    ax.add_patch(patches.Circle((0,0),3.5,ls="--",lw=1.25,color=ORANGE,fill=False))
    notes(fig,[("原始中心净距    0.00 m",f"下视有 {row['n_down']} 个采样落入中心格，中位量化读数约 0.39 m。"),
               ("换回原始浮点深度    %.2f m"%row["raw_clear_m"],"中心格恢复，但紧邻格仍有障碍投影。"),
               ("仅保留水平视角    %.2f m"%row["horizontal_only_m"],"移除下视作为诊断对照，净距仍低于 3.5 m。"),
               ("0 个原站点   /   48 个局部试探均被拒绝","B9 提议付出旋转成本重新看，能否脱困需要新图像。")])
    write(fig,"blocked")
    path=ROOT/"maps/anchor"/"11-00"
    fig=plate(8,"传感器记录   /   11 · 00","同一时刻，四台相机看到的障碍距离差异很大",
              "上排为本轮模型收到的 RGB，下排为历史导航读取的射线距离。下视与水平相机均保留原方向。",
              "DepthPerspective，单位 m。颜色按平方根拉伸以区分近场。灰色表示零值或无效，100 m 档可能饱和。",h=8)
    with np.load(path/"depth.npz") as z:
        depth=z["d"]
    for i,view in enumerate(["前方","左侧","右侧","下方"]):
        ax=fig.add_axes([.052+.218*i,.475,.201,.289])
        ax.imshow(Image.open(path/f"rgb{i}.jpg"))
        ax.set_title(view)
        ax.axis("off")
        ax=fig.add_axes([.052+.218*i,.157,.201,.289])
        ax.set_facecolor(VOID)
        im=ax.imshow(np.sqrt(np.ma.masked_less_equal(depth[i],0)),cmap=RAMP,vmin=0,vmax=10,interpolation="nearest")
        ax.set(xticks=[],yticks=[])
        ax.set_xlabel("中位数 %.2f m"%np.median(depth[i][depth[i]>0]),fontsize=10)
    bar=fig.colorbar(im,cax=fig.add_axes([.924,.16,.012,.284]),ticks=[0,1,3,5,8,10])
    bar.ax.set_yticklabels([0,1,9,25,64,100])
    write(fig,"rgb-depth")


def grid():
    g,r=get("23-02")
    fig=plate(9,"局部几何   /   23 · 02","从历史投影到膨胀后的可行区域",
              "每格 0.5 m，机体在中心。两幅地图都只用本次及之前的观测，横轴向东，纵轴向北。",
              "深蓝为障碍，灰色未观测。左图青色是已观测非障碍格，右图再把安全边界标成浅棕色。面积按格计，单位 m²。")
    for i,(kind,label) in enumerate([("occupied","原始投影"),("known","应用净距门槛")]):
        ax=fig.add_axes([.053+i*.466,.159,.428,.562])
        mask=(g["seen"]&~g["wall"].astype(bool)) if i==0 else g["known"]
        base(ax,g,kind,head=f"{label}   /   青色区域 {mask.sum()*.25:,.1f} m²")
        drone(ax,r)
    write(fig,"occupancy")
    fig=plate(10,"深度消融   /   23 · 02","剔除仅由饱和射线支持的区域，通行范围随之缩小",
              "原始候选仍提供给模型。新规划器在动作预演时，要求有限深度支持，仅把当前格作为位姿证据。",
              "白色为旧图已见、有限深度无支持。青色为当前可走区。浅棕为净距不足区域，深蓝为障碍，灰色为未知。")
    one(fig,g,r)
    n=int(g["known"].sum())
    m=int(g["allowed"].sum())
    notes(fig,[(f"{n:,} 格    原始通行区域","保留原有投影，复现基线候选与模型输入。"),
               (f"{m:,} 格    单格锚定后的通行区","通过已知区域、障碍与深度三项筛查。"),
               (f"{1-m/n:.1%}    原图通行区域被排除","这一变化发生在运动检查层，不改写原始候选列表。"),
               ("代价    可能放弃实际可走的远处路径","白色区域还需要新观测，不能由这张图判定实际净空。")])
    write(fig,"finite")
    fig=plate(11,"前沿与候选   /   23 · 02","前沿格、备选站点与规划路径处在不同层级",
              "左图标出与未知格八邻接的可走格。右图展示原算法交给模型的 4 个候选和各自的参考路线。",
              "橙黄点为栅格边界诊断，不能把它当作最终站点。虚线是历史路径折线，未计入离散转角与步幅。")
    for i,title in enumerate(["空间边界   /   %d 格"%g["frontier"].sum(),"站点 A 至 D   /   原始参考路线"]):
        ax=fig.add_axes([.058+i*.463,.159,.422,.562])
        base(ax,g,"known",head=title)
        if i:
            sites(ax,r,True)
        else:
            v,u=np.where(g["frontier"])
            ax.scatter((u-100)*.5,(100-v)*.5,s=4,c=ORANGE,linewidths=0)
        drone(ax,r)
    write(fig,"frontiers")
    assert r["actions"]["B8"]["site"] == "C" and r["actions"]["B8"]["commands"].count("forward")==2
    fig=plate(12,"路线改变   /   23 · 02","模型偏好 A，量化后的路线没有通过拐角检查",
              "B8 保留原始 4 个站点，允许检查前两步短段。最终选择 C 方向的 10 m，并在到达后重新观测。",
              "两图都是当前时刻的动作预演。蓝点是原站点，虚线是参考折线，橙色实线是预测位移。后续真实观测未知。")
    for i,(v,t) in enumerate([("B0","原始 A4    选择 A"),("B8","完整策略    选择 C 的短段")]):
        ax=fig.add_axes([.058+i*.463,.159,.422,.562])
        base(ax,g,"safe",head=t)
        sites(ax,r,True)
        choice(ax,r,v)
    write(fig,"route-change")


def surfaces():
    for i,(key,prop) in enumerate([("6-06","support"),("23-02","gain")]):
        g,r=get(key)
        if not i:
            fig=plate(13,"目标证据   /   06 · 06","目标附近的历史证据强，但无法直接穿过障碍",
                      "在可走格上逐点计算跟踪实例的空间支持。色阶表示距离与时间衰减后的值，不代表检测概率。",
                      "橙色为原始机位，菱形为融合位置。此例 B8 接近路径受阻。热力图只表达偏好，不能替代通行性。")
        else:
            fig=plate(14,"信息增益   /   23 · 02","高信息区域可以引导探索，不能直接决定下一步",
                      "每个可走格向外发出 48 条射线，统计 17.5 m 范围内未被遮挡的未知采样占比。",
                      "蓝点为 A4 原站点。色阶是当前地图估计，实际发现的面积需要到达后重新计算。")
        ax=one(fig,g,r,50,"wall")
        im=ax.imshow(g[prop],extent=EXT,cmap=RAMP,vmin=0,vmax=1,interpolation="nearest")
        cb=fig.colorbar(im,cax=fig.add_axes([.444,.16,.012,.57]))
        cb.ax.tick_params(labelsize=10)
        if i:
            sites(ax,r)
            notes(fig,[("候选偏好    未见空间","沿扇形方向累计可见的未知格，遇墙停止计数。"),
                       ("决策代价    拐角、步数、转角","远处区域即使高亮，也要通过整段离散动作检查。"),
                       ("最终计划    C 的前两步","选择通过检查的短段，下一次感知后再做决策。")],.529)
        else:
            b=r["plans"]["B8"]["belief"]
            ax.scatter(*(b["fused"][:2]-g["origin"]),marker="D",s=70,color=GOLD,ec=INK)
            notes(fig,[(f"{b['views']} 个机位   /   同一估计实例","重复机位只留近期观测。超过关联门槛的目标另建实例。"),
                       ("10 m 的距离衰减尺度","指数核乘以时序衰减，取所有活跃实例中的最大值。"),
                       ("地图支持峰值    %.3f"%np.nanmax(g[prop]),"只显示目标支持分量，未合入地标、转角或风险。")],.529)
        write(fig,prop)


def visits():
    traj=csvrows("trajectories/CabinLake-A4-8.csv")
    rows=[s for s in csvrows("diagnostics/observations.csv") if s["episode"]=="8" and s["group"]=="A4"]
    fig=plate(15,"重复探索   /   08 · A4","成功轨迹也花了 59 个动作调整朝向",
              "任务 08 共执行 76 个动作，位移 80 m。轨迹图沿实际记录绘制，重复观测按诊断规则标出。",
              "轨迹单位 m，相对起点的东、北方向。左图橙圈为回访位置，右图橙线为回访观测。重复观测可能帮助核验，不能一概记为浪费。")
    p=np.array([[float(t[k]) for k in ("x","y")] for t in traj])
    p-=p[0].copy()
    ax=fig.add_axes([.065,.19,.38,.52])
    ax.plot(*p.T,color=SLATE,linewidth=1.6)
    ax.set_aspect("equal","datalim")
    ax.grid(color=PALE)
    ax.set_title("实际航迹    /   11 次观测")
    hist=np.array([int(s["offset"]) for s in rows])
    repeat=np.array([s["revisit"]=="1" for s in rows])
    ax.scatter(*p[hist].T,s=45,c=TEAL,zorder=2)
    ax.scatter(*p[hist[repeat]].T,s=185,edgecolor=ORANGE,lw=2,facecolor="none",zorder=4)
    ax.annotate("起点",p[0],xytext=(4,6),textcoords="offset points",color=TEAL)
    ax.annotate("停止",p[-1],xytext=(9,-4),textcoords="offset points",color=ORANGE)
    ax=fig.add_axes([.534,.205,.39,.51])
    for i,(label,names,c) in enumerate([("前进",["forward"],TEAL),("右转",["rotr"],BLUE),("左转",["rotl"],SLATE)]):
        idx=[int(t["step"]) for t in traj if t["name"] in names]
        ax.scatter(idx,[i]*len(idx),s=82,marker="|",color=c,lw=2.5)
        ax.text(79,i,str(len(idx)),color=c,weight="bold",va="center")
    for x,again in zip(hist,repeat):
        ax.axvline(x,color=ORANGE if again else GRAY,lw=1,alpha=.84 if again else .28,ls="--")
    ax.set(yticks=[0,1,2],yticklabels=["前进","右转","左转"],xlim=(-1,82),ylim=(-.42,2.42),xlabel="动作序号")
    ax.set_title("动作时间线    /    %d 次回访"%sum(repeat))
    write(fig,"repeat")


def scores():
    g,r=get("23-02")
    cs=r["plans"]["B8"]["candidates"]
    fig=plate(16,"站点评分   /   23 · 02","先用几何条件筛掉 A，再比较其余路线的得分",
              "同一观测下的 B8 评分分解。各项用配置权重加总。被拦截的路线不参与数值排名。",
              "分数没有概率含义。C 与 D 只比较短段，B 可以走完原路线。模型只选 A，因此三个合规方案的语义偏好均为零。")
    ax=fig.add_axes([.055,.18,.89,.56])
    ax.axis("off")
    w=json.loads(Path("configs/adaptive.yaml").read_bytes())["weights"]
    fields=["站点","路线","信息","语义","记忆","总步数","转角","回访","风险","总分"]
    xs=[.03,.14,.282,.373,.46,.553,.655,.745,.84,.944]
    for j,t in enumerate(fields):
        ax.text(xs[j],.94,t,ha="center",color=GRAY,weight="bold")
        if 2<=j<9:
            ax.text(xs[j],.848,("+" if j<5 else "-")+("%.2f"%list(w.values())[j-2]),color=GRAY,fontsize=10,ha="center")
    for i,c in enumerate(cs):
        y=.70-i*.166
        if c["site"]=="C":
            ax.add_patch(patches.Rectangle((.002,y-.077),.997,.154,facecolor=AQUA,linewidth=0))
        vals=[c["site"],{"corner":"拐角不通过","prefix":"取短段","known":"全程"}[c["reason"]]]
        vals+=[f"{c['parts'][k]:.3f}" if c["feasible"] else "—" for k in w]
        vals+=[("%.4f"%c["score"]) if c["feasible"] else "排除"]
        for j,txt in enumerate(vals):
            ax.text(xs[j],y,txt,ha="center",va="center",fontsize=11.5,
                    color=ORANGE if not c["feasible"] else TEAL if c["site"]=="C" else INK,
                    weight="bold" if j in (0,9) else "normal")
    ax.text(.005,.026,"表中各项为加权前数值。总步数与转角均已归一化，越大付出的代价越高。",color=GRAY)
    write(fig,"scores")


def cases():
    g,r=get("26-04")
    assert r["actions"]["B9"]["commands"] == ["rotr"]*6 + ["forward"]*2
    fig=plate(17,"无效选点   /   26 · 04","模型两次没有选点，几何检查留下一个可走短段",
              "原始任务在这里结束。B9 使用同一条模型记录和当前观测，独立检查 3 个候选的离散动作。",
              "蓝点与虚线为原候选与路线，橙线是 B9 预演的短段。结果只说明当时有路可尝试，不能推算最终是否成功。")
    ax=one(fig,g,r)
    sites(ax,r,True)
    choice(ax,r,"B9")
    notes(fig,[("A4    两次回复的站点均为空","提议中没有目标，也没有被模型选中的合法站点。"),
               ("复核    A、B、C 全程均被拦截","A 和 B 连短段也无法通过。C 方向近处有可走路段。"),
               ("B9    右转 6 步，向前 2 步","合计消耗 8 个动作，净位移 10 m。"),
               ("分歧点    后续必须采集新图像","到这里停止复用历史帧，避免把别的路线当作新证据。")])
    write(fig,"abstention")
    g,r=get("23-08")
    assert r["actions"]["B9"]["commands"] == ["rotr"]*6 + ["forward"]
    fig=plate(18,"局部脱困   /   23 · 08","原有站点为空，仍可向外退出膨胀区",
              "B9 检查 24 个方向、两个距离。只允许在已测空间内单步退出，路径净距不得下降，终点须恢复正常门槛。",
              "局部坐标单位 m。绿色线是通过筛选的方向，橙色线为选中动作。这里展示二维栅格检查，不等价于实机安全验证。")
    ax=one(fig,g,r,12)
    choices=[c for c in r["plans"]["B9"]["candidates"] if c["feasible"]]
    for c in choices:
        x,y=c["endpoint"]-g["origin"]
        ax.plot([0,x],[0,y],c=TEAL,lw=2)
        ax.scatter(x,y,c=TEAL,ec="white",s=45)
    choice(ax,r,"B9")
    notes(fig,[("起点    2.90 m 净距","位于膨胀区内，但离实际投影障碍仍有一定余量。"),
               (f"{len(choices)} / 48 条备选路线通过","拒绝障碍、拐角不明、未知空间与余量不足的路线。"),
               ("单步退出    右转 6 步，向前 5 m","终点所在格的净距为 3.50 m，恢复到门槛。"),
               ("边界    不从障碍格强行移动","地图误差和真实碰撞仍需后续闭环检验。")])
    write(fig,"egress")
    g,r=get("18-04")
    assert int(g["finite"].sum()) == 1 and r["actions"]["B9"]["commands"] == ["rotl"]*6
    fig=plate(19,"主动观测   /   18 · 04","没有足够的通行证据，先转向而不平移",
              "四个站点都缺乏完整的几何支持，局部脱困也失败。B9 提议把机头向左转 90 度，再取一组四视角。",
              "扇形仅示意机头转角，不代表测得的相机视野。蓝点是原站点，后续图片和结果均未知。")
    ax=one(fig,g,r)
    sites(ax,r)
    yaw=r["origin"][3]
    ax.add_patch(patches.Wedge((0,0),24,np.degrees(yaw),np.degrees(yaw)+90,color=GOLD,alpha=.27))
    for k,c in enumerate([ORANGE,TEAL]):
        theta=yaw+k*np.pi/2
        ax.arrow(0,0,21*np.cos(theta),21*np.sin(theta),width=.72,head_width=3.3,color=c)
    notes(fig,[("历史地图    已见 28,557 格","仅剩机体所在的 1 格，不能支持相邻平移。"),
               ("52 条方案    0 条可执行平移","4 条候选路线与 48 条局部路线均被挡下。"),
               ("橙色为当前机头    绿色为计划机头","6 次向左转向，每步 15 度，计入 150 步总预算。"),
               ("代价    后续仍需新的模型调用","每个任务最多补拍两次，禁止连续补拍。")])
    write(fig,"look")


def render():
    start()
    grid()
    surfaces()
    visits()
    scores()
    cases()
