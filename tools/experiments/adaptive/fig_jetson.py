"""Gazebo video and truth traces are only read here, after all flight decisions."""
from datetime import datetime
from PIL import Image
from figures import (np, ROOT, INK, GRAY, TEAL, ORANGE, BLUE, GOLD, SLATE, PALE, data, csvrows, plate, write)


def scene():
    fig=plate(25,"Gazebo   /   Jetson · 真实仿真相机","从遮挡到确认，图像里出现背包只是第一步",
              "三组真实仿真视频的采样帧。时间取自相机消息对应的模拟时钟。每个镜头均可在原始录像中定位。",
              "05 盲角高位目标，03 桌面有纸箱且地面有蓝色干扰，11 有两个同色背包。均为 B8 连续探索实验，未连接真实飞行器。",h=9.25)
    times={(s["trial"],s["idx"]):s["t"] for s in data("videos/frames.json")}
    for i,(trial,ids,labels) in enumerate([
        ("pair05-B8-t1",[76,304,495,761],["05  ·  高位盲角","转向","看见目标","通过"]),
        ("pair03-B8-t1",[94,378,567,1419],["03  ·  桌面遮挡","穿过房门","纸箱后方","未通过"]),
        ("pair11-B8-t1",[90,450,1802,2072],["11  ·  同色干扰","查看椅面","切换视点","通过"])]):
        for j,idx in enumerate(ids):
            x=.054+j*.225
            y=.614-i*.239
            ax=fig.add_axes([x,y+.006,.216,.19])
            ax.imshow(Image.open(ROOT/"videos"/trial/("frame-%04d.png"%idx)))
            ax.axis("off")
            fig.text(x+.016,y-.018,labels[j],weight="bold",fontsize=10.6,
                     color=INK if j!=3 else ORANGE if i==1 else TEAL)
            fig.text(x+.198,y-.018,"%.1f s"%times[trial,idx],fontsize=10.5,ha="right",color=GRAY)
    write(fig,"gazebo")


def tracks():
    totals=data("jetson/summary/graded.json")
    tracks=csvrows("jetson/summary/trajectories.csv")
    fig=plate(26,"Gazebo   /   成对轨迹","同一对策略，在不同布局中各有一次成功和失败",
              "独立观测器记录的世界坐标，单位 m。实线为原 A，虚线为连续 B8。圆点为起飞位置，方块为终点。",
              "图中只显示实际平面轨迹，不补画未经测绘的墙或通道。图例列出判分器报告的三维航程。配对样本相同，模型响应有随机性。")
    for j,(num,title) in enumerate([(3,"03    桌面遮挡 · 左侧"),(11,"11    同色干扰 · 左侧")]):
        x=.087+.46*j
        ax=fig.add_axes([x,.239,.367,.459])
        ax.set_title(title)
        ax.grid(color=PALE,lw=.7)
        ax.set(xlim=(.1,7.62),ylim=(-1.47,3.96))
        ax.set_aspect("equal",adjustable="box")
        for k,(name,c) in enumerate([("B0",BLUE),("B8",ORANGE)]):
            s=next(t for t in totals if t["pair"]==num and t["variant"]==name)
            path=np.array([[float(r["x"]),float(r["y"])] for r in tracks if r["trial"]==s["trial"]])
            ax.plot(*path.T,c=c,lw=2.0,ls="--" if k else "-",alpha=.93)
            ax.scatter(*path[0],c=INK,edgecolor="white",s=70,zorder=7)
            ax.scatter(*path[-1],c=c,edgecolor="white",s=72,zorder=5,marker="s")
            status="通过" if s["success"] else "未通过"
            fig.text(x+.185*k,.154,f"{name}   {status}   {s['path_length_m']:.2f} m",weight="bold",fontsize=11,color=c)
    write(fig,"flight")


def resources():
    trial="pair11-B8-t1"
    obs=[r for r in data("jetson/summary/resources.json") if r["trial"]==trial]
    calls=[r for r in data("jetson/summary/calls.json") if r["trial"]==trial]
    def dt(v):
        return datetime.strptime(v,"%m-%d-%Y %H:%M:%S")
    x=[(dt(s["time"])-dt(obs[0]["time"])).total_seconds() for s in obs]
    fig=plate(27,"Gazebo   /   Jetson · 11-B8","同色干扰任务的机载资源曲线和模型响应时间",
              "设备约每 2 秒采样一次，含仿真启动、导航、录像与收尾。CPU 为在线核心均值，GPU 为 GR3D，内存为整机用量。",
              "右下角横轴为 19 次请求的顺序，包含前置检查。其余横轴为墙钟时间。服务往返延迟与控制器执行耗时分开统计。",h=8)
    stats=[("整机负载   /   %",[("gpu_pct","GPU",TEAL),("cpu_pct","CPU",SLATE)]),
           ("温度   /   °C",[("cpu_c","CPU",SLATE),("gpu_c","GPU",TEAL)]),
           ("已用内存   /   MiB",[("ram_mib","RAM",BLUE)])]
    for i in range(4):
        ax=fig.add_axes([.107+.47*(i%2),.534-.367*(i//2),.361,.21])
        ax.grid(axis="y",color=PALE)
        if i==3:
            ax.set_title("模型响应   /   秒")
            ax.bar(np.arange(1,len(calls)+1),[c["seconds"] for c in calls],color=ORANGE,width=.68)
            ax.set(xticks=[1,5,10,15,19],xlabel="请求序号",xlim=(.35,len(calls)+.7))
            continue
        ax.set_title(stats[i][0])
        for key,label,c in stats[i][1]:
            ax.plot(x,[t[key] for t in obs],color=c,lw=1.35,label=label)
        ax.set(xlim=(0,max(x)),xlabel="记录开始后 / 秒")
        if i==0:
            ax.set_ylim(0,100)
        if i<2:
            ax.legend(loc="lower right",bbox_to_anchor=(1,1.0),ncol=2,fontsize=9,handlelength=1.5)
    write(fig,"jetson-load")


def render():
    scene()
    tracks()
    resources()
