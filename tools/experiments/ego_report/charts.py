"""Portable, editable SVG figures. No web services, model images or map tiles."""
import csv
import html
import math
from statistics import median
from pathlib import Path
from .explain import COLORS,FAIL,NAMES,SHORT,label,show,pct,diff,stop_reason
from .insights import ORDER

INK="#173338"
SOFT="#50646b"
GRID="#d8e2dd"
PALE="#edf3ef"
WARM="#cc582a"
TEAL="#00775f"
FAIL_ORDER=["planner","limit","invalid_reply","no_site","wrong_stop","collision","repeat","other"]
FAIL_COLORS=["#395979","#bb7030","#755483","#168475","#ae4e61","#7b2532","#766132","#737e87"]


def e(text):
    return html.escape(str(text),quote=True)


class Figure:
    def __init__(self,title,subtitle,height,width=1120):
        self.height=height
        self.width=width
        self.body=[f'<svg viewBox="0 0 {width} {height}" width="{width}" height="{height}" xmlns="http://www.w3.org/2000/svg" role="img">',
            '<title>'+e(title)+'</title><desc>'+e(subtitle)+'</desc>',
            '<style>text{font-family:"Microsoft YaHei","Noto Sans CJK SC","PingFang SC",sans-serif;font-variant-numeric:tabular-nums}</style>']
        self.rect(0,0,width,height,"#ffffff")
        self.rect(34,30,5,29,TEAL)
        self.text(53,54,title,26,INK,700)
        self.text(36,85,subtitle,15,SOFT)
        self.rule(36,105,width-36,105)

    def put(self,s):
        self.body.append(s)

    def text(self,x,y,s,size=15,fill=INK,bold=400,anchor="start"):
        self.put(f'<text x="{x:.2f}" y="{y:.2f}" font-size="{size}" font-weight="{bold}" text-anchor="{anchor}" fill="{fill}">{e(s)}</text>')

    def rect(self,x,y,w,h,fill,r=0):
        self.put(f'<rect x="{x:.2f}" y="{y:.2f}" width="{max(0,w):.2f}" height="{h}" rx="{r}" fill="{fill}"/>')

    def dot(self,x,y,r,c,edge="none",width=1):
        self.put(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="{r:.2f}" fill="{c}" stroke="{edge}" stroke-width="{width}"/>')

    def rule(self,x,y,xx,yy,c=GRID,w=1,dash="none"):
        self.put(f'<line x1="{x:.2f}" y1="{y:.2f}" x2="{xx:.2f}" y2="{yy:.2f}" stroke="{c}" stroke-width="{w}" stroke-dasharray="{dash}"/>')

    def curve(self,points,c,w=2.6,dash="none"):
        xy=" ".join("%.2f,%.2f"%(x,y) for x,y in points)
        self.put(f'<polyline points="{xy}" fill="none" stroke="{c}" stroke-width="{w}" stroke-dasharray="{dash}" stroke-linecap="round" stroke-linejoin="round"/>')

    def save(self,dest,footer):
        self.rule(36,self.height-57,self.width-36,self.height-57)
        self.text(36,self.height-24,footer,14,SOFT)
        dest.write_text("\n".join(self.body+["</svg>"]),encoding="utf-8")


def effect(data,folder):
    t=data["totals"]
    w=data["winner"]
    arms=list(t)
    f=Figure("在目标附近主动停止，才计为成功",
             "CabinLake  ·  圆点是成功率，细线表示 95% Wilson 区间。绿色短线处标出进入过目标范围的比例。",245+len(arms)*62)
    for x,caption in [(36,"方案"),(238,"成功 / 任务"),(374,"成功率"),(775,"进入过"),(875,"SPL"),(976,"碰撞数")]:
        f.text(x,135,caption,15,SOFT,600)
    for j in range(5):
        x=380+320*j/4
        f.text(x,161,str(j*25)+"%",13,SOFT,400,"middle")
        f.rule(x,168,x,169+len(arms)*62,GRID,1,"3 3")
    for i,k in enumerate(arms):
        a=t[k]
        y=195+i*62
        color=COLORS[k]
        f.dot(43,y,6,color)
        f.text(60,y-2,label(k,w),17,color,700)
        f.text(60,y+18,"原有回执" if k=="A4-fixed" else NAMES[k]+(" · B0" if k==w else ""),13,SOFT)
        f.text(242,y+5,f"{a['success']} / {a['n']}",17,INK,600)
        xx=lambda v:380+320*v
        lo,hi=map(xx,a["sr_ci"])
        f.rule(lo,y,hi,y,color,2)
        for x in (lo,hi):
            f.rule(x,y-4,x,y+4,color,1.6)
        f.rule(xx(a["osr"]),y-10,xx(a["osr"]),y+10,TEAL,3)
        f.dot(xx(a["sr"]),y,6.2,color,"#fff",1.4)
        f.text(711,y+5,pct(a["sr"]),14,color,600)
        f.text(778,y+5,pct(a["osr"]),15)
        f.text(875,y+5,pct(a["spl"]),15)
        f.text(980,y+5,a["collisions"],16,WARM if a["collisions"] else INK,600)
        if k in ("A4-fixed","P3"):
            f.rule(36,y+32,1084,y+32)
    f.save(folder/"outcomes.svg","SPL 将停对目标与路径效率合并评分。历史离散组只作背景参照。B0 直接复用第一阶段优胜组的同一批轨迹。")


def paired(data,folder):
    rows=data["tests"]
    w=data["winner"]
    if not rows:
        return
    f=Figure("换方案后，哪些任务的结果发生了变化？",
       "左侧是改进组减去对照组的成功率差，线段是任务配对自助法 95% 区间。右侧给出同题胜负数。",240+len(rows)*65)
    lim=max(10,math.ceil(max(abs(v)*100 for x in rows for v in (x["sr_ci"] or []) if v is not None)/10)*10) if any(
           x["n"]>1 for x in rows) else 100
    pos=lambda v:520+195*v*100/lim
    for n in (-1,-.5,0,.5,1):
        x=520+195*n
        f.text(x,148,diff(n*lim,0),14,SOFT,400,"middle")
        f.rule(x,164,x,f.height-78,INK if n==0 else GRID,1.6 if n==0 else 1)
    for x,s in ((36,"改进组   /   对照组"),(753,"差值"),(869,"新增"),(931,"失去"),(997,"校正 p")):
        f.text(x,148,s,14,SOFT,600)
    for i,a in enumerate(rows):
        y=195+i*65
        color=COLORS[a["arm"]]
        f.text(36,y-1,label(a["arm"],w)+"  /  "+label(a["base"],w),16,color,700)
        f.text(36,y+19,str(a["n"])+" 个配对任务",13,SOFT)
        if None not in a["sr_ci"]:
            l,h=map(pos,a["sr_ci"])
            f.rule(l,y,h,y,color,2.2)
            for x in (l,h):
                f.rule(x,y-5,x,y+5,color,2)
        f.dot(pos(a["delta_sr"]),y,6.8,color,"#fff",1.5)
        f.text(753,y+4,diff(100*a["delta_sr"]),16,color,700)
        f.text(871,y+4,a["wins"],16,TEAL,600)
        f.text(934,y+4,a["losses"],16,WARM,600)
        f.text(998,y+4,show(a.get("p_holm"),3),15)
    f.save(folder/"paired.svg","差值单位为百分点。精确双侧 McNemar 检验按阶段做 Holm 校正。离散与连续对照不参与校正。")


def failures(data,ins,folder):
    groups=[k for k in ORDER if k in data["totals"]]
    f=Figure("失败发生在哪一步？","每条横带只统计未成功的任务，按最后一条终止记录互斥分类。数字为回合数。",270+len(groups)*60)
    included=[(k,c) for k,c in zip(FAIL_ORDER,FAIL_COLORS) if any(ins["arms"][g]["fail"].get(k) for g in groups)]
    for i,(k,c) in enumerate(included):
        x=36+i*131
        f.rect(x,129,13,13,c,2)
        f.text(x+19,141,FAIL[k],13)
    for i,k in enumerate(groups):
        y=179+i*60
        f.text(36,y+21,label(k,data["winner"]),16,COLORS[k],700)
        t=data["totals"][k]
        n=t["n"]-t["success"]
        x=223
        f.rect(x,y,735,30,PALE,2)
        for reason,color in included:
            num=ins["arms"][k]["fail"].get(reason,0)
            size=735*num/n if n else 0
            if num:
                f.rect(x,y,size,30,color)
                f.text(x+size/2,y+20,num,13,"#fff",700,"middle")
                x+=size
        f.text(978,y+21,f"{n} / {t['n']} 失败",14)
    f.save(folder/"failures.svg","同一组的横带宽度归一化为该组全部失败数。详细终止码、发生频数与原始证据见失败明细表。")


def timeline(data,source,folder):
    if not data["ops"]:
        return
    with (source/"attempts.csv").open(encoding="utf-8-sig") as h:
        rows=list(csv.DictReader(h))
    o=data["ops"]
    f=Figure("三路隔离的动态补位记录","每个色块代表一次启动到结束的时间。空档包含初始化、并发降级或阶段等待。",470)
    for i,k in enumerate(ORDER[1:]):
        f.rect(36+152*i,124,13,13,COLORS[k],2)
        f.text(56+152*i,136,label(k,data["winner"]),14)
    f.rect(845,124,13,13,"#9ca9ab",2)
    f.text(865,136,"基础设施异常",14)
    scale=max(1,o["run_hours"])
    axis=lambda v:135+(float(v)-o["start_epoch"])/3600*940/scale
    for i in range(3):
        f.text(36,206+i*62,"槽位 "+str(i),15,SOFT,600)
        f.rect(135,180+i*62,940,39,PALE,3)
    for row in rows:
        c=COLORS[row["id"].split("-")[0]] if row["state"]=="COMPLETED" else "#9ca9ab"
        x=axis(row["began"])
        w=axis(row["ended"])-x
        f.rect(x,180+int(row["slot"])*62,max(.7,w-.6),39,c,1)
    followers=[float(row["began"]) for row in rows if row["id"].startswith("B")]
    if followers:
        mark=axis(min(followers))
        f.rule(mark,167,mark,353,INK,1.5,"4 2")
        f.text(min(965,mark+8),170,"第二阶段",13,INK,600)
    for i in range(0,int(scale)+1,max(1,math.ceil(scale/10))):
        x=135+940*i/scale
        f.rule(x,353,x,360,SOFT)
        f.text(x,382,str(i)+" h",14,SOFT,400,"middle")
    f.save(folder/"slots.svg",f"首个正式启动到最后结束历时 {show(o['run_hours'],2)} 小时，共降档 {o['drops']} 次、自动升档 {o['ups']} 次。该时长不包含环境部署。")


def draw_case(data,item,folder):
    ep=item["episode"]
    subject=data["subjects"][str(ep)]
    records={r["arm"]:r for r in data["rows"] if r["episode"]==ep}
    tracks={k:data["tracks"][records[k]["job_id"]] for k in item["arms"]}
    width,height=600,414
    points=[v[1:3] for tr in tracks.values() for v in tr]
    for gx,gy,_ in subject["target"]:
        points.extend([(gx-20,gy-20),(gx+20,gy+20)])
    xx,yy=zip(*points)
    scale=min((width-48)/max(1,max(xx)-min(xx)),(height-48)/max(1,max(yy)-min(yy)))
    cx,cy=.5*(max(xx)+min(xx)),.5*(max(yy)+min(yy))
    transform=lambda x,y:(337+(x-cx)*scale,330-(y-cy)*scale)
    f=Figure(f"任务 {ep:02d}  ·  {subject['name']}","  /  ".join((item["title"],"俯视轨迹，单位为米，北向朝上")),626)
    f.rect(36,122,width,height,"#f4f7f4",6)
    spacing=next(j for j in (1,2,5,10,20,25,50,100,200,500,1000) if scale*j>=40)
    for j in range(-10,11):
        x,y=transform(round(cx/spacing)*spacing+j*spacing,round(cy/spacing)*spacing+j*spacing)
        if 37<x<635:
            f.rule(x,122,x,536,"#dce6df")
        if 124<y<535:
            f.rule(36,y,636,y,"#dce6df")
    for gx,gy,_ in subject["target"]:
        x,y=transform(gx,gy)
        f.put('<g fill-opacity=".10" stroke-dasharray="5 3">')
        f.dot(x,y,scale*20,TEAL,TEAL,1.4)
        f.put("</g>")
        f.rule(x-5,y,x+5,y,TEAL,2)
        f.rule(x,y-5,x,y+5,TEAL,2)
    for i,(k,tr) in enumerate(tracks.items()):
        coords=[transform(v[1],v[2]) for v in tr]
        f.curve(coords,COLORS[k],3 if i==0 else 2.7,["none","8 4","3 4"][i%3])
        x,y=coords[-1]
        f.dot(x,y,5.5,COLORS[k],"#fff",1.4)
    x,y=transform(*subject["origin"][:2])
    f.rect(x-4,y-4,8,8,INK)
    f.rect(48,493,35+spacing*scale,35,"#fff",3)
    f.rule(61,517,61+spacing*scale,517,INK,2)
    f.text(61+spacing*scale/2,511,str(spacing)+" m",12,SOFT,600,"middle")
    f.text(671,149,"实测路线与停点",19,INK,700)
    f.text(671,176,"方块为起点，实心圆为终点，十字为评分目标。",14,SOFT)
    for j,(k,tr) in enumerate(tracks.items()):
        r=records[k]
        y=221+101*j
        f.rule(673,y-6,710,y-6,COLORS[k],3,["none","8 4","3 4"][j%3])
        f.text(724,y,label(k,data["winner"]),17,COLORS[k],700)
        f.text(1078,y,"成功" if r["sr"] else FAIL[r["failure"]],15,TEAL if r["sr"] else WARM,700,"end")
        f.text(671,y+26,"路径 "+show(r["path_m"])+" m    最近 "+show(r["closest_m"])+" m    结束 "+show(r["dts"])+" m",15)
        f.text(671,y+51,"耗时 "+show(r["wall_s"],0)+" 秒    模型 "+str(r["vlm_calls"])+" 次    SPL "+pct(r["spl"]),14,SOFT)
        f.rule(671,y+71,1084,y+71)
    f.text(671,540,"绿色虚线为 20 米水平投影，评分计入高度。",14,SOFT)
    f.save(folder/f"case-{ep:02d}.svg","连续曲线按采样轨迹简化，历史离散线只连接记录落点。地图不含障碍轮廓。标注位置仅用于完成后的评估。")


def alignment(data,folder):
    """Display discrepancies against a simple rotation-only reference, after scoring."""
    group=[r for r in data["rows"] if r.get("fit_ok") and "rms_displacement_m" in r]
    if not group:
        return
    angle=median(abs(r["registration_deg"]) for r in group)
    slope=2*math.sin(math.radians(angle)*.5)
    x_max=10*max(1,math.ceil(max(r["rms_displacement_m"] for r in group)/10))
    y_max=5*max(1,math.ceil(max(max(r["rms_xy_m"],r["raw_delta_rms_xy_m"]) for r in group)/5),
                 math.ceil(x_max*slope/5))
    f=Figure("离起点越远，坐标偏差如何变化",
        f"水平最大位移至少 5 米的 {len(group)} 个计分回合。每个回合对应一对点，同一条实测轨迹使用两种坐标处理方式核对。",602)
    x=lambda m:89+630*m/x_max
    y=lambda m:466-292*m/y_max
    f.text(45,140,"水平位置均方根误差（米）",15,INK,600)
    for j in range(6):
        yy=y(j*y_max/5)
        xx=x(j*x_max/5)
        f.rule(89,yy,719,yy)
        f.text(76,yy+5,str(int(j*y_max/5)),14,SOFT,400,"end")
        f.rule(xx,174,xx,469,GRID,1,"4 5")
        f.text(xx,491,str(int(j*x_max/5)),14,SOFT,400,"middle")
    f.text(404,525,"相对起点的水平位移均方根值（米）",15,INK,500,"middle")
    f.rule(x(0),y(0),x(x_max),y(x_max*slope),INK,1.6,"5 5")
    for k,color in (("rms_xy_m",WARM),("raw_delta_rms_xy_m",TEAL)):
        f.put('<g opacity=".64">')
        for r in group:
            title=r["job_id"]+" · "+("注册坐标" if k=="rms_xy_m" else "相对位移")+" · "+show(r[k],3)+" m"
            f.put("<g><title>"+e(title)+"</title>")
            f.dot(x(r["rms_displacement_m"]),y(r[k]),3.35,color,"#ffffff",.5)
            f.put("</g>")
        f.put("</g>")
    f.rect(757,140,325,376,"#f2f6f3",12)
    f.text(783,178,"各回合的误差中位数",17,INK,700)
    for j,(k,title,color) in enumerate((("rms_xy_m","导航实际使用的注册坐标",WARM),
                                          ("raw_delta_rms_xy_m","仅比较里程计相对位移",TEAL))):
        top=219+98*j
        f.dot(787,top-5,5,color)
        f.text(801,top,title,15,INK)
        f.text(782,top+40,show(median(r[k] for r in group),3)+" m",27,color,700)
    f.rule(782,389,1054,389)
    f.rule(782,420,813,420,INK,1.7,"5 5")
    f.text(824,425,"纯旋转的理论参考",15,INK,600)
    f.text(782,459,"取注册角绝对值中位数 "+show(angle,2)+"°",14,SOFT)
    f.text(782,487,"每偏离起点 10 米约差 "+show(slope*10,2)+" 米",14,SOFT)
    f.save(folder/"alignment.svg","相对位移以首帧对齐。虚线只描述几何关系。图中数值用于离线诊断，未修改导航、目标判定或任何回合的得分。")


def screening(ins,folder):
    """Plot recorded relative offsets, never a reconstruction of unseen terrain."""
    examples=ins["screening_examples"]
    if not examples:
        return
    labels=ins["screening_names"]
    colors={"obstacle":"#a63348","inflation":"#cd761a","unobserved":"#356b99","visited":"#7761a3"}
    swatches=[(colors[key],labels[key]) for key in colors]+[(SOFT,"其他拒绝"),(TEAL,"可行")]
    fig=Figure("B9 检查了哪些脱困方向？",
         "俯视图，每个点代表一条备选路线的终点。颜色表示整条路线的检查结果。两圈半径分别为 2.4 米、4.8 米。",635)
    for i,(c,text) in enumerate(swatches):
        xx=59+i*179
        fig.dot(xx,135,6,c)
        fig.text(xx+13,140,text,15)
    width=1048/len(examples)
    for i,q in enumerate(examples):
        x=36+(i+.5)*width
        y=355
        if i:
            fig.rule(x-width/2,166,x-width/2,555)
        fig.text(x,189,"第 %02d 题   ·   第 %d 次观测"%(q["episode"],int(q["step"].split("-")[1])+1),
                 18,INK,700,"middle")
        for r in (61,122):
            fig.dot(x,y,r,"none",GRID,1.2)
        fig.rule(x-134,y,x+134,y,GRID,1,"4 4")
        fig.rule(x,y-134,x,y+134,GRID,1,"4 4")
        fig.text(x,215,"北",13,SOFT,400,"middle")
        fig.text(x+149,y+5,"东",13,SOFT,400,"middle")
        fig.dot(x,y,5,INK)
        for p in q["offsets"]:
            px,py=x+p["dx"]*122/4.8,y-p["dy"]*122/4.8
            color=TEAL if p["feasible"] else colors.get(p["reason"],SOFT)
            fig.put("<g><title>"+e(p["site"]+" · "+labels.get(p["reason"],p["reason"]))+"</title>")
            if p["site"]==q["chosen"]:
                fig.dot(px,py,11,"none",INK,2)
            fig.dot(px,py,7.4,color,"#fff",1.2)
            fig.put("</g>")
        fig.text(x,517,"脱困路线通过 %d / %d"%(q["extra_passed"],q["extra"]),17,INK,600,"middle")
        ending={"look":"执行补看","halt":"未继续移动","visit":"派发移动指令"}.get(q["action"],"未派发")
        fig.text(x,547,ending,15,TEAL if q["intervention"] else SOFT,600,"middle")
    chosen=any(p["site"]==q["chosen"] for q in examples for p in q["offsets"])
    symbol="选中的脱困点带有深色外圈。" if chosen else "以上观测均未选中脱困点。"
    fig.save(folder/"screening.svg","中心为当次观测位置。"+symbol+"图中使用导航估计坐标，没有实飞的路线不计入里程。")


def contact_chart(data,folder):
    """Draw distances to the last recorded spline geometry, in centimetres."""
    contacts=[q for q in data["contacts"] if q["usable"]]
    if not contacts:
        return
    f=Figure("发生碰撞前，里程计位置离末段规划路线有多远？",
      "纵轴为机载里程计位置到最后一条样条折线的最短三维距离，单位为厘米。每一行独立显示同一量程。",230+156*len(contacts))
    lim=max(2,math.ceil(max(v["max_m"] for v in contacts)*100/2)*2)
    timeline=lambda v:295+750*(1+v/3.)
    for tick in (-3,-2,-1,0):
        f.text(timeline(tick),137,"碰撞" if not tick else str(-tick)+" 秒前",14,SOFT,600,"middle")
    for idx,v in enumerate(contacts):
        y0=253+156*idx
        y=lambda cm:y0-cm*94/lim
        tone=COLORS[v["arm"]]
        for cm in (0,lim//2,lim):
            f.text(280,y(cm)+5,str(cm),14,SOFT,400,"end")
            f.rule(295,y(cm),1045,y(cm),GRID)
        for tick in (-3,-2,-1,0):
            f.rule(timeline(tick),y(lim),timeline(tick),y(0),GRID,1,"4 3")
        points=[(timeline(t),y(d*100)) for t,d in v["last_three_s"]]
        f.curve(points,tone,2.25)
        for x,b in points:
            f.dot(x,b,2.8,tone)
        f.dot(*points[-1],5.2,tone,"white",1.1)
        f.text(36,y0-70,v["job_id"],20,tone,700)
        f.text(36,y0-39,"窗内最大  "+show(100*v["max_m"],1)+" cm",15)
        f.text(36,y0-12,"末次采样  "+show(100*v["last_m"],1)+" cm",15)
    f.save(folder/"collisions.svg","比较只用里程计与样条的空间几何，不表示同一时刻的跟踪误差、机体到障碍物的净空或碰撞对象。")


def render(data,ins,cases,source,folder):
    folder.mkdir(exist_ok=True,parents=True)
    effect(data,folder)
    paired(data,folder)
    failures(data,ins,folder)
    alignment(data,folder)
    screening(ins,folder)
    contact_chart(data,folder)
    timeline(data,source,folder)
    for item in cases:
        draw_case(data,item,folder)
