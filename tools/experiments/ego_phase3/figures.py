"""Local SVG figures. Target rings and true trajectories are post-flight overlays only."""
import math
from html import escape
from collections import defaultdict
import xml.etree.ElementTree as ET

from .measures import ORDER

NAMES={0:"人物",1:"人物",2:"船",17:"纸箱",18:"遮阳篷",19:"遮阳篷",22:"陈列瓶架",24:"垃圾桶",
       25:"蛋篮",32:"水果箱",34:"酒馆招牌",37:"海报柱",44:"造船厂招牌",46:"防水布",47:"网球网"}
ARMS={"P1":"原 P1","P3":"原 P3","F1":"P1 修复版","F3":"P3 修复版",
      "L1":"P1 修复版 + 雷达","L3":"P3 修复版 + 雷达"}
COLORS={"P1":"#67788b","P3":"#67788b","F1":"#2665ac","F3":"#2665ac","L1":"#007868","L3":"#007868"}
INK,SLATE,PAPER,TEAL,RUST,RED="#132d3d","#4b6274","#f3f6f9","#007567","#ad560c","#b33338"
DETAIL={"unknown_trajectory":"轨迹经过未知区域","planner_timeout":"规划超时",
        "invalid_or_occupied_goal":"终点无效或被占用","occupied_trajectory":"轨迹被占用",
        "spline_outside_limits":"样条超限","stale_map_or_session":"地图或会话过期",
        "goal_too_close":"局部目标过近","no_progress":"推进不足","no_site":"无可用选点",
        "tracking_divergence":"跟踪偏差过大","tracking_timeout":"跟踪超时",
        "unstable_hold":"悬停不稳","handover_jump":"交接偏差","empty_route":"无可执行航段",
        "schema_failure":"回复无效","collision":"碰撞","outside_20m":"区外停止",
        "stop":"成功","repeat_limit":"重复访问上限","distance_limit":"距离上限",
        "decision_timeout":"决策超时","wall_limit":"时间上限","survey_limit":"观察上限",
        "time_limit":"时间上限","observation_limit":"观察上限","call_limit":"调用上限",
        "over_budget_stop":"停止时超限","map_not_ready":"地图未就绪","planner_exhausted":"规划失败",
        "unstable_hover":"悬停不稳","emergency_stop":"紧急制动","outside_local_horizon":"超出局部范围",
        "expired_or_retired_spline":"样条过期","unsettled":"未停稳","lost_pose":"位姿丢失"}


def label(r):
    return "成功" if r["sr"] else DETAIL.get(r["detail"],r["detail"])


def txt(x,y,text,size=16,color=INK,bold=400,anchor="start"):
    return (f'<text x="{x:.1f}" y="{y:.1f}" fill="{color}" font-size="{size}" font-weight="{bold}" '
            f'text-anchor="{anchor}">{escape(str(text))}</text>')


def rect(x,y,w,h,color,rad=0):
    return f'<rect x="{x:.1f}" y="{y:.1f}" width="{w:.1f}" height="{h:.1f}" rx="{rad}" fill="{color}"/>'


def line(x,y,xx,yy,color,w=1,dash=""):
    return (f'<line x1="{x:.1f}" y1="{y:.1f}" x2="{xx:.1f}" y2="{yy:.1f}" '
            f'stroke="{color}" stroke-width="{w}" '+(f'stroke-dasharray="{dash}"' if dash else "")+'/>')


def circle(x,y,r,fill,stroke="none",w=1):
    return (f'<circle cx="{x:.2f}" cy="{y:.2f}" r="{r:.2f}" fill="{fill}" '
            f'stroke="{stroke}" stroke-width="{w}"/>')


def track(data,fn,color,offset=1):
    path=" ".join("%.2f,%.2f"%fn(p[offset],p[offset+1]) for p in data)
    stroke='stroke-width="2.9"' if offset==1 else 'stroke-width="1.8" stroke-dasharray="5 4"'
    return (f'<polyline points="{path}" fill="none" stroke="{color}" {stroke} '
            'stroke-linecap="round" stroke-linejoin="round"/>')


def doc(title,w,h,objects,path):
    result=(f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" viewBox="0 0 {w} {h}" '
            f'role="img"><title>{escape(title)}</title><style>text{{font-family:"Microsoft YaHei",'
            '"Noto Sans CJK SC",sans-serif;font-variant-numeric:tabular-nums}</style>'+
            rect(0,0,w,h,"#ffffff")+"".join(objects)+"</svg>")
    ET.fromstring(result)
    path.write_text(result,encoding="utf8")


def comparison(packet,path):
    W,H=1280,724
    o=[txt(52,45,"CABINLAKE    /    第三阶段     ·     15 题配对复验",16,TEAL,650),
       txt(52,93,"任务表现与规划结果",34,INK,700),
       txt(52,130,"每行 15 回合。灰色为第一阶段同题记录。蓝色为修复版，绿色为修复版加雷达。",18,SLATE)]
    for x,s in ((56,"组别"),(345,"成功数 ↑"),(626,"进入 20 m ↑"),(810,"规划中止 ↓"),(997,"未知拒绝率 ↓"),(1180,"碰撞 ↓")):
        o.append(txt(x,185,s,16,SLATE,600))
    for j,k in enumerate(ORDER):
        g=packet["groups"][k]
        y=206+65*j+19*(j//3)
        c=COLORS[k]
        o.extend([rect(44,y,1190,59,PAPER,6),rect(44,y,5,59,c,2),txt(60,y+36,k,18,c,700),
                  txt(112,y+36,ARMS[k],17,INK,550)])
        for i in range(15):
            o.append(rect(346+i*13,y+20,10,19,c if i<g["success"] else "#d5e0e9",2))
        o.extend([txt(558,y+37,str(g["success"]),19,c,700),txt(686,y+37,g["entered"],19,INK,650,"middle"),
                  txt(865,y+37,g["planner_end"],19,INK,650,"middle"),
                  txt(1050,y+37,f'{g["unknown_rate"]:.1%}' if g["unknown_rate"] is not None else "—",18,INK,600,"middle"),
                  txt(1202,y+37,g["collisions"],19,RED if g["collisions"] else INK,650,"middle")])
    o.extend([txt(52,662,"未知拒绝率按规划请求计算，分母包含补看后的重试。同一回合可被拒绝多次。其余列按回合计数。",16,SLATE),
              txt(52,693,"题目按旧版故障筛选，结果只适用于这 15 题。进入 20 米后仍须在范围内主动停止且无碰撞、未超出预算。",16,SLATE)])
    doc("四个新组与两个旧组的同题对照",W,H,o,path)


def episode(packet,ep,path):
    rows={r["arm"]:r for r in packet["rows"] if r["episode"]==ep}
    subject=packet["subjects"][str(ep)]
    targets=subject["target"]
    tracks=packet["tracks"]
    views=defaultdict(list)
    rejects=defaultdict(list)
    points=[]
    for p in targets:
        points.extend([(p[0]-20,p[1]-20),(p[0]+20,p[1]+20)])
    for r in rows.values():
        for p in tracks[r["job_id"]]:
            points.extend((p[1:3],p[4:6]))
    for r in packet["steps"]:
        if r["episode"]==ep:
            views[r["arm"]].append(r["telemetry"])
    for e in packet["rejected"]:
        if e["episode"]==ep:
            rejects[e["arm"]].append(e)
    W,H=1440,1100
    name="#%02d   %s  ·  %s"%(ep,NAMES[ep],subject["name"])
    o=[txt(44,40,"UAV-ON    /    CABINLAKE     ·     同题轨迹",16,TEAL,700),
       txt(44,89,name,32,INK,700),
       txt(1395,47,"参考路径  %g m"%subject["distance"],17,SLATE,550,"end"),
       txt(1395,86,"上方为北，右方为东。六图等比例。",16,SLATE,450,"end")]
    xs,ys=zip(*points)
    cx,cy=(min(xs)+max(xs))/2,(min(ys)+max(ys))/2
    scale=min(384/max(1,max(xs)-min(xs)),274/max(1,max(ys)-min(ys)))
    for j,k in enumerate(ORDER):
        r=rows[k]
        x,y=44+455*(j%3),120+434*(j//3)
        c=COLORS[k]
        pts=tracks[r["job_id"]]
        def place(a,b):
            return x+219+(a-cx)*scale,y+197-(b-cy)*scale
        o.extend([rect(x,y,438,416,PAPER,11),txt(x+18,y+32,k+"   "+ARMS[k],18,c,700),
                  txt(x+420,y+32,label(r),16,TEAL if r["sr"] else RED if r["collision"] else RUST,650,"end"),
                  rect(x+14,y+50,410,294,"#fff",5)])
        step=20 if scale<3.2 else 10
        for u in range(math.ceil((cx-200/scale)/step),math.floor((cx+200/scale)/step)+1):
            a=place(u*step,cy)[0]
            o.append(line(a,y+50,a,y+344,"#e7eef3"))
        for u in range(math.ceil((cy-145/scale)/step),math.floor((cy+145/scale)/step)+1):
            b=place(cx,u*step)[1]
            o.append(line(x+14,b,x+424,b,"#e7eef3"))
        for goal in targets:
            a,b=place(*goal[:2])
            o.extend([circle(a,b,20*scale,"#b5e4d850","#6bbb9d",1.4),
                      circle(a,b,5,"#fff",TEAL,2.1),circle(a,b,2.2,TEAL)])
        o.extend([track(pts,place,"#b86828",4),track(pts,place,c)])
        for v in views[k]:
            o.append(circle(*place(*v[:2]),2.8,"white",c,1.6))
        for v in rejects[k]:
            a,b=place(*v["observer_enu"][:2])
            col="#bc3b4e" if v["reason"]=="unknown_trajectory" else "#643b91"
            o.extend([line(a-4,b-4,a+4,b+4,col,2),line(a-4,b+4,a+4,b-4,col,2)])
        a,b=place(*pts[0][1:3])
        o.append(rect(a-4,b-4,8,8,INK,1))
        o.append(circle(*place(*pts[-1][1:3]),5,"#0a8864" if r["sr"] else "#bd353c","white",1.3))
        o.append(txt(x+18,y+370,
                     f'路径 {r["path_m"]:.1f} m     最近 {r["closest_m"]:.1f} m     终距 {r["dts"]:.1f} m',15,INK,550))
        o.append(txt(x+18,y+398,f'规划通过 {r["accepted"]}/{r["plans"]}     未知拒绝 {r["unknown_plans"]} 次',14,SLATE))
        o.extend([line(x+345,y+387,x+345+10*scale,y+387,INK,2.5),txt(x+345,y+406,"10 m",12,INK)])
    o.extend([txt(44,1015,"实线为仿真实测轨迹，橙色虚线为机载估计。深色方点表示起点，空心点为主观察，实心点为终点。",17,SLATE),
              txt(44,1046,"红叉标注未知空间拒绝，紫叉标注其他规划拒绝，位置为请求时的无人机近似位置。重叠标记请结合计数阅读。",17,SLATE),
              txt(44,1077,"绿色圆环为离线标注的目标与 20 米水平参考范围。评分使用三维距离，目标坐标没有传给导航算法。",17,SLATE)])
    doc(name,W,H,o,path)
