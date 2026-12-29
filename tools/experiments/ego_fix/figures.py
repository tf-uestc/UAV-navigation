"""Print-friendly SVGs generated only from the published numerical series."""
from html import escape
import math

INK, GREY, GRID = "#182e39", "#485e67", "#dbe4e5"
OLD, NEW, REF = "#b64f1a", "#007361", "#395fae"


class Canvas:
    def __init__(self, title, caption):
        self.parts = ['<svg xmlns="http://www.w3.org/2000/svg" width="1200" height="720" viewBox="0 0 1200 720" role="img">',
                      "<title>"+escape(title)+"</title><desc>"+escape(caption)+"</desc>",
                      '<rect width="1200" height="720" fill="white"/>',
                      '<g font-family="Segoe UI,Microsoft YaHei,Noto Sans CJK SC,sans-serif">']
        self.label(54,54,title,32,bold=True)
        self.label(54,92,caption,19,GREY)

    def label(self,x,y,s,size=17,color=INK,anchor="start",bold=False):
        self.parts.append(f'<text x="{x:.2f}" y="{y:.2f}" font-size="{size}" fill="{color}" '
                          f'text-anchor="{anchor}" font-weight="{650 if bold else 400}">{escape(str(s))}</text>')

    def line(self,pts,color,width=2,dash=""):
        xy = " ".join(f"{x:.2f},{y:.2f}" for x,y in pts)
        self.parts.append(f'<polyline points="{xy}" stroke="{color}" stroke-width="{width}" '
                          f'stroke-dasharray="{dash or "none"}" fill="none" stroke-linejoin="round"/>')

    def dot(self,x,y,color,r=4.3):
        self.parts.append(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="{r}" fill="{color}"/>')

    def legend(self, entries):
        for x,color,dash,label in entries:
            self.line([(x,133),(x+48,133)], color,3.8,dash)
            self.label(x+58,139,label,18,color)

    def save(self,path):
        path.write_bytes(("\n".join(self.parts)+"\n</g>\n</svg>\n").encode("utf8"))


class Grid:
    def __init__(self,fig,rect,limits,xticks,yticks,xf=str,yf=str):
        self.f = fig
        left,top,right,bottom = rect
        u,v,a,b = limits
        self.x = lambda z:left+(right-left)*(z-u)/(v-u)
        self.y = lambda z:bottom-(bottom-top)*(z-a)/(b-a)
        for t in xticks:
            fig.line([(self.x(t),top),(self.x(t),bottom)],GRID,1.)
            fig.label(self.x(t),bottom+26,xf(t),16,GREY,"middle")
        for t in yticks:
            fig.line([(left,self.y(t)),(right,self.y(t))],GRID,1.)
            fig.label(left-13,self.y(t)+6,yf(t),16,GREY,"end")
        fig.line([(left,top),(left,bottom),(right,bottom)],GREY,1.2)

    def draw(self,rows,color,width=3.,dash=""):
        self.f.line([(self.x(x),self.y(y)) for x,y in rows],color,width,dash)

    def scatter(self,points,color,r=4.):
        for x,y in points:
            self.f.dot(self.x(x),self.y(y),color,r)


def acceleration(d):
    old,new = d["series"]["curve_pair"]
    fig = Canvas("短段轨迹的加速度与采样误差",
                 "EGO 受控对照  /  请求距离 28.019 cm，轴向初速度 +0.05 m/s，两版加速度上限均为 1.20 m/s²")
    fig.legend([(54,OLD,"","原版曲线"),(274,NEW,"","修复版曲线"),(516,REF,"8 5","加速度上限")])
    fig.dot(773,133,INK,5.)
    fig.label(790,139,"原版每 50 ms 的检查值",18)
    fig.label(54,194,"A    全段加速度（m/s²）",21,bold=True)
    fig.label(725,194,"B    原版制动段放大（m/s²）",21,bold=True)
    a=Grid(fig,(112,227,650,547),(0,1.6,0,1.4),[0,.4,.8,1.2,1.6],[0,.4,.8,1.2])
    b=Grid(fig,(785,227,1143,547),(.87,.985,.96,1.32),[.88,.90,.92,.94,.96,.98],[1.,1.1,1.2,1.3],
           xf=lambda t:f"{t:.2f}",yf=lambda t:f"{t:.1f}")
    a.draw([(0,1.2),(1.6,1.2)],REF,2.4,"8 5")
    a.draw(old["line"],OLD,3.5)
    a.draw(new["line"],NEW,3.5)
    a.scatter(old["sampled"],INK,3.6)
    b.draw([(.87,1.2),(.985,1.2)],REF,2.4,"8 5")
    b.draw([(t,v) for t,v in old["line"] if .87<=t<=.985],OLD,3.6)
    b.scatter([(t,v) for t,v in old["sampled"] if .87<=t<=.985],INK,5.)
    p=max(old["line"],key=lambda r:r[1])
    b.scatter([p],OLD,5.)
    fig.label(b.x(p[0]),b.y(p[1])-18,f'{p[1]:.3f}',19,OLD,"middle",True)
    for x in (381,964):
        fig.label(x,609,"时间（s）",17,GREY,"middle")
    for t,value in old["sampled"]:
        if .87<=t<=.985:
            fig.label(b.x(t)-(26 if t>.94 else 0),b.y(value)+33,f"{value:.3f}",17,INK,"middle")
    fig.label(54,661,"原版全段采样最大值为 1.199 m/s²，检查放行。按样条结点复算，0.942 s 附近的峰值超过上限。",19)
    fig.label(54,693,"修复版为加速和制动分配更长的初始时间，优化后峰值为 0.554 m/s²。测试停在跟踪命令发出前。",18,GREY)
    return fig


def registration(d):
    history,rows=d["history"],d["series"]["track"]
    job=history["example"]["job"]
    fig=Canvas("同一历史航迹的两种坐标映射",
               f"{job}  /  按原映射水平位置误差接近中位数选例。沿用同一条里程计轨迹和原规定起点，未重新飞行。")
    fig.legend([(54,REF,"2 5","模拟器实测"),(300,OLD,"10 6","原映射"),(500,NEW,"","仅平移")])
    fig.label(54,184,"A    北向位移（m）",19,bold=True)
    # 20 px per metre on both axes.
    a=Grid(fig,(112,203,1112,403),(-43,7,-1,9),[-40,-30,-20,-10,0],[0,4,8])
    for k,clr,dash,width in [(1,REF,"3 5",6.5),(3,OLD,"10 6",3.2),(5,NEW,"",2.6)]:
        trace=[r[k:k+2] for r in rows]
        a.draw(trace,clr,width,dash)
        a.scatter([trace[-1]],clr,4.8)
    fig.label(1120,429,"东向位移（m）",16,GREY,"end")
    fig.label(54,476,"B    相对模拟器的水平位置误差（m）",19,bold=True)
    b=Grid(fig,(112,493,1112,616),(0,280,0,6),[0,60,120,180,240],[0,2,4,6])
    for k,clr,dash in [(3,OLD,"10 6"),(5,NEW,"")]:
        error=[(r[0],math.dist(r[1:3],r[k:k+2])) for r in rows]
        b.draw(error,clr,3.,dash)
        t,v=error[-1]
        b.scatter([(t,v)],clr,4.4)
        fig.label(b.x(t)+9,b.y(v)+(5 if k==3 else -6),f"{v:.2f}",16,clr)
    fig.label(1018,642,"时间（s）",16,GREY)
    fig.label(54,692,"最大水平位移至少 5 m 的 130 回合中，每回合位置均方根误差的中位数由 2.805 m 降至 0.083 m。",18)
    return fig


def render(d,target):
    target.mkdir(exist_ok=True)
    acceleration(d).save(target/"acceleration.svg")
    registration(d).save(target/"registration.svg")
