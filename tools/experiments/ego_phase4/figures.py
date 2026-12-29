"""Plot observed physical tracks in a common ENU frame, separate from sensor estimates."""
import math
from xml.sax.saxutils import escape

from .compare import ARMS

INK, SUB, LINE = "#112f40", "#536d7b", "#d5e2e7"
PALETTE = ("#006d69", "#a54b19", "#4568a6", "#885a94")
NAME = {"F3":"P3 修复版", "L1":"P1 修复加雷达", "P3":"原 P3", "P1":"原 P1"}
REASONS = {
    "stop":"成功停止", "no_site":"无有效选点", "outside_20m":"停在评分区外",
    "unknown_trajectory":"轨迹经过未知区", "planner_timeout":"规划超时",
    "spline_outside_limits":"轨迹超出约束", "invalid_or_occupied_goal":"航点无效或被占用",
    "distance_limit":"飞行里程耗尽", "schema_failure":"模型回复无效", "collision":"碰撞",
    "tracking_divergence":"轨迹跟踪偏离", "occupied_trajectory":"轨迹占用",
    "wall_limit":"飞行时间耗尽", "call_limit":"调用次数耗尽", "survey_limit":"观察次数耗尽",
    "observation_limit":"观察次数耗尽", "over_budget_stop":"超限后停止", "repeat_limit":"重复访问超限",
    "decision_timeout":"决策超时", "stale_map_or_session":"地图或会话过期", "time_limit":"时间用尽",
    "unsettled":"未稳定抵达", "planner_exhausted":"规划未通过"}


def reason(r):
    return "成功" if r["sr"] else REASONS.get(r["detail"], r["detail"])


def text(x, y, msg, size=16, color=INK, bold=400, align="start"):
    return (f'<text x="{x:.1f}" y="{y:.1f}" font-size="{size}" fill="{color}" '
            f'font-weight="{bold}" text-anchor="{align}">{escape(str(msg))}</text>')


def rect(x, y, w, h, col, radius=0):
    return f'<rect x="{x:.1f}" y="{y:.1f}" width="{w:.1f}" height="{h:.1f}" fill="{col}" rx="{radius}"/>'


def dot(x, y, r, col, edge="white"):
    return f'<circle cx="{x:.1f}" cy="{y:.1f}" r="{r:.1f}" fill="{col}" stroke="{edge}" stroke-width="1.5"/>'


def line(coords, col, w=1.5, dash=""):
    pts = " ".join("%.2f,%.2f" % pair for pair in coords)
    extra = f' stroke-dasharray="{dash}"' if dash else ""
    return (f'<polyline points="{pts}" fill="none" stroke="{col}" stroke-width="{w}" '
            f'stroke-linecap="round" stroke-linejoin="round"{extra}/>')


def svg(path, pieces, w, h, title):
    head = (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w} {h}" role="img" '
            f'font-family="Segoe UI, Microsoft YaHei, sans-serif"><title>{escape(title)}</title>')
    path.write_bytes((head+rect(0, 0, w, h, "#ffffff", 10)+"".join(pieces)+"</svg>").encode("utf8"))


def chart(data, path):
    g = data["groups"]
    parts = [text(30, 36, "CabinLake  /  同题成功数与路径效率", 22, bold=700),
             text(30, 65, "深色条为成功率，圆点为 SPL，统一使用 0–100% 刻度。旧 15 题按规划困难筛选。", 15, SUB)]
    for j, (key, title) in enumerate((("new36", "剩余 36 题"), ("old15", "旧 15 题"), ("mixed51", "合计 51 题"))):
        x = 30+354*j
        parts.append(text(x, 107, title, 19, bold=700))
        for i, arm in enumerate(ARMS):
            r = g[key][arm]
            y, col = 146+i*86, PALETTE[i]
            parts.extend((text(x,y,NAME[arm],16,col,650),
                          text(x+319,y,f'{r["success"]}/{r["n"]} · SPL {r["spl"]:.1%}',14,INK,500,"end"),
                          rect(x,y+13,318,14,"#eaf0f3",4),rect(x,y+13,318*r["sr"],14,col,4),
                          dot(x+318*r["spl"],y+20,5.4,"#fff",col),
                          text(x,y+49,f'成功率 {r["sr"]:.1%}　碰撞 {r["collisions"]} 次',14,SUB)))
    parts.append(text(30,498,"修复版合计覆盖了两个版本。原 P3、原 P1 均来自第一阶段。",15,SUB))
    svg(path,parts,1100,524,"相同题集上四个配置的成功率和 SPL")


def plot(data, episode, folder):
    runs = {r["arm"]: r for r in data["rows"] if r["episode"] == episode}
    target, = data["subjects"][str(episode)]["target"]
    title = "任务 %02d　%s" % (episode,runs["F3"]["name"])
    pieces = [text(28,35,title,23,INK,700),text(28,61,
              "每幅图使用相同的俯视比例。方形为起点，实心圆为终点，十字和圆圈标出真实目标与 20 米水平投影。",15,SUB)]
    paths = {arm:data["tracks"][r["job_id"]] for arm,r in runs.items()}
    allpos = [p for path in paths.values() for p in path]
    coords = []
    for j in (0,1):
        lo = min(target[j]-20,min(p[j+1] for p in allpos))
        hi = max(target[j]+20,max(p[j+1] for p in allpos))
        coords.append(((lo+hi)/2,hi-lo))
    scale = min(440/coords[0][1],246/coords[1][1])
    # Columns keep the same strategy. The lower row contains the historical control.
    for n, arm in enumerate(ARMS):
        x = 26+n%2*532
        y = 84+n//2*385
        row = runs[arm]
        col = PALETTE[n]
        def project(u,v):
            return x+254+(u-coords[0][0])*scale,y+169-(v-coords[1][0])*scale
        xy = [project(p[1],p[2]) for p in paths[arm]]
        ox,oy = project(*target[:2])
        pieces.extend((text(x,y+16,NAME[arm],18,col,700),
                       text(x+507,y+16,reason(row),16,INK,600,"end"),
                       rect(x,y+29,508,280,"#f4f8fa",7),
                       dot(ox,oy,20*scale,"#e6ecf6","#7e91af")))
        for c in (0,1):
            for k in range(-int((254 if c==0 else 139)/scale/10),int((254 if c==0 else 139)/scale/10)+1):
                u = k*10*scale
                line_xy = [(x+254+u,y+29),(x+254+u,y+309)] if c==0 else [(x,y+169+u),(x+508,y+169+u)]
                pieces.append(line(line_xy,"#dbe4e9",.7))
        pieces.extend((line([(ox-6,oy),(ox+6,oy)],INK,2),line([(ox,oy-6),(ox,oy+6)],INK,2),
                       line(xy,col,3),rect(xy[0][0]-4,xy[0][1]-4,8,8,col),dot(*xy[-1],5.7,col),
                       text(x+15,y+50,"北 ↑",13,SUB),line([(x+16,y+293),(x+16+10*scale,y+293)],SUB,2.1),
                       text(x+24+10*scale,y+298,"10 m",13,SUB),
                       text(x,y+335,f'最近 {row["closest_m"]:.1f} m　终点 {row["dts"]:.1f} m　航程 {row["path_m"]:.1f} m　SPL {row["spl"]:.1%}',15),
                       text(x,y+358,f'模型调用 {row["vlm_calls"]} 次　规划请求 {row["plans"]} 次　未知区拒绝 {row["unknown_plans"]} 次',14,SUB)))
    pieces.append(text(26,866,"绘图使用事后对齐的真实三维轨迹。评测采用三维距离，水平投影进入圆内不一定通过距离判定。",14,SUB))
    svg(folder/("case-%02d.svg" % episode),pieces,1094,890,title)
