"""Render one already-scored CabinLake flight as a standalone SVG, without smoothing."""
import argparse
from bisect import bisect_left
from collections import defaultdict
import hashlib
import math
from pathlib import Path
import tarfile
from xml.sax.saxutils import escape

from . import flight_bundle as bundle


NS = 10**9
MAX_GAP = .4
SPEED, DWELL = .10, .50
TEAL, ORANGE, RED = "#087f79", "#b85b12", "#b53242"
INK, SUB, GRID, PAPER = "#172c36", "#526772", "#dfe7e8", "#f1f5f6"
FONT = "Microsoft YaHei UI,Microsoft YaHei,PingFang SC,Noto Sans CJK SC,Arial,sans-serif"
KIND = dict(straight="直线巡航", turn="折线转向", detour="障碍绕行", forest="林间穿行",
            unknown="未知区域", dynamic="动态改向", fault="故障响应", video="视觉引导飞行")
MODES = dict(E0="分段停车", E1="原生重规划", E2="平滑衔接")
EVENTS = dict(rolling_brake="制动", rolling_recovery="恢复", rolling_retarget="改向",
              rolling_inject="注入", rolling_stopped="停稳", rolling_stop_unverified="未证实停稳")
REASONS = dict(emergency_stop="紧急停车", stale_map="地图过期", stale_odom="里程计过期",
               planner_timeout="规划超时", planner_stall="规划器停滞", cancel="任务取消",
               unknown_trajectory="轨迹进入未知区", retarget="改向", cancelled="任务取消",
               missed_gate="未通过任务门", execution_failed="执行中断", outside_endpoint="未到终点",
               stale_map_or_session="地图或会话过期", planner_heartbeat_stale="规划心跳过期")


def require(value, reason):
    if not value:
        raise ValueError(reason)
    return value


def number(value):
    require(type(value) in (int, float) and math.isfinite(value), "invalid measurement")
    return value


def xyz(value):
    require(isinstance(value, (list,tuple)) and len(value) == 3, "expected xyz")
    return tuple(map(number, value))


def enu(ned):
    north,east,down = xyz(ned)
    return east,north,-down


def read(path):
    with bundle.opened(path) as stream:
        return stream.read()


def parse_lines(data):
    return [bundle.parse(line) for line in data.splitlines()]


def select(rows, predicate, reason):
    result = [row for row in rows if predicate(row)]
    require(len(result) == 1, reason)
    return result[0]


def record(source, run):
    if isinstance(source, dict):
        doc = source
    else:
        path = Path(source)
        doc = parse_lines(read(path)) if path.suffix == ".jsonl" else bundle.read_json(path)
    if isinstance(doc, dict):
        doc = doc.get("records", [doc])
    entries = [v.get("score", v) for v in doc if isinstance(v, dict)]
    return select(entries, lambda s:isinstance(s,dict) and s.get("run_id") == run, "need one bound score")


def light(root, run, pin):
    receipt, index = bundle.verify(root, review_only=True, receipt_sha=pin)
    row = select(index["rows"], lambda r:run is None or r["run_id"] == run, "select one --run-id")
    require(row["raw"], "no archived measurements for attempt")
    prefix = "attempts/%06d/" % row["number"]
    names = ("attempt.json", "route.json", "trajectory.jsonl", "events.key.jsonl")
    wanted = {prefix+k:k for k in names}
    wanted["scores.jsonl"] = "scores.jsonl"
    data = {}
    with tarfile.open(root/"review.tar.gz", "r|gz") as archive:
        for item in archive:
            if item.name in wanted:
                name = wanted[item.name]
                require(item.isreg() and name not in data, "duplicate or non-file review entry")
                with archive.extractfile(item) as file:
                    data[name] = file.read()
                require(bundle.measure(data[name]) == index["review"][item.name], "review changed")
    scores = parse_lines(data.pop("scores.jsonl"))
    chosen = select(scores, lambda r:r["number"] == row["number"], "missing bundled score")["score"]
    require(chosen and chosen["run_id"] == row["run_id"], "unscored attempt")
    data["events.jsonl"] = data.pop("events.key.jsonl")
    return data, chosen, dict(source="review", receipt_sha=bundle.digest(receipt),
                              externally_pinned=pin is not None, capture_code=row["capture_code"],
                              original_events_sha=row["raw"]["members"]["events.jsonl"]["sha256"])


def load(source, score=None, run_id=None, receipt_sha=None):
    """Verify identifiers and source hashes. The figure never rescales or replaces a score."""
    root = Path(source)
    bundle.safe(root, True)
    if bundle.exists(root/"review.tar.gz") or bundle.exists(root/"receipt.json"):
        data, result, meta = light(root, run_id, receipt_sha)
        if score is not None:
            require(bundle.digest(record(score,result["run_id"])) == bundle.digest(result),
                    "external score differs from verified archive")
    else:
        require(receipt_sha is None, "a receipt pin requires a review directory")
        data = {k:read(root/k) for k in ("attempt.json", "route.json", "trajectory.jsonl", "events.jsonl")}
        attempt = bundle.parse(data["attempt.json"])
        if score is None:
            score = root/("score_review.json" if bundle.exists(root/"score_review.json") else "score.json")
        result = record(score, attempt["run_id"])
        meta = dict(source="raw", original_events_sha=hashlib.sha256(data["events.jsonl"]).hexdigest())
    attempt, route = (bundle.parse(data[k]) for k in ("attempt.json", "route.json"))
    hashes = {k:hashlib.sha256(d).hexdigest() for k,d in data.items()}
    hashes["events.jsonl"] = meta["original_events_sha"]
    require(all(result["files"][k] == v for k,v in hashes.items()), "score/input SHA mismatch")
    require((not run_id or result["run_id"] == run_id) and result["route_sha"] == bundle.digest(route) and
            result["mode"] in MODES and route["kind"] in KIND and route["id"] == result["route_id"] and
            route["split"] == result["split"] and route["kind"] == result["kind"] and
            all(result[k] == attempt[k] for k in ("mode","route_id","run_id","split","manifest_sha")),
            "score identity mismatch")
    require(type(result["passed"]) is bool and
            (not result["passed"] or not result["errors"] and result["collision"] is False and
             (result["fault_response"] and result["fault_response"]["verified"] is True
              if route.get("fault") else result["completed"] is True and result["cruise_stops"] == 0)),
            "inconsistent score status")
    meta.update(score_sha=bundle.digest(result), inputs=hashes, run_id=result["run_id"],
                route_id=route["id"], kind=route["kind"], mode=result["mode"], split=result["split"],
                passed=result["passed"], completed=result["completed"], errors=result["errors"],
                collision=result["collision"], cruise_stops=result["cruise_stops"])
    return route, result, meta, parse_lines(data["events.jsonl"]), parse_lines(data["trajectory.jsonl"])


def close(a, b, key):
    """Only tolerate roundoff between Python and the independent vectorized scorer."""
    require(math.isclose(number(a), number(b), rel_tol=1e-7, abs_tol=1e-7), "score disagrees on "+key)


def analyse(route, score, meta, events, trace):
    by = defaultdict(list)
    for e in events:
        by[e["event"]].append(e)
    begin, = by["flight_begin"]
    end, = by["flight_end"]
    zero, finish = begin["sim_ns"], end["sim_ns"]
    require(type(zero) is type(finish) is int and zero < finish, "invalid time interval")
    seconds = lambda t:(t-zero)/NS
    duration = seconds(finish)
    stamps = [r["sim_ns"] for r in trace]
    require(len(stamps) >= 2 and all(type(t) is int for t in stamps) and
            all(q >= p for p,q in zip(stamps, stamps[1:])), "missing or reversed trajectory")
    require(score.get("raw_samples",len(stamps)) == len(stamps), "sample count changed")
    pts = [enu(r["ned"]) for r in trace]
    speeds = [math.hypot(*xyz(r["velocity_ned"])) for r in trace]
    times = list(map(seconds,stamps))
    # Preserve every recorded speed and position for plotting. Only derivatives
    # and scorer comparisons use the last row of a repeated simulator tick.
    unique = [i for i in range(len(stamps)) if i+1 == len(stamps) or stamps[i+1] != stamps[i]]
    active = [i for i in unique if zero <= stamps[i] <= finish]
    require(len(active) >= 2, "no measured flight interval")
    steps = [(i,j,(stamps[j]-stamps[i])/NS,math.dist(pts[i],pts[j])) for i,j in zip(active,active[1:])]
    derived = [((times[i]+times[j])/2, dp/dt, dt) for i,j,dt,dp in steps]
    peak_d = max(derived,key=lambda value:value[1])
    peak_i = max(active,key=lambda i:speeds[i])
    distance = sum(d for _,_,_,d in steps)
    metrics = score["metrics"]
    for key,value in (("flight_s",duration), ("path_m",distance)):
        if key in metrics:
            close(value, metrics[key], key)
    for key,value in (("speed_mps", speeds[peak_i]), ("position_speed_mps",peak_d[1])):
        if "max" in metrics.get(key,{}):
            close(value, metrics[key]["max"], key)
    original = [xyz(p) for p in begin["vertices"]]
    require(original, "no flight goal")
    if route["kind"] == "video":
        obs, = by["demo_observation"]
        require([xyz(obs["goal"])] == original and obs["s"] < begin["s"], "unbound video goal")
    else:
        require(original == [xyz(p) for p in route["vertices"]], "wrong flight goals")
    targets = ([xyz(p) for p in route["retarget_route"]] if route["kind"] == "dynamic" and
               by["rolling_retarget"] else original)
    require(targets, "empty retarget")
    if by["rolling_retarget"]:
        change, = by["rolling_retarget"]
        require([xyz(p) for p in change["route"]] == targets, "wrong retarget goals")
    # Use direct simulated stamps first. Legacy wall-journal events get the
    # next actual recorder time, never an invented interpolated position.
    origin = by["recorder_start"][0]["journal_mono_s"] if by["recorder_start"] else (
        begin["mono_ns"]/NS-begin["s"])
    wall = [(r["mono_ns"]+r["read_end_ns"])/(2*NS)-origin for r in trace]
    def mark(e):
        if type(e.get("sim_ns")) is int:
            ns,basis = e["sim_ns"],"sim"
        elif score.get("use_sim_time") and type(e.get("ros_ns")) is int:
            ns,basis = e["ros_ns"],"ros_sim"
        else:
            journal = e.get("sent_s",e["s"])
            i = bisect_left(wall, journal)
            require(i < len(wall) and 0 <= wall[i]-journal <= MAX_GAP, "event outside recorder")
            ns,basis = stamps[i],"following_record"
        i = bisect_left(stamps,ns)
        nearest = min([j for j in (i-1,i) if 0 <= j < len(stamps)], key=lambda j:abs(stamps[j]-ns))
        require(abs(stamps[nearest]-ns) <= MAX_GAP*NS, "event outside simulation")
        return dict(event=e["event"], time_s=seconds(ns), basis=basis, nearest_row=nearest,
                    reason=e.get("reason",e.get("kind")), trajectory=e.get("trajectory"))
    markers = [mark(e) for e in events if e["event"] in EVENTS]
    # An accepted spline can be superseded before dispatch. Count only the
    # first tracking RPC on each executed trajectory, just as in the score.
    first = {}
    for cmd in sorted(by["velocity_command"],key=lambda e:e["sent_s"]):
        if cmd["holding"] is False:
            first.setdefault((cmd["goal"],cmd["trajectory"]),cmd)
    if score.get("executed_splines") is not None:
        require(len(first) == score["executed_splines"], "dispatch count differs")
    if score["mode"] == "E0":
        switches = [mark(cmd) for cmd in first.values()]
        available = "executed_splines" in score
    else:
        switches = []
        available = "handover" in score
        for jump in score.get("handover",[]):
            cmd = first[jump["goal"], jump["trajectory"]]
            switches.append(dict(mark(cmd), moving=jump["moving"], previous=jump["previous"]))
    retarget = next((e["time_s"] for e in markers if e["event"] == "rolling_retarget"),None)
    distances = [math.dist(p, original[-1] if retarget is not None and t < retarget else targets[-1])
                 for t,p in zip(times,pts)]
    for key,i in (("at_end_error_m",active[-1]),("final_error_m",-1)):
        if key in metrics:
            close(distances[i], metrics[key], key)
    gates = []
    for i,target in enumerate(targets):
        gate = score.get("gates",[])[i] if i < len(score.get("gates",[])) else {}
        if gate:
            require(xyz(gate["point"]) == target, "gate does not match requested goal")
        hit = gate.get("sim_ns")
        gates.append(dict(point=target, radius_m=gate.get("gate_m", route["gate_m"]),
                          assessed=bool(gate), hit_s=seconds(hit) if hit is not None else None))
    stops = [dict(start_s=seconds(s["start_ns"]),end_s=seconds(s["end_ns"]), position=xyz(s["position"]))
             for s in score.get("stops",[]) if s["phase"] == "cruise" and s["qualifies"] is True]
    if meta["cruise_stops"] is not None:
        require(len(stops) == meta["cruise_stops"], "stop count disagrees")
    for s in stops:
        require(s["end_s"]-s["start_s"] >= DWELL-1e-9, "too short for a stop")
    meta.update(raw_samples=len(trace), flight_samples=len(active), repeated=len(trace)-len(unique),
                flight_s=duration, wall_s=metrics.get("wall_s",(end["mono_ns"]-begin["mono_ns"])/NS),
                path_m=distance, record_s=[times[0],times[-1]], requested_start=xyz(route["start_enu"]),
                start_enu=pts[active[0]], final_enu=pts[-1], original_targets=original, gates=gates,
                reference_ns=zero, retarget_s=retarget, switches=switches, events=markers, stops=stops,
                switch_count=len(switches) if available else None,
                stop_threshold_mps=SPEED, dwell_s=DWELL, moving_replans=score.get("moving_replans"),
                speed_peak_mps=speeds[peak_i], speed_peak_s=times[peak_i],
                position_peak_mps=peak_d[1], position_peak_s=peak_d[0], position_peak_dt_s=peak_d[2],
                final_error_m=distances[-1], at_end_error_m=distances[active[-1]],
                displacement_residual_m=metrics.get("displacement_residual_m",{}).get("max"),
                position_stops=metrics.get("position_cruise_stops"), settled_s=metrics.get("settled_s"),
                collisions_s=[t for t,r in zip(times,trace) if r["collision"] is True],
                gaps=[(t,v) for t,v in zip(times,times[1:]) if v-t > MAX_GAP])
    return meta, dict(times=times, points=pts, speeds=speeds, distances=distances, derived=derived)


def fmt(value, places=2):
    return "—" if value is None else ("%.*f" % (places,value))


def short(text, length=55):
    return text if len(text) <= length else text[:length-1]+"…"


def compact(x):
    return ("%0.1f"%x).replace(".0","") if abs(x) >= .05 else "0"


def step(width, count):
    scale = 10**math.floor(math.log10(width/count))
    return next(v*scale for v in (1,2,2.5,5,10) if v*scale >= width/count)


def ticks(lo, hi, inc):
    return [k*inc for k in range(math.ceil(lo/inc),math.floor(hi/inc+1e-10)+1)]


def envelope(points):
    """Original points only. Each pixel column keeps first, min, max and last, in time order."""
    start = 0
    while start < len(points):
        stop = start+1
        while stop < len(points) and int(points[stop][0]) == int(points[start][0]):
            stop += 1
        ids = range(start,stop)
        for index in sorted({start, stop-1, min(ids,key=lambda j:points[j][1]),
                             max(ids,key=lambda j:points[j][1])}):
            yield points[index]
        start = stop


class SVG:
    """Minimal vector primitives, no external fonts, scripts or raster resources."""
    def __init__(self, title):
        self.items = [
            '<svg xmlns="http://www.w3.org/2000/svg" width="1600" height="1132" '
            'viewBox="0 0 1600 1132" role="img" aria-labelledby="title desc">',
            '<title id="title">'+escape(title)+'</title>',
            '<desc id="desc">实测水平航迹、三维真值速度、位置差分速度、目标距离和执行事件。'
            '灰区是任务外采样，红带标出巡航停车。</desc>',
            '<g font-family="'+FONT+'">']
        self.rect(0,0,1600,1132,"#ffffff")

    def rect(self,x,y,w,h,fill,edge="none",r=0,stroke=1):
        self.items.append(f'<rect x="{x:.2f}" y="{y:.2f}" width="{w:.2f}" height="{h:.2f}" '
                          f'fill="{fill}" rx="{r}" stroke="{edge}" stroke-width="{stroke}"/>')

    def text(self,x,y,label,size=17,ink=INK,bold=False,align="start"):
        self.items.append(f'<text x="{x:.1f}" y="{y:.1f}" text-anchor="{align}" font-size="{size}" '
                          f'font-weight="{700 if bold else 400}" fill="{ink}">{escape(str(label))}</text>')

    def line(self,x,y,x2,y2,ink=GRID,width=1,dash=""):
        extra = f' stroke-dasharray="{dash}"' if dash else ""
        self.items.append(f'<line x1="{x:.1f}" x2="{x2:.1f}" y1="{y:.1f}" y2="{y2:.1f}" '
                          f'stroke="{ink}" stroke-width="{width}"{extra}/>')

    def dot(self,x,y,r,color,edge="none",width=1,dash=""):
        extra = f' stroke-dasharray="{dash}"' if dash else ""
        self.items.append(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="{r:.2f}" fill="{color}" '
                          f'stroke="{edge}" stroke-width="{width}"{extra}/>')

    def plot(self,points,color,width,reduce=True):
        if len(points) == 1:
            self.dot(*points[0],2,color)
        elif points:
            coords = " ".join(f"{compact(x)},{compact(y)}" for x,y in
                              (envelope(points) if reduce else points))
            self.items.append(f'<polyline points="{coords}" stroke="{color}" fill="none" '
                              f'stroke-width="{width}" stroke-linejoin="round" stroke-linecap="round"/>')

    def bytes(self):
        return ("\n".join(self.items)+"\n</g>\n</svg>\n").encode()


def header(page, m):
    page.line(64,46,103,46,TEAL,5)
    group = "演示飞行" if m["kind"] == "video" else "固定路线"
    page.text(117,52,"CabinLake   /   "+m["split"]+" 组   /   "+group,19,TEAL,True)
    page.text(64,108,KIND[m["kind"]]+"   ·   "+m["mode"]+" "+MODES[m["mode"]],38,INK,True)
    page.text(1536,52,short(m["route_id"]+"   /   "+m["run_id"],68),17,SUB,False,"end")
    status = "本次通过" if m["passed"] else "完成未达标" if m["completed"] else "本次未通过"
    if m["kind"] == "fault":
        status = "故障响应通过" if m["passed"] else "故障响应未通过"
    tint,ink = ("#e4f4f0",TEAL) if m["passed"] else ("#faeaed",RED)
    page.rect(1336,71,200,48,tint,r=8)
    page.dot(1360,95,5,ink)
    page.text(1449,103,status,21,ink,True,"middle")
    page.line(64,144,1536,144)
    page.line(64,251,1536,251)
    missed = m["gates"][-1]["hit_s"] is None
    facts = [("任务航程",fmt(m["path_m"]),"m",INK),
             ("仿真用时",fmt(m["flight_s"]),"s",INK),
             ("墙钟用时",fmt(m["wall_s"]),"s",INK),
             ("末帧目标偏差",fmt(m["final_error_m"],3),"m",RED if missed else INK),
             ("巡航停车",fmt(m["cruise_stops"],0),"次",RED if m["cruise_stops"] else INK),
             ("分段启动" if m["mode"] == "E0" else "轨迹交接",fmt(m["switch_count"],0),"次",TEAL)]
    for i,(label,value,unit,ink) in enumerate(facts):
        x = 65+i*251
        if i:
            page.line(x-27,168,x-27,226)
        page.text(x,179,label+"  /  "+unit,17,SUB)
        page.text(x,225,value,35,ink,True)


def course(page, m, data):
    """One affine scale for both horizontal axes, with north pointing up."""
    page.text(64,302,"水平航迹",24,INK,True)
    page.text(625,301,"相对任务起点  /  m",17,SUB,False,"end")
    ox,oy,_ = m["requested_start"]
    x0,y0,s = 113,348,512
    x1,y1 = x0+s,y0+s
    coords = data["points"]+m["original_targets"]+[g["point"] for g in m["gates"]]+[(ox,oy,0)]
    margin = max(g["radius_m"] for g in m["gates"])
    xrange = min(p[0]-ox for p in coords),max(p[0]-ox for p in coords)
    yrange = min(p[1]-oy for p in coords),max(p[1]-oy for p in coords)
    span = max(3.,xrange[1]-xrange[0]+2*margin,yrange[1]-yrange[0]+2*margin)*1.22
    scale = s/span
    xc,yc = sum(xrange)/2,sum(yrange)/2
    def position(point):
        return x0+s/2+(point[0]-ox-xc)*scale, y0+s/2-(point[1]-oy-yc)*scale
    m["map"] = dict(origin_enu=m["requested_start"], pixels_per_m=scale, north_up=True)
    page.rect(x0,y0,s,s,"#fbfcfc",GRID)
    delta = step(span,6)
    for east in ticks(xc-span/2,xc+span/2,delta):
        x = x0+s/2+(east-xc)*scale
        page.line(x,y0,x,y1,"#bfd0d1" if not east else GRID)
        page.text(x,y1+24,"%g"%east,15,SUB,False,"middle")
    for north in ticks(yc-span/2,yc+span/2,delta):
        y = y0+s/2-(north-yc)*scale
        page.line(x0,y,x1,y,"#bfd0d1" if not north else GRID)
        page.text(x0-12,y+5,"%g"%north,15,SUB,False,"end")
    page.text(x0,336,"北向",16,SUB)
    page.text(x1,y1+51,"东向",16,SUB,False,"end")
    page.text(x0,y1+51,f"原点  E {ox:.2f}   N {oy:.2f}  m",16,SUB)
    page.text(x1-26,y0+25,"N",17,INK,True,"middle")
    page.line(x1-26,y0+34,x1-26,y0+64,INK,2)
    page.plot([(x1-33,y0+46),(x1-26,y0+33),(x1-19,y0+46)],INK,2,False)
    if m["retarget_s"] is not None:
        x,y = position(m["original_targets"][-1])
        page.line(x-6,y-6,x+6,y+6,SUB,2)
        page.line(x-6,y+6,x+6,y-6,SUB,2)
        page.text(x,y-12,"原目标",15,SUB,False,"middle")
    for i,gate in enumerate(m["gates"],1):
        x,y = position(gate["point"])
        color = TEAL if gate["hit_s"] is not None else RED if gate["assessed"] else SUB
        page.dot(x,y,gate["radius_m"]*scale,"none",color,2,"5 3")
        if len(m["gates"]) > 1:
            page.text(x,y-gate["radius_m"]*scale-5,str(i),16,color,True,"middle")
    line = []
    for i,p in enumerate(data["points"]):
        if i and data["times"][i]-data["times"][i-1] > MAX_GAP:
            page.plot(line,TEAL,3,False)
            line = []
        xy = position(p)
        if not line or math.dist(line[-1],xy) > .1 or i == len(data["points"])-1:
            line.append(xy)
    page.plot(line,TEAL,3,False)
    for stop in m["stops"]:
        page.dot(*position(stop["position"]),5,RED,"white",1)
    page.dot(*position(m["start_enu"]),7,"white",TEAL,3)
    for mark in m["events"]:
        if mark["event"] not in ("rolling_brake","rolling_retarget"):
            continue
        x,y = position(data["points"][mark["nearest_row"]])
        color = RED if mark["event"] == "rolling_brake" else ORANGE
        page.dot(x,y,9,"none",color,2.5)
        label = "急停" if mark["reason"] == "emergency_stop" else EVENTS[mark["event"]]
        candidates = [(x+dx,y+dy) for dy in (-17,24) for dx in (30,-30)
                      if x0+19 < x+dx < x1-19 and y0+16 < y+dy < y1-4]
        if candidates:
            def overlaps(point):
                return sum(abs(a-point[0]) < 20 and abs(b-point[1]+6) < 12
                           for a,b in map(position,data["points"]))
            ax,ay = min(candidates,key=overlaps)
            page.text(ax,ay,label,16,color,True,"middle")
    x,y = position(m["final_enu"])
    page.rect(x-5,y-5,10,10,INK,"white",1,1)
    page.dot(76,949,6,"white",TEAL,2)
    page.text(91,955,"起点",16,SUB)
    page.rect(176,943,12,12,INK)
    page.text(197,955,"末帧",16,SUB)
    page.dot(294,949,8,"none",SUB,2,"4 2")
    page.text(313,955,"观测目标门" if m["kind"] == "video" else "目标门",16,SUB)
    page.dot(425,949,5,RED)
    page.text(441,955,"巡航停车",16,SUB)
    page.line(659,276,659,969)


def charts(page,m,data):
    start = min(0,m["record_s"][0])
    last = max(m["flight_s"],m["record_s"][1])
    left,right = 748,1536
    def tx(t):
        return left+(t-start)*(right-left)/(last-start)
    tt = ticks(start,last,step(last-start,9))
    alerts = [(e["time_s"],RED if e["event"] == "rolling_brake" else ORANGE)
              for e in m["events"] if e["event"] in ("rolling_brake","rolling_retarget","rolling_recovery")]
    alerts.extend((t,RED) for t in m["collisions_s"])
    def graph(top,bottom,series,color,dynamic=False,speed=False,isolated=()):
        peak = max(v for _,v in series)
        bound = max(peak*1.035,.30 if speed else .01)
        inc = step(bound,5 if speed else 4)
        upper = math.ceil(bound/inc)*inc
        def ty(v):
            return bottom-v*(bottom-top)/upper
        for a,b in [(start,0),(m["flight_s"],last)]:
            if b > a:
                page.rect(tx(a),top,tx(b)-tx(a),bottom-top,PAPER)
        for stop in m["stops"]:
            page.rect(tx(stop["start_s"]),top,tx(stop["end_s"])-tx(stop["start_s"]),
                      bottom-top,"#fbe5e8")
        for t in tt:
            page.line(tx(t),top,tx(t),bottom,GRID)
        for v in ticks(0,upper,inc):
            page.line(left,ty(v),right,ty(v),GRID)
            page.text(left-15,ty(v)+5,"%g"%v,15,SUB,False,"end")
        if speed:
            page.line(left,ty(SPEED),right,ty(SPEED),ORANGE,1.6,"7 4")
        for t in (0,m["flight_s"]):
            page.line(tx(t),top,tx(t),bottom,"#8c9da5",1.2,"5 4")
        for t,ink in alerts:
            if start <= t <= last:
                page.line(tx(t),top,tx(t),bottom,ink,1.8,"5 4")
        line,prior = [],None
        change = m["retarget_s"]
        for t,v in series:
            if prior is not None and (t-prior > MAX_GAP or t in isolated or prior in isolated or
                                      dynamic and change is not None and prior < change <= t):
                page.plot(line,color,2.5 if speed else 1.7)
                line = []
            line.append((tx(t),ty(v)))
            prior = t
        page.plot(line,color,2.5 if speed else 1.7)
        return ty
    page.text(695,302,"实测三维速度  /  m/s",23,INK,True)
    page.line(1005,295,1038,295,ORANGE,1.7,"7 4")
    page.text(1049,301,"低速线  "+fmt(SPEED),16,ORANGE)
    page.rect(1183,283,19,16,"#fbe5e8")
    page.text(1212,301,"巡航停车",16,RED)
    page.text(right,302,"任务峰值  "+fmt(m["speed_peak_mps"],3),18,TEAL,True,"end")
    speed_y = graph(333,512,list(zip(data["times"],data["speeds"])),TEAL,speed=True)
    page.dot(tx(m["speed_peak_s"]),speed_y(m["speed_peak_mps"]),4,TEAL,"white")
    page.text(695,564,"位置差分速度  /  m/s",23,INK,True)
    page.text(right,563,"峰值  "+fmt(m["position_peak_mps"],3)+"    ·    采样间隔  "+
              fmt(m["position_peak_dt_s"]*1000)+" ms",17,ORANGE,True,"end")
    derived = [(t,v) for t,v,dt in data["derived"]]
    dv_y = graph(591,706,derived,ORANGE,isolated={t for t,v,dt in data["derived"] if dt > MAX_GAP})
    page.dot(tx(m["position_peak_s"]),dv_y(m["position_peak_mps"]),4,ORANGE,"white")
    page.text(695,758,"三维目标距离  /  m",23,INK,True)
    gate = m["gates"][-1]
    page.text(right,757,"任务结束  "+fmt(m["at_end_error_m"],3)+"    ·    目标门半径  "+
              fmt(gate["radius_m"]),17,SUB,False,"end")
    dy = graph(786,897,list(zip(data["times"],data["distances"])),INK,dynamic=True)
    page.dot(tx(data["times"][-1]),dy(m["final_error_m"]),5,INK,"white")
    page.text(left-15,930,"分段" if m["mode"] == "E0" else "换轨",16,SUB,False,"end")
    page.line(left,924,right,924,"#c5d4d7",2)
    for e in m["switches"]:
        x = tx(e["time_s"])
        page.line(x,915,x,933,TEAL,3)
    for t,ink in alerts:
        if start <= t <= last:
            page.dot(tx(t),924,5,ink,"white")
    for t in tt:
        page.text(tx(t),956,"%g"%t,15,SUB,False,"middle")
    page.text(right,983,"仿真时间  /  s     ·     灰区为任务外采样",15,SUB,False,"end")


def note(page,m):
    page.line(64,1001,1536,1001)
    incidents = [e for e in m["events"] if e["event"] in (
        "rolling_brake","rolling_retarget","rolling_recovery","rolling_stopped","rolling_stop_unverified")]
    n = sum(g["hit_s"] is not None for g in m["gates"])
    reached = f'通过任务门  {n} / {len(m["gates"])}'
    color = TEAL if m["passed"] else RED
    if incidents:
        def label(e):
            title = ("急停" if e["reason"] == "emergency_stop" and e["event"] == "rolling_brake"
                     else EVENTS[e["event"]])
            return title+" "+fmt(e["time_s"])+" s"
        detail = "  ·  ".join(label(e) for e in incidents[:2])
        if len(incidents) > 2:
            detail += f"  等{len(incidents)}项"
    elif m["cruise_stops"]:
        detail = "停车共 "+fmt(sum(s["end_s"]-s["start_s"] for s in m["stops"]))+" s"
    elif m["errors"]:
        reason = m["errors"][0].split(":")[0]
        detail = REASONS.get(reason,short(reason,25))
    elif m["settled_s"] is not None:
        detail = "终点稳停  "+fmt(m["settled_s"])+" s"
    else:
        detail = "终点稳停时长缺失"
    if m["collision"] is True:
        detail = "发生碰撞  ·  "+detail
    elif m["collision"] is None:
        detail = "碰撞未核实  ·  "+detail
    page.text(64,1037,reached+"   ·   "+detail,18,color,True)
    conflict = any(k in m["errors"] for k in ("position_velocity_conflict", "contradictory_stop"))
    page.text(695,1037,"0.5 s 窗口最大位移残差  "+fmt(m["displacement_residual_m"],3)+
              " m     ·     差分低速段  "+fmt(m["position_stops"],0)+" 次"+
              ("    ·    位置与速度不一致" if conflict else ""),18,RED if conflict else INK,True)
    page.text(64,1071,f"巡航速度低于 {SPEED:.2f} m/s 并持续至少 {DWELL:.2f} s 记一次停车。",16,SUB)
    page.text(695,1071,"位置差分取任务内相邻时刻的位移除以时间差，单独标示纵轴。",16,SUB)
    if m["source"] == "review":
        source = ("轻包回执已核" if m["externally_pinned"] else "轻包内部校验")+"  ·  全量轨迹与稀疏事件"
        if m["capture_code"]:
            source += "  ·  采集不全 "+str(m["capture_code"])
    else:
        source = "原始轨迹与事件"
    source += "  ·  "+str(m["raw_samples"])+" 个样本"
    if m["gaps"]:
        source += "  ·  采样断档 "+str(len(m["gaps"]))+" 处"
    page.text(64,1106,source,15,SUB)
    page.text(1536,1106,"轨迹 SHA256  "+m["inputs"]["trajectory.jsonl"][:16]+
              "     ·     评分 SHA256  "+m["score_sha"][:16],15,SUB,False,"end")


def render(source, output, *, score=None, run_id=None, receipt_sha=None, summary=None):
    """Write new files only. Returns the optional JSON summary as a Python dictionary."""
    output = Path(output)
    summary = Path(summary) if summary is not None else None
    for path,suffix in ((output,".svg"),(summary,".json")):
        if path is not None:
            require(path.suffix.lower() == suffix and not bundle.exists(path), "unexpected or existing output")
            require(Path(source).resolve() not in path.resolve().parents, "write outside the flight archive")
    m,data = analyse(*load(source,score,run_id,receipt_sha))
    page = SVG("CabinLake  "+m["run_id"]+"  "+KIND[m["kind"]])
    header(page,m)
    course(page,m,data)
    charts(page,m,data)
    note(page,m)
    image = page.bytes()
    m.update(svg_sha=hashlib.sha256(image).hexdigest(), svg_bytes=len(image))
    for path,content in ((output,image),(summary,bundle.canonical(m))):
        if path is not None:
            path.parent.mkdir(parents=True, exist_ok=True)
            with path.open("xb") as file:
                file.write(content)
    return m


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("source",type=Path)
    p.add_argument("output",type=Path)
    p.add_argument("--score",type=Path)
    p.add_argument("--run-id")
    p.add_argument("--receipt-sha")
    p.add_argument("--json",dest="summary",type=Path)
    m = render(**vars(p.parse_args(argv)))
    print(bundle.canonical({k:m[k] for k in ("run_id","passed","source","svg_bytes","svg_sha")}).decode())


if __name__ == "__main__":
    main()
