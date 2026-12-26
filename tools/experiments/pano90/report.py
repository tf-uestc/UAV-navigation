"""Write the offline report from verified tables. No network, no model calls."""
import argparse
from html import escape
import json
from pathlib import Path

from audit import read, records, require, instruction

HERE=Path(__file__).resolve().parent

LABEL={"both":"两组都成功","neither":"两组都失败","A_only":"仅 A 成功","D_only":"仅 D 成功"}
END={"success":"成功","collision":"碰撞","wrong_stop":"误停","step_limit":"动作耗尽",
     "schema_failure":"回复校验失败","no_site":"无有效移动","call_limit":"调用耗尽"}


def num(x,fmt=".2f"):
    return format(float(x),fmt) if x not in ("",None) else "—"


def pct(x):
    return num(x,".1%")


def duration(seconds):
    t=round(seconds)
    return f"{t//3600} 小时 {(t%3600)//60} 分 {t%60} 秒"


class Report:
    def __init__(self,title):
        self.html=[]
        self.md=["# "+title]
        self.nav=[]

    def section(self,title):
        index="s"+str(len(self.nav)+1)
        self.nav.append(f'<a href="#{index}">{escape(title)}</a>')
        self.html.append(f'<h2 id="{index}">{escape(title)}</h2>')
        self.md.append("## "+title)

    def paragraph(self,txt):
        self.md.append(txt)
        self.html.append("<p>"+escape(txt)+"</p>")

    def image(self,name,label,folder="figures"):
        base="../"+folder+"/"+name
        self.md.append(f"![{label}]({base}.png)")
        self.html.append(f'<figure><a href="{base}.png"><img loading="lazy" src="{base}.png" alt="{escape(label)}"></a>'
                         f'<figcaption>{escape(label)} · <a href="{base}.svg">矢量图</a></figcaption></figure>')

    def table(self,headers,rows):
        rows=[list(map(str,r)) for r in rows]
        def tr(vals,tag):
            return "<tr>"+"".join(f"<{tag}>{escape(col)}</{tag}>" for col in vals)+"</tr>"
        self.html.append('<div class="scroll"><table><thead>'+tr(headers,"th")+"</thead><tbody>"+
                         "".join(tr(r,"td") for r in rows)+"</tbody></table></div>")
        self.md.append("\n".join("| "+" | ".join(r)+" |" for r in [headers,["---"]*len(headers)]+rows))


def comparison(report,groups):
    report.table(["组别","成功","SR","95% 区间","OSR","SPL","DTS / m","秒 / 轮","调用 / 轮"],
                 [[g["group"],g["success"]+"/"+g["n"],pct(g["sr"]),pct(g["low"])+" 至 "+pct(g["high"]),
                   pct(g["osr"]),pct(g["spl"]),num(g["dts"]),num(g["elapsed_s"],".1f"),num(g["vlm_calls"])]
                  for g in groups])


def summarize(report,metrics,root,output,notes):
    p=report.paragraph
    summary=records(metrics/"summary.csv")
    overall=[g for g in summary if g["cohort"]=="all"]
    outside=[g for g in summary if g["cohort"]=="outside"]
    pairs=records(metrics/"paired-all.csv")
    tests=read(metrics/"paired.json")["all"]
    delta=tests["D_minus_A"]
    findings=read(metrics/"diagnostics.json")
    schedule=read(metrics/"scheduler.json")
    audit=read(metrics/"audit.json")
    sel=tests["pairs"]
    report.section("总体成绩")
    p(notes["lead"])
    comparison(report,overall)
    p(f"CabinLake 单场景，{len(pairs)} 对任务。每个编号的起点、指令、模型和预算相同。A 固定核验问题。D 额外使用独立新观测、历史判断和模型生成的下一轮问题。两组都执行 90° 补拍。")
    report.image("03-outcomes","每个任务权重相同。OSR 使用官方脚本的碰撞和末帧规则")
    report.section("逐任务配对")
    for_html='<div id="explorer"></div>'
    report.html.append(for_html)
    report.table(list(LABEL.values())+["双侧精确检验 p"],[[sel[k] for k in LABEL]+[num(tests["exact_p"],".4f")]])
    report.image("04-tasks","同一列对应相同任务，数字为终距")
    p("SR 采用 Wilson 95% 区间。配对成功率差用双侧精确 McNemar 检验，只有两组结果不同的任务提供检验信息。以任务为单位同步重采样 A 和 D，种子 42，20,000 次，列出均值差的百分位区间。下表正值表示 D 较高。")
    fields=[("sr","SR / 百分点",100),("osr","OSR / 百分点",100),("spl","SPL / 百分点",100),
            ("dts","DTS / m",1),("elapsed_s","总时长 / 秒",1),("steps","动作数",1),
            ("turns","转向数",1),("path_m","航程 / m",1),("vlm_calls","调用数",1),
            ("estimated_cny","估算 API / 分",100)]
    report.table(["配对指标","D 减 A","95% 下界","95% 上界"],
                 [[name]+[num(delta[field][k]*factor) for k in ("mean","lo","hi")] for field,name,factor in fields])
    p(notes["paired"])
    p("每个任务只执行一次有效尝试。置信区间假设任务对可以独立抽样。相同地图和重复目标可能造成相关，区间不包含跨地图、换模型或多次采样的全部不确定性。分层与连续指标均为探索性分析，未校正多重比较。无法用本次对比单独识别动态 Prompt 的因果作用。")
    report.section("任务难度与历史对照")
    ids="、".join(str(i) for i in findings["start_inside"])
    p("使用起点和最近标注点的三维欧氏距离重算。距目标不超过 20 米的编号为"+(ids or "无")+"。下表排除这些任务，完整成绩仍保留它们。")
    comparison(report,outside)
    report.image("05-strata","方位按相对初始航向的绝对角分组，前方不超过 45°，后方大于 135°，其余为侧方。距离分组含右端点")
    p(notes["strata"])
    if (metrics/"historical.csv").is_file():
        comparison(report,records(metrics/"historical.csv"))
        report.image("08-history","历史 20 个相同编号的六组描述性比较")
        p("旧结果来自 docs/uav-on/cabinlake/episodes.csv，基于 f86ef48 与 SimpleFlight 起飞修复。首批 3 个任务加上按距离和标注面积选出的 17 个任务，难度有选择偏差。旧四组使用 qwen3.8-omni-flash 和 RTX 3080 Ti。新两组基于 "+audit["git"][:7]+"，使用同名模型和同型号 GPU，但有重构、时段、服务端模型变化和并发负载等差异。")
        p(notes["history"])
    supp=output/"official4"
    if (supp/"combined/comparison.csv").is_file():
        report.section("四视角补跑与完整对照")
        groups=records(supp/"combined/comparison.csv")
        p("先前官方四视角的 A、D 各 20 条原始轨迹经复算后保留。这次在补拍组收尾后，按编号取补集，各增跑 31 条。每组得到 51 个唯一任务。合并口径包含不同批次，下表先列全量。")
        comparison(report,[r for r in groups if r["split"]=="all51"])
        report.image("14-four-vs-sweep","空心点为四视角，实心点为补拍。两个子集难度不同，只在组内比较")
        p("新增的 31 个任务单列如下。同期、同一租用实例和模型可减少部分混杂，但两种观测按批次先后运行。")
        comparison(report,[r for r in groups if r["split"]=="new31"])
        p("再排除起点已经进入 20 米范围的任务，取两种协议的全部共同编号。")
        comparison(report,[r for r in groups if r["split"]=="outside"])
        windows={"all51":"全部","new31":"新增","outside":"阈值外"}
        report.table(["样本","左组","右组","都成功","仅左","仅右","都失败","双侧 p"],
                     [[windows[t["split"]],t["left"],t["right"],t["both"],t["left_only"],
                       t["right_only"],t["neither"],num(t["exact_p"],".4f")]
                      for t in records(supp/"combined/tests.csv") if t["split"] in windows])
        p(notes["supplement"])
        report.html.append('<div class="files"><a href="../official4/combined/episodes.csv">四视角逐轮记录</a>'
                           '<a href="../official4/combined/comparison.csv">各任务子集</a>'
                           '<a href="../official4/combined/tests.csv">配对检验</a></div>')
    report.section("从观测到停止")
    p("四相机先采集前、左、右、下。六次左转之后，左相机补拍扫描开始时的后方。机体不回正。地图与投影使用每帧各自的曝光姿态。下图比较名义覆盖，八视角相邻曝光间隔 45°。")
    report.image("01-cameras","三种采集协议的动作开销")
    report.image("02-observation-45","起点实景与 DepthPerspective，单位为米")
    report.image("02-observation-29","近岸餐车位于后方")
    p(f"共完成 {findings['scans']} 次五视角观测。后视名义与实测方向的绝对差中位数 {findings['median_yaw']:.2f}°，最大 {findings['max_yaw']:.2f}°。初始重置最大偏差 {findings['max_reset']:.3f} 米和 {findings['max_reset_yaw']:.4f}°。仿真位姿只在事后比对。")
    report.table(["证据项","A4-90","D4-90"],[[title]+[str(findings[k][field]) for k in "AD"] for field,title in [
        ("rear_first","首次报告目标来自视角 4"),("aligned","其中最近标注点在后方扇区"),("rear_wins","这些首次后视报告中取得成功"),
        ("never_confirmed","全程没有决策采用三维目标"),("failed_before_entry","从未进入 20 米"),("reached_failed","曾进入但最终失败"),
        ("invalid_site","回复校验失败且记录了未知候选编号")]])
    p("首次报告优先采用同轮提议，其次用独立核验。框可能误报。后方扇区仅检验最近标注点的方向，不能证明目标无遮挡或框正确。三维估计与最近目标标注点的偏差中位数为 "+num(findings["median_error"])+" 米，共 "+str(findings["projections"])+" 条估计。它混合了误检、表面到中心差异及定位误差，不能等同于纯定位精度。")
    report.image("06-endings","终止事件分布，未把环境重试重复计入")
    p(notes["failure"])
    p("两次连续估计需相差不超过 3.25 米且当前估计距离至多 12 米，策略才会发 STOP。官方成功判据要求在真实三维距离不超过 20 米时正确停止。即使一度进入范围，仍可能因为目标丢失、核验撤回或预算耗尽而失败。")
    report.section("案例与动态提示")
    report.image("13-recheck","任务 29 的三张真实画面，同一方向从 4 号换到了 1 号")
    p("任务 29 中，两组首次目标报告都使用了后视图。A 最终距餐车约 10.08 米，选点回复校验失败，未成功停下。D 首次确认后独立复拍，回复以 4 号视角只看到树木为由撤回，餐车仍可在 1 号图看到。跨轮视角编号可能误导核验，但单例无法证明因果关系。")
    report.image("12-prompts","D 组核验时的实际问题与接收记录")
    p(f"D 共生成 {findings['prompts']} 条后续问题，核实 {findings['receipts']} 次接收与实际提示词注入。终止前最后生成的问题通常没有下一轮接收。独立复拍共 {findings['reviews']} 次，其中 {findings['changed']} 次前一目标所在的名义方向切换到不同编号。")
    for ep,detail in notes["examples"].items():
        r=next(r for r in pairs if r["episode"]==ep)
        p("任务 "+ep+" · "+r["name"]+" · "+LABEL[r["pair"]]+"。"+detail)
        report.image("task-"+ep,"指令轨迹和仿真位姿对照","trajectories")
        for arm in "AD":
            plate="detection-"+ep+"-"+arm
            if (output/"semantic_maps"/(plate+".png")).is_file():
                report.image(plate,arm+" 组首次有框且有地图的观测，星号表示目标投影","semantic_maps")
                if ep!="50":
                    break
    p(notes["rear"])
    report.section("动作与模型成本")
    report.table(["按有效轮统计","A4-90","D4-90"],[[name]+[num(r[key],fmt) for r in overall] for key,name,fmt in [
        ("success_s","成功轮平均秒数",".1f"),("median_s","所有轮用时中位数 / 秒",".1f"),("path_m","平均航程 / m",".1f"),
        ("steps","平均动作",".1f"),("turns","平均转向",".1f"),("turn_fraction","转向占已执行动作",".1%"),
        ("turn_budget","转向占 150 步预算",".1%"),("observations","平均完整观测",".2f"),
        ("sweep_budget","完整补拍占 150 步预算",".1%"),("rear_first_fraction","首报来自后视",".1%"),
        ("stop_given_entry","进入 20 米后成功停止",".1%"),("collision","碰撞",".1%"),
        ("wrong_stop","误停",".1%"),("step_limit","动作耗尽",".1%"),("call_limit","调用耗尽",".1%"),
        ("no_site","无有效移动",".1%"),("schema_failure","回复校验失败",".1%"),("search_failure","搜索失败合计",".1%"),
        ("latency_s","每次模型调用平均秒数",".2f"),("calls","模型调用总数",",.0f"),
        ("input_tokens","输入 Token",",.0f"),("cached_tokens","其中缓存 Token",",.0f"),("output_tokens","输出 Token",",.0f"),
        ("api_cny","API 估算合计 / 元",".4f")]])
    p("本报告将无有效移动、动作耗尽或调用耗尽合计为搜索失败。转向占比含所有左转与右转。完整补拍仅计算每次完成观测的六步，不含独立刷新动作或被中断的部分扫描。进入后成功停止的分母包含起点已在范围内的任务。")
    report.image("07-inference","计费按每百万 Token 的非缓存输入 0.8 元、缓存输入 0.1 元、输出 2.7 元估算")
    p(notes["cost"])
    report.section("调度与资源")
    report.image("09-dispatch","按实际尝试时间绘制，条内数字是任务编号")
    w=schedule["workers"]
    report.table(["进程","有效轮","总尝试","占用 / 分钟","空闲 / 分钟","利用率","额外重启"],
                 [[str(r["slot"]),r["n"],r["attempts"],num(r["occupied_s"]/60),num(r["idle_s"]/60),pct(r["utilization"]),r["restarts"]] for r in w])
    p(f"包含预检在内，调度会话用时 {duration(schedule['dispatch_s'])}，含中间核查的跨度为 {duration(schedule['span_s'])}。每小时完成 {schedule['per_hour']:.2f} 轮。记录 {schedule['infra']} 次环境异常，{schedule['retries']} 次重试，恢复 {schedule['recovered']} 个任务。下调并发 {len(schedule['downgrades'])} 次。")
    report.image("10-usage","利用率取采样间隔加权平均，显存按 MiB 展示")
    p(f"GPU 平均 {schedule['avg_gpu']:.1f}%，峰值显存 {schedule['peak_mib']:.0f} MiB。CPU 平均 {schedule['avg_cpu']:.1f}%，峰值 {schedule['peak_cpu']:.1f}%。占用时间按尝试的领取至结束统计，包含环境失败，空闲时间含冷启动及队尾等待。")
    report.image("11-progress","按实际结束顺序统计")
    p(f"离线估算采用相同的有效任务实际耗时和领取顺序。固定三路每批等待最慢任务，模拟耗时 {duration(schedule['projected_batch_s'])}。空闲即领的三路模拟耗时 {duration(schedule['projected_dynamic_s'])}，差额折算 {schedule['projected_saving_cny']:.2f} 元。模拟忽略资源争用变化、预检的双并发、异常和冷启动，未另跑一组静态实验。")
    p(f"按 {schedule['hourly_price']:.2f} 元/时，调度会话租卡约 {schedule['dispatch_cny']:.2f} 元，含阶段间隔约 {schedule['span_cny']:.2f} 元。含异常尝试的 API 估算约 {schedule['api_cny']:.3f} 元。调度会话租卡加 API 合计约 {schedule['dispatch_cny']+schedule['api_cny']:.2f} 元，平均每有效轮 {schedule['per_task_cny']:.3f} 元。")
    if (supp/"metrics/scheduler.json").is_file():
        x=read(supp/"metrics/scheduler.json")
        p(f'另计四视角补跑 {duration(x["dispatch_s"])}，租卡约 {x["dispatch_cny"]:.2f} 元，API 估算 {x["api_cny"]:.3f} 元。吞吐 {x["per_hour"]:.2f} 轮/小时。环境异常 {x["infra"]} 次，恢复 {x["recovered"]} 个任务。以上未重复计入历史实验费用。')
    p(notes["billing"])
    report.section("结论与下一步")
    for s in notes["next"]:
        p(s)
    p("运行提交 "+audit["git"]+"。调用记录中模型与次数为 "+str(findings["models"])+"。上游 classify_metric.py 的 SHA-256 为 "+audit["scorer_sha256"]+"。官方复算对比 SR、OSR、SPL 和 DTS，失败诊断取自项目动作与推理记录。")

def explorer(root,metrics,output):
    rows={r["id"]:r for r in records(metrics/"episodes.csv")}
    steps=records(metrics/"steps.csv")
    result=[]
    for r in records(metrics/"paired-all.csv"):
        ep=r["episode"]
        key="CabinLake-"+ep+"-"
        row=rows[key+"A"]
        item=dict(episode=ep,name=r["name"],angle=r["angle"],start_m=r["start_m"],size=r["size"],
                  direction=row["direction"],pair=LABEL[r["pair"]],
                  instruction=instruction(read(root/row["folder"]/"task.json")))
        for arm in "AD":
            a=rows[key+arm]
            info={k:a[k] for k in ("sr","osr","dts","steps","closest","turns","elapsed_s","vlm_calls",
                                    "folder","first_view","observations","feedback","estimated_cny")}
            info["outcome"]=END.get(a["cause"],a["cause"])
            info["map"]=(output/"semantic_maps"/("detection-"+ep+"-"+arm+".png")).is_file()
            info["history"]=[s for s in steps if s["id"]==a["id"]]
            item[arm]=info
        result.append(item)
    return result


def build(root,metrics,output,notes,partial):
    title="CabinLake 五视角导航实验"
    if partial:
        title+=" · 预览"
    report=Report(title)
    summarize(report,metrics,root,output,notes)
    detail=explorer(root,metrics,output)
    if not partial:
        require(len(detail)==51,"51 pairs required")
        require({r["pair"] for r in detail if r["episode"] in notes["examples"]} >=
                {r["pair"] for r in detail if r["pair"] in ("仅 A 成功","仅 D 成功")},"missing cases")
    dest=output/"reports"
    dest.mkdir(exist_ok=True,parents=True)
    template=(HERE/"report.html").read_text(encoding="utf8")
    for marker,repl in (("TITLE",title),("NAV","".join(report.nav)),("N",str(len(detail))),
                        ("BODY","\n".join(report.html)),
                        ("DATA",json.dumps(detail,ensure_ascii=False).replace("<","\\u003c"))):
        template=template.replace("@@"+marker+"@@",repl)
    (dest/"index.html").write_text(template,encoding="utf8")
    (dest/"report.md").write_text("\n\n".join(report.md)+"\n",encoding="utf8")
    print("Report written",dest)


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("root",type=Path)
    parser.add_argument("metrics",type=Path)
    parser.add_argument("output",type=Path)
    parser.add_argument("--notes",type=Path,default=HERE.parents[2]/"docs/uav-on/pano90/notes.json")
    parser.add_argument("--partial",action="store_true")
    args=parser.parse_args()
    build(args.root,args.metrics,args.output,read(args.notes),args.partial)
