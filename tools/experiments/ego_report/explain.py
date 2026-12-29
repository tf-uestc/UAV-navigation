"""Result-dependent captions used by the manuscript, plots and local viewer."""
from collections import Counter
from .insights import FAIL,CAUSES,ORDER,LIVE,NAMES

COLORS={"A4-fixed":"#697779","A4":"#2b5381","P1":"#077563","P3":"#ac500b","B1":"#6951a2","B9":"#a83655"}
SHORT={"A4-fixed":"离散 A4","A4":"A4-EGO","P1":"P1-EGO","P3":"P3-EGO","B1":"B1","B9":"B9"}


def show(n,digits=1):
    return "—" if n is None else f"{n:,.{digits}f}"


def pct(n,digits=1):
    return "—" if n is None else f"{n*100:.{digits}f}%"


def diff(x,digits=1):
    if x is None:
        return "—"
    return (f"{x:+.{digits}f}" if abs(x)>=.5*10**(-digits) else f"{0:.{digits}f}").replace("-","−")


def pp(x):
    return diff(100*x)+" 个百分点" if x is not None else "—"


def interval(bounds,scale=100.,digits=1):
    if not bounds or None in bounds:
        return "—"
    return " 至 ".join(show(x*scale,digits) for x in bounds)


def label(k,winner=None):
    if k in ("B1","B9") and winner:
        return winner+" + "+k
    return SHORT.get(k,k)


def stop_reason(r):
    if r["sr"]:
        return "成功停下"
    category=FAIL.get(r["failure"],"其他")
    detail=CAUSES.get(r["detail"],r["detail"] or r["reason"])
    return category if category==detail else category+" · "+detail


def plain(k):
    return NAMES.get(k,k)


def relation(x,subject="成功数"):
    return (subject+"持平" if not x else subject+("多" if x>0 else "少")+str(abs(x))+" 题")


def select_basis(freeze):
    fields=[("success","成功数",1),("collisions","碰撞数",-1),("spl","SPL",1),
            ("cost_cny","模型费用",-1),("calls","模型调用次数",-1)]
    if not freeze:
        return "待定"
    s=freeze["scores"]
    group=list(s)
    for k,n,d in fields:
        best=max(s[x][k]*d for x in group)
        group=[x for x in group if s[x][k]*d==best]
        if len(group)==1:
            return n
    return "预定组别顺序"


def narrative(d,ins):
    t=d["totals"]
    winner=d["winner"]
    complete=d["audit"]["complete_matrix"]
    brief,more,advice=[],[],[]
    tests=d["tests"]
    if not complete:
        brief.append("当前只汇总已校验的 "+str(ins["all_n"])+" 个连续回合，缺失格子不参加配对。此页用于核查，不能给出最终排名。")
    if winner:
        basis=select_basis(d["freeze"])
        chosen=t[winner]
        count=chosen["success"]
        tie=[k for k in ("A4","P1","P3") if t[k]["success"]==count]
        prefix=("、".join(tie)+" 的成功数并列，依据"+basis+"选定 "+SHORT[winner]) if len(tie)>1 else \
               (SHORT[winner]+" 成功数最高")
        brief.append(prefix+f"。它完成了 {count}/51 题，成功率 {pct(chosen['sr'])}，碰撞 {chosen['collisions']} 次。第二阶段用这 51 条记录作 B0。")
    if complete and winner:
        main=[r for r in tests if r["phase"]=="prompts" and r["base"]=="A4"]
        b=[r for r in tests if r["phase"]=="recovery"]
        brief.append("相对连续原始提示 A4，"+"，".join(
            r["arm"]+" "+relation(r["wins"]-r["losses"]) for r in main)+"。")
        brief.append("与冻结的 "+winner+" 相比，"+"，".join(r["arm"]+" "+relation(r["wins"]-r["losses"]) for r in b)+"。")
        external=t["A4-fixed"]
        base=t["A4"]
        more.append(f"只看 A4，离散历史记录成功 {external['success']}/51，连续方案成功 {base['success']}/51，差 {pp(base['sr']-external['sr'])}。执行、观测时序和停止预算同时变化，这个差值无法单独归因于 EGO。")
        for r in b:
            k=r["arm"]
            a=ins["arms"][k]
            s=a["active"]
            off=a["inactive"]
            if not s["n"]:
                more.append(f"{k} 这 51 题中没有一次实际接管。与 B0 相比，{off['sequence_diff']} 题的观测与动作序列已有差异。"
                            "组间分差不能归给没有执行的附加动作，这一批数据也无法估计触发后的效果。")
            else:
                prior=s["prior"]
                more.append(f"{k} 实际接管了 {s['n']}/51 题，其中相对 B0 新增成功 {len(s['gained'])} 题、失去成功 {len(s['lost'])} 题。"
                            f"有 {prior.get('diverged',0)} 题在接管前的动作记录已分叉，另有 {prior.get('base_shorter',0)} 题在 B0 中缺少同期观测。"
                            f"未触发的题中也有 {len(off['gained'])} 题从失败变成成功、{len(off['lost'])} 题反向变化。"
                            "同题每组只跑一次，无法把全部差额归给接管。")
        significant=[r for r in tests if r.get("p_holm",1)<.05]
        if significant:
            more.append("按两阶段分别做 Holm 校正后，"+"、".join(label(r["arm"],winner)+" 对 "+label(r["base"],winner)
                    for r in significant)+" 的成功率差异达到 0.05 阈值。方向见配对表，仍需独立任务复验。")
        else:
            more.append("在这 51 题上，两个阶段各自校正后均没有成功率差异达到 0.05 阈值。选优用于本次调度，现有样本无法证明方案在其他场景也更好或效果相同。")
        opt=max((winner,"B1","B9"),key=lambda k:(t[k]["success"],-t[k]["collisions"],t[k]["spl"],-t[k]["cost_total"],-t[k]["calls_total"]))
        if opt==winner:
            advice.append("下次优先保留 "+SHORT[winner]+" 作为参照。按本轮排序，两个附加模块均未超过它，先定位未成功的阶段。")
        else:
            delta=t[opt]["success"]-chosen["success"]
            advice.append("下次把 "+label(opt,winner)+" 与冻结的 "+winner+" 并列复验。按本轮排序前者靠前，"
                         +relation(delta)+"，碰撞数为 "+str(t[opt]["collisions"])+" 对 "+str(chosen["collisions"])+"。在独立场景确认之前保留原对照。")
    failures=ins["failures"]
    if failures:
        key,num=next(iter(ins["causes"].items()))
        brief.append(f"连续组共 {failures} 个失败回合，其中 {num} 个以“{FAIL.get(key,key)}”结束，占失败的 {pct(num/failures)}。这是终止位置，根因可能更早。")
    frame=ins["alignment"]
    if frame["n"]:
        more.append(f"取水平离起点至少 5 米的 {frame['n']} 条轨迹，估计地图转到仿真世界的拟合角中位数为 {show(frame['angle'],2)}°。按注册地图计算的水平位置均方根误差中位数为 {show(frame['base_error'],2)} 米，只看原始里程计相对位移时为 {show(frame['relative_error'],2)} 米。两者都只用于离线诊断。")
    if d["contacts"]:
        advice.insert(0,"先复查碰撞。下一轮用独立的仿真记录器保存碰撞对象、接触点、机体包络、末段局部地图和规划深度时间戳。"
                        "将诊断信息留在评测端，逐项核对障碍覆盖、航向外参、飞行器尺寸与膨胀半径。")
    if any(q["extra"] and q["center_blocked"] for q in ins["origin_checks"]):
        advice.append("先核查二维候选地图的尺度和起始格标记。比较同一位置在二维栅格、三维局部地图和深度观测中的含义。"
                      "当前证据不能说明受限位置实际可通行，不能据此直接清除中心障碍或放宽碰撞约束。")
    if ins.get("near"):
        q=ins["near"]["overall"]
        more.append(f"{q['terminal']} 个回合以等待规划超时结束。共 {q['timed_out']} 个超时请求中，"
                    f"{q['near_timeout']} 个在 EGO 内部出现了距离过近提示。优先检查 18 厘米到达判据与 20 厘米规划门槛的衔接。")
        advice.insert(1,"用已记录的末段位移在无目标标注的台架中复核 18 至 30 厘米的交接。"
                      "在发出新请求前重新读取里程计，区分已经到达、仍需安全接近和无法继续。"
                      "保持路径、净空和未知区校验，禁止把局部点到达直接算成任务成功。")
    elif ins["planner"]:
        key,n=next(iter(ins["planner"].items()))
        advice.append("把局部规划与语义判断分开验证。先复查终止细节“"+CAUSES.get(key,key)+"”的 "+str(n)+" 条记录，比较规划耗时、已知空间与目标点可行性，并按当时并发分层。保留未知区拦截。")
    if any(v["only_landmarks"] for v in ins["contracts"]):
        advice.append("先用存档回执对比严格校验和仅允许缺省地标列表的校验。候选编号、目标框和评分约束保持不变。"
                      "逐帧检查错误目标进入后续复核的风险，再独立验证是否减少无效重试、误停和漏停。")
    advice.append("用无目标标注的正交位移和转向检查里程计坐标、机体航向与相机外参。对齐后重新冻结配置，再做新实验，保留本轮原始评分。")
    advice.append("纳入独立场景和重复种子。预先指定成功率与碰撞边界，优先复验同题胜负相反、曾进范围却未停下及触发接管的样本。")
    return dict(brief=brief,readout=more,advice=advice)


def cases(d):
    """Fixed explanatory examples plus deterministic searches for help and harm."""
    winner=d["winner"]
    grouped={(r["arm"],r["episode"]):r for r in d["rows"]}
    all_live=[r for r in d["rows"] if r["arm"] in LIVE]
    selected=[]
    seen=set()
    def add(ep,pair,caption,explain):
        pair=[k for k in pair if (k,ep) in grouped]
        if not pair or ep in seen or not set(pair)&set(LIVE):
            return
        seen.add(ep)
        selected.append(dict(episode=ep,arms=pair,title=caption,why=explain))
    add(29,["A4","P3","P1"],"停在范围内，也可能走了远路",
        "对照第一次选点、模型复核后的目标位置和最终路径。P3 首次确认的框接近画面右缘，不能仅凭框的位置判定误差原因。")
    add(4,["A4","P3","P1"],"四个候选，两次空选",
        "A4 在距目标约 18 米时有四个候选，两次都以看不到目标为由返回空值。P1 重试后继续移动，最终因局部规划中止而失败。P3 在另一条路径上复核后停下。")
    add(16,["A4","P3","P1"],"两次估计一致，也可能停错位置",
        "任务指向蓝白格桌布、绿色桌腿的桌子。A4 最后一次下视框落在黄色矩形物和木板附近，复核却报告了蓝白桌布，两次预测都偏离标注约 103 米。P3 的前视画面可见格纹和绿腿，最终距目标约 2.2 米。")
    add(11,["P3","P1","A4"],"零个候选，也能靠目标复核接近",
        "三组第一轮都没有可选航点。A4 结束，P1 补看一次后结束。P3 在前方木屋附近报告人物，经复核后直接接近，在近景继续确认，最终距目标约 4.5 米。这里没有候选可打分，这一题的成功来自目标识别和接近流程，不能计为评分改选的收益。")
    add(23,["P1","P3","A4"],"飞进目标区，仍然没有主动停止",
        "P1 约在第 623 秒进入 20 米范围，第五次观测时距目标约 10.8 米。此时下视画面主要是木板、小屋和水面，尚无已复核的垃圾箱位置。它继续选点，最终因里程限制结束。里程计累计约 200.0 米，实测轨迹约 209.6 米。最近距离约 9.0 米，仍按失败计入。")
    add(22,["A4","P1","P3"],"估计距离只差一点，停止决定不同",
        "三组在计分起点就距离目标约 15.4 米，已在 20 米评分范围内。导航算法看不到这个距离，只能依赖图像和估计位置。最后一次复核时，A4、P1 估计还相距 11.85 米、10.71 米，满足 12 米停止距离条件并通过一致性检查。P3 估计为 12.26 米，继续规划时触及未知空间，最后没有主动停止。此例不能用来断言放宽停止阈值一定更好。")
    if winner:
        if winner=="P1" and all((k,1) in grouped for k in ("P1","P3","B1","B9")):
            add(1,["P1","P3","B1","B9"],"相距约 14 米，碰撞与主动停止得分不同",
                "B1 两次转向复核，随后接近模型估计的位置，约第 147 秒发生仿真碰撞。"
                "B9 在第四次观测后主动停止。两者结束距离都约为 14.35 米，只有后者满足停止要求。"
                "两次都没有实际接管。P3 也在范围内停下，P1 因局部规划中止，结束距离约 20.98 米。"
                "相近的终点距离不代表经过同一条路线，也不能由最后一张任务图判断碰撞对象。")
        if winner=="P1" and all((k,28) in grouped for k in ("P1","B1","B9")):
            add(28,["P1","B1","B9"],"到过餐车附近，仍可能碰撞",
                "原版 P1 复核后停在距目标约 11.18 米处。B1 组的三次动作均为常规候选航点，未触发拒选回退。"
                "它在约第 213 秒进入评分范围，最近距目标 11.52 米，继续飞行后在第 358 秒发生碰撞。B9 组曾进入范围，因规划中止而失败。")
        if winner=="P1" and all((k,41) in grouped for k in ("P1","B1","B9")):
            add(41,["P1","B1","B9"],"复核位置偏远，接近途中碰撞",
                "三组都没有进入垃圾堆的评分范围。P1 与 B1 均在范围外停下。B9 组三次都在接近已复核的位置，预测点距标注约 45 至 51 米，"
                "未触发终止前接管。最后一次任务相机观测约在碰撞前 72 秒，画面中的栈桥和木屋不能作为撞上它们的证据。")
        if winner=="P1" and all((k,3) in grouped for k in ("P1","B1","B9")):
            add(3,["P1","B1","B9"],"模型写出了 A，回退也选了 A",
                "第二轮观测时，B1 组距游泳圈约 7.91 米。两次回复都给出 A 和目标框，却均遗漏了地标列表，未通过校验。"
                "程序丢弃这两次提议，在四个候选中查到三个可行，独立选择了 A。无人机移动 5.49 米，到下一轮时与目标相距 12.27 米，最后因规划等待超时而结束。"
                "P1 和 B9 都经复核后停下。B1 介入前的观测位置与 P1 已相差约 5.31 米，不能断言换回原动作就会成功。")
        if winner=="P1" and all((k,39) in grouped for k in ("P1","B1","B9")):
            add(39,["P1","B1","B9"],"两组都多得一分，两次都没有接管",
                "任务是寻找鹿雕像。原版 P1 没有进入目标范围，最终达到里程上限。B1 组在第一轮从独立复核得到目标位置，B9 组在第三轮得到，两组都成功停下。"
                "两次成功均未触发附加机制。起点画面相近，同一提示仍可能沿不同路线执行。这里的胜负差不能当作 B1 或 B9 的贡献。")
        if winner=="P1" and ("B9",7) in grouped and grouped["B9",7]["hit_policy"]:
            add(7,["P1","B9","P3"],"接管后找到野餐毯，介入前已经很近",
                "B9 第三次观测时与目标相距 11.37 米，已在评分范围内。两次提议都有选点与目标框，但都缺少地标列表。"
                "程序检查四个原候选与 32 条脱困路线，只有六条脱困路线通过。实际移动约 2.23 米，离目标近了约 0.52 米。"
                "随后两次复核，再主动停止，结束距离约 10.87 米。这是 B9 唯一一次实际接管。"
                "两条路线从第一次选点就不同，介入时与 P1 同序号的观测位置已相差约 73.43 米。"
                "能确认接管延续了这条路线，无法证明没有接管时这题一定会丢分。")
        for status,title in ((1,"接管组新增成功"),(-1,"原本成功的任务在接管组失败"),(0,"触发后两边结果相同")):
            rows=[r for r in all_live if r["arm"] in ("B1","B9") and r["hit_policy"] and
                  r["sr"]-grouped[winner,r["episode"]]["sr"]==status and r["episode"] not in seen]
            if rows:
                r=min(rows,key=lambda x:(-x["policy_move"],x["episode"],x["arm"]))
                add(r["episode"],[winner,r["arm"]],title,
                    "按实际接管后的有效移动次数降序选取。注意第一次介入前轨迹是否已经分叉。")
        for k in ("B1","B9"):
            if any(k in c["arms"] for c in selected):
                continue
            rr=[r for r in all_live if r["arm"]==k and r["hit_policy"] and r["episode"] not in seen]
            if rr:
                x=min(rr,key=lambda x:(-x["policy_move"],x["episode"]))
                add(x["episode"],[winner,k],plain(k)+"的实际动作","检查回退是补看、改选还是只出现了动作指令。")
    for status,title in ((1,"改变提示后新增成功"),(-1,"原始提示保住了这道题")):
        contrasts=[r for r in all_live if r["arm"] in ("P1","P3") and ("A4",r["episode"]) in grouped
                   and r["episode"] not in seen and r["sr"]-grouped["A4",r["episode"]]["sr"]==status]
        if contrasts:
            r=min(contrasts,key=lambda x:(x["episode"],x["arm"]))
            add(r["episode"],["A4",r["arm"]],title,"取任务编号最小的未展示胜负差异，比较同一起点的行动与终止原因。")
    nontrivial=[r for r in all_live if r["osr"] and not r["sr"] and not r["start_inside"] and r["episode"] not in seen]
    if nontrivial:
        x=min(nontrivial,key=lambda r:(r["closest_m"],r["episode"]))
        add(x["episode"],[x["arm"],"A4-fixed"],"进入范围仍未得分","选取最近距离最小的漏停样本。进入 20 米范围仅满足距离条件。")
    collisions=[r for r in all_live if r["collision"] and r["episode"] not in seen]
    if collisions:
        x=min(collisions,key=lambda r:(r["episode"],r["arm"]))
        add(x["episode"],[x["arm"],"A4-fixed"],"碰撞中断","取编号最小的未展示碰撞记录。历史离散对照只标出记录的落点。")
    add(25,["A4","P1","P3"],"同为规划中止，最后一次拒绝各不相同","比较局部规划等待超时、未知空间和样条约束。")
    add(45,["A4","P1","P3"],"共同成功的起点","三套提示都找到目标，在接近后复核并停下。")
    return selected
