from charts20 import *
from html import escape as esc
def picture(p,alt):
    p=out/p
    if not p.exists():return ''
    raw=p.read_bytes()
    if p.suffix=='.jpg':
        im=cv2.imread(str(p)); scale=min(1.,1200/im.shape[1]); raw=cv2.imencode('.jpg',cv2.resize(im,None,fx=scale,fy=scale,interpolation=cv2.INTER_AREA),[1,82])[1]
    b64=base64.b64encode(raw).decode()
    return f'<figure><img loading="lazy" src="data:image/{p.suffix[1:]};base64,{b64}" alt="{esc(alt)}"><figcaption>{esc(alt)}</figcaption></figure>'
def table(headers,rows):
    return '<div class="scroll"><table><thead><tr>'+''.join('<th>'+esc(s)+'</th>' for s in headers.split())+'</tr></thead><tbody>'+''.join('<tr>'+''.join('<td>'+esc(str(x))+'</td>' for x in row)+'</tr>' for row in rows)+'</tbody></table></div>'
def metrics(s):
    return [s['group'],s['n'],'%.2f%%'%(100*s['sr']),'%.2f%%'%(100*s['osr']),'%.2f'%s['dts'],'%.2f%%'%(100*s['spl']),'%.0f%%'%(100*s['collision']),'%.1f'%s['steps'],'%.1f'%s['turns'],'%.1f'%s['elapsed_s'],'%.1f'%s['vlm_calls']]
assert len(data)==80 and len({(r['group'],r['episode_id']) for r in data})==80
for p in ('01','23','02','13'):
    assert read(Path('twenty/pair'+p+'/comparison.json'))['paired']==20
for r in data:
    assert r['metered_calls']==r['vlm_calls']==r['all_http']
    assert r['tokens_reported']==r['input_tokens']+r['output_tokens']
stamp=[l for l in (list(open('experiment.log'))+list(open('twenty.log'))) if l.startswith(('START ','DONE '))]
def dt(line):return datetime.datetime.strptime(' '.join(line.split()[1:3]),'%Y-%m-%d %H:%M:%S')
start,end=dt(stamp[0]),dt(stamp[-1])
sec=(end-start).total_seconds()
rent=sec*1.14/3600
cost=sum(r['estimated_cny'] for r in data)
calls=sum(r['all_http'] for r in data)
received=sum(bool(p['received']) for p in prompts)
header="""<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1"><title>CabinLake | UAV-ON 实测</title>
<style>body{max-width:1110px;margin:auto;padding:3vw;color:#173449;font:16px/1.78 system-ui,'Microsoft YaHei',sans-serif}h1,h2{line-height:1.4}h2{margin-top:36px;border-top:2px solid #dce6ed;padding-top:22px}h3,small,b,summary,a{color:#00736c}summary{cursor:pointer;font-weight:bold}p{margin:.62em 0}figure{margin:15px 0}img{width:100%;display:block}figcaption{color:#516781;font-size:14px;margin:6px 0}.scroll{overflow:auto}table{border-collapse:collapse;width:100%;white-space:nowrap;font-size:14px;font-variant-numeric:tabular-nums}td,th{text-align:right;padding:8px;border-bottom:1px solid #dee6ec}td:first-child,th:first-child{text-align:left;font-weight:bold}thead{background:#153750;color:white}tbody tr:nth-child(even){background:#eff6f7}details{padding:14px;background:#f3f7fa;margin-bottom:10px;border-radius:8px}.note{background:#e0f4ef;padding:12px 16px;border-left:4px solid #00887a}article{border-bottom:1px solid #d5e4ea;padding:10px 0}code{overflow-wrap:anywhere}@media print{details{break-inside:avoid}h2{break-after:avoid}figure,table{break-inside:avoid}}</style><body>
<small>UAV-ON 1.0　 /　 CabinLake　 /　 20 任务子集</small><h1>同一批目标，四种观测与复核组合</h1>"""
body=f'<p class="note">20 个验证任务 × 4 种组合 · {sum(r["sr"] for r in data)} 次成功 · {sum(r["osr"] for r in data)} 次满足 OSR · {calls} 次模型请求 · 正式运行约 {sec/60:.1f} 分钟</p>'
body+='<p>保留 seed 42 的首批 25、23、19。在其余任务中筛选起点三维距离大于 20 米且不超过 50 米的任务，按标注面积 ÷ 距离² 降序取 17 个。该指标未考虑实际遮挡和相机朝向。每组 20 个任务均从成功半径外出发。A 独立复核，D 在首次复核后重新采集，并传入历史判断和模型生成的新问题。4 表示前、左、右、下四相机，8 表示前相机主动旋转，每轮完整扫描先用 21 步。最多 150 步和 32 次模型请求。每个任务每组只跑一次，成败改变 5 个百分点。只报告配对差异，不能隔离动态问题、重新观测和历史信息各自的贡献。</p>'
body+=table('组别 样本 SR↑ OSR↑ DTS↓ SPL↑ 碰撞率 步数 转向数 秒/轮 请求/轮',[metrics(s) for s in summary])
body+='<p>SR 为显式停止且三维末距不超过 20 米的比例。OSR 记录途中进入阈值的比例，保留官方碰撞与末步规则。DTS 为平均三维末距，SPL 按参考路径和实际指令路径之比对成功加权。四项由官方 classify_metric.py 复核。路径指标依据指令轨迹，另记录仿真实测位姿。</p>'
body+=picture('overview.png','格内为末距（米）。绿色为成功，黄色为到过但未成功，灰色为未满足 OSR。分隔线上方是先导样本。右上角数字依次为成功数和满足 OSR 的次数。')
body+='<h2>配对差异</h2><p>每行固定同一批目标，列出左右两组各自独有的成功次数。末距差与用时差为右组减左组，负值表示右组更短。A 与 D 同时改变复核观测和问题传递方式。</p>'
pairs=[]
for pair in ['01','23','02','13']:
    c=read(Path('twenty/pair'+pair+'/comparison.json'))
    x,y=c['left_scores'],c['right_scores']
    pairs.append([c['left'],c['right'],c['left_only'],c['right_only'],round(y['dts']-x['dts'],2),round(y['elapsed_s']-x['elapsed_s'],1)])
body+=table('左组 右组 仅左成功 仅右成功 末距差/m 耗时差/s',pairs)
body+='<h2>终止原因分布</h2>'
counts=[]
for g in ['A4','A8','D4','D8']:
    rows=[r for r in data if r['group']==g]
    counts.append([g,sum(r['sr'] for r in rows),sum(r['reason']=='stop' and not r['sr'] for r in rows)]+[sum(r['reason']==k for r in rows) for k in ['step_limit','no_site','schema_failure','call_limit','collision']]+[sum(r['osr'] and not r['sr'] for r in rows)])
body+=table('组别 成功 误停 步数耗尽 无选点 输出无效 调用上限 碰撞 其中到过未成功',counts)
body+='<h2>原论文参照</h2><p><a href="https://arxiv.org/pdf/2508.00288#page=8">Xiao 等，UAV-ON 表 2，Overall</a> 覆盖完整评测范围。本次仅使用单场景定向抽取的 20 个任务，原论文没有这一子集的配对结果。A 与论文 AOA 属于不同算法。四视角符合官方输入形式，八视角属于扩展条件。</p>'
body+=table('论文方法 SR↑ OSR↑ DTS↓ SPL↑',[['Random','3.70%','8.00%','42.57','2.66%'],['CLIP-H','6.20%','11.90%','46.31','4.15%'],['AOA-V','4.20%','26.30%','49.58','0.87%'],['AOA-F','7.30%','17.50%','48.37','4.06%']])
reason={'stop':'停止','collision':'碰撞','step_limit':'满步','call_limit':'请求上限','no_site':'无可执行选点','schema_failure':'输出格式失败'}
def why(r):
    if r['sr']:return '成功'
    if r['reason']=='stop':return '阈值外误停'
    return reason[r['reason']]+('，曾接近' if r['closest']<20 else '，未接近')
body+='<h2>逐任务轨迹与终止证据</h2>'
for i in range(7):body+=picture(f'tracks-{i}.png','俯视图，北向上。蓝线为指令路径，灰线为实测路径，绿点为起点，红点为终点，十字为目标。浅色区域仅表示 20 米水平半径，最终判定使用三维距离。')
body+=table('组别 ID 目标 起距 最近 末距 实测末距 步数 转向 初筛/复核命中 终止 秒 请求',[[r['group'],r['episode_id'],r['name'],round(r['start_m'],2),r['closest'],r['dts'],r['final_physical'],r['steps'],r['turns'],f"{r['sightings']}/{r['confirmed']}",why(r),round(r['elapsed_s']),r['vlm_calls']] for r in data])
body+='<p>距离单位为米。初筛表示决策回复中带目标的次数，复核命中表示返回有效目标投影的次数，均不代表识别正确。最近距离包含初始位置。碰撞可能清除 OSR。</p>'
notes=Path(__file__).with_name('interpretation20.html')
if notes.exists():body+=notes.read_text(encoding='utf-8-sig')
body+='<h2>原始观测与停止证据</h2>'
for ep,name in alltasks:
    body+=f'<details><summary>#{ep}　{name}　｜　展开四视角与旋转八视角</summary>'
    for g in ['A4','A8']:
        body+=picture(g+'-'+ep+'.jpg',g+' 起点观测，按采集顺序排列。')
    for g in ['A4','A8','D4','D8']:
        body+=picture(g+'-'+ep+'-match.jpg',g+' 停止前的复核画面，红框由模型输出坐标绘制，不是真值框。')
    body+='</details>'
body+=f'<h2>动态问题传递</h2><p>从 D 组记录中核实 {received} 次将上一轮生成的问题写入下一轮复核请求。最后一轮生成的问题可能没有下一次观测。</p>'
for g in ['D4','D8']:
    for ep,_ in alltasks:
        subset=[p for p in prompts if p['group']==g and p['id']==ep]
        body+=f'<details><summary>{g}　#{ep}　｜　{sum(bool(p["received"]) for p in subset)} 次接收</summary>'
        for p in subset:
            body+=f'<article><b>{p["step"]}</b><br>收到　{esc(p["received"] or "—")}<br>生成　{esc(p["generated"] or "—")}</article>'
        body+='</details>'
body+=f'<h2>时间和费用</h2><p>正式批次从 {start} 至 {end}（北京时间）。按 ¥1.14/小时估算 GPU 租金 ¥{rent:.3f}，模型目录价 ¥{cost:.4f}，合计约 ¥{rent+cost:.2f}。未计开机等待、部署、联调和结束后待机。实际费用以账单为准。</p>'
body+=table('组别 输入Token 缓存命中 输出Token API估价/元',[[s['group'],s['input_tokens'],s['cached'],s['output_tokens'],round(s['estimated_cny'],5)] for s in summary])
body+='<p>模型 qwen3.8-omni-flash，按<a href="https://help.aliyun.com/zh/model-studio/model-pricing">阿里云百炼中国内地公开报价</a>每百万 Token 输入 ¥0.8、缓存命中 ¥0.1、输出 ¥2.7 估算，未扣免费额度。</p>'
body+='<h2>复现边界</h2><p>AutoDL RTX 3080 Ti，Ubuntu 20.04，Python 3.8.10，AirSim 1.8.1，UE 4.27.2。<a href="https://github.com/tf-uestc/UAV-navigation/tree/f86ef48">feat/uav-on @ f86ef48</a> 加本地 spawn.patch。默认原点落稳后解锁，等起飞完成，再释放原点位置保持，设置官方起点。起点偏差超 0.5 米或偏航超 3° 直接中断。未改变策略、目标、动作计费或成功阈值。仿真使用名义位姿，不构成实机定位和避障验证。</p>'
(out/'index.html').write_text(header+body+'</body></html>',encoding='utf-8')
print('Cost',rent,cost,'time',sec,start,end)
