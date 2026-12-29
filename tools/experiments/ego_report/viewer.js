'use strict'
const $=id=>document.getElementById(id)
const D=JSON.parse($('records').textContent)
function unpack(table){
  return table.rows.map(r=>Object.fromEntries(table.fields.map((f,i)=>[f,r[i]])))
}
const groups=D.totals, arms=Object.keys(groups), live=arms.filter(k=>k!=='A4-fixed')
const rows=unpack(D.rows), steps=unpack(D.steps), story=D.story, info=D.insights, W=D.winner
const escapes={'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}
const esc=x=>String(x??'—').replace(/[&<>"']/g,c=>escapes[c])
const fmt=(v,d=1)=>Number.isFinite(v)?v.toFixed(d):'—'
const percent=(v,d=1)=>Number.isFinite(v)?fmt(v*100,d)+'%':'—'
const signed=(x,d=1)=>Number.isFinite(x)?((x>0?'+':'')+fmt(x,d)).replace('-','−'):'—'
const den=(x,y)=>y?String(x)+' / '+y:'—'
const f=(k)=>D.names[k]||k
const tag=k=>'<b style="color:'+D.colors[k]+'">'+esc(f(k))+'</b>'
const inject=(id,content)=>{$(id).innerHTML=content}
const paragraph=lines=>lines.map(v=>'<p>'+esc(v)+'</p>').join('')
const choice=(v,text)=>'<option value="'+esc(v)+'">'+esc(text)+'</option>'
const armRow=(k,id)=>rows.find(r=>r.episode===id&&r.arm===k)
const why=r=>r.sr?'成功停下':D.causes[r.detail]||D.fail[r.failure]||r.reason
function table(headers,values){
  if(!values.length)return '<p class="note">当前没有可展示的记录。</p>'
  return '<div class="scroll"><table><thead><tr>'+headers.map(x=>'<th scope="col">'+esc(x)+'</th>').join('')+
     '</tr></thead><tbody>'+values.map(row=>'<tr>'+row.map(x=>'<td>'+(x??'—')+'</td>').join('')+'</tr>').join('')+'</tbody></table></div>'
}
function groupTable(id,headers,mapper,keys=live){
  inject(id,table(['方案',...headers],keys.map(k=>[tag(k),...mapper(groups[k],info.arms[k],k)])))
}
function csvExport(name,items){
  if(!items.length)return
  const heads=[...new Set(items.flatMap(r=>Object.keys(r)))]
  const safe=v=>{
    let s=v==null?'':typeof v==='object'?JSON.stringify(v):String(v)
    if(typeof v==='string'&&/^[=+@\t\r-]/.test(s))s="'"+s
    return '"'+s.replaceAll('"','""')+'"'
  }
  const data=[heads.join(','),...items.map(r=>heads.map(k=>safe(r[k])).join(','))].join('\r\n')
  const a=document.createElement('a')
  const url=URL.createObjectURL(new Blob(['\ufeff'+data],{type:'text/csv;charset=utf-8;'}))
  a.href=url;a.download=name+'.csv';document.body.append(a);a.click();a.remove()
  setTimeout(()=>URL.revokeObjectURL(url),1500)
}
function overview(){
  const ready=D.audit.complete_matrix
  $('status').textContent=D.audit.sealed+' / 255 已核验'
  const lead=W?f(W)+' 进入第二阶段':'阶段一尚未冻结'
  inject('headline','<div class="kicker">'+(ready?'全量结果':'阶段核查')+'</div><strong>'+esc(lead)+'</strong>'+paragraph(story.brief))
  inject('mainChart','<div class="legend"><span><i class="swatch" style="--c:#077563"></i>深色为成功比例</span><span><i class="swatch" style="--c:#b8d7cd"></i>浅色延伸至曾进入范围的比例</span><span>横条满格为 100%</span></div>'+
    '<div class="outcome header"><div>方案</div><div>成功和进入范围</div><span>成功率</span><span>进入过</span><span>SPL</span></div>'+
    arms.map(k=>{const g=groups[k]
      return '<div class="outcome" style="--c:'+D.colors[k]+'"><div>'+tag(k)+'<small>'+g.success+' / '+g.n+' 成功</small></div>'+
        '<div class="lane"><span style="width:'+percent(g.osr,4)+'"></span><span style="width:'+percent(g.sr,4)+'"></span></div>'+
        '<span><b>'+percent(g.sr)+'</b></span><span>'+g.entered+' 题</span><span>'+percent(g.spl)+'</span></div>'
    }).join(''))
  $('exportGroups').onclick=()=>csvExport('CabinLake-groups',Object.values(groups))
  $('exportTrials').onclick=()=>csvExport('CabinLake-trials',rows)
  inject('schemes',D.schemes.map(x=>'<div class="scheme" style="--c:'+D.colors[x.arm]+'"><div class="sub">'+
    esc(x.phase)+'</div><h3>'+esc(x.title)+'</h3><p>'+esc(x.body)+'</p></div>').join(''))
  $('freezeNote').textContent=D.freezeNote
  groupTable('overall',['成功','成功率 ↑','SPL ↑','进入率 ↑','碰撞率 ↓','结束距离 m ↓','路径 m','用时 s','调用 / 题','合计 ¥'],g=>
    [den(g.success,g.n),percent(g.sr),percent(g.spl),percent(g.osr),percent(g.collision),fmt(g.dts),fmt(g.path_m),
     fmt(g.wall_s),fmt(g.vlm_calls),fmt(g.cost_total,4)],arms)
  inject('overviewNotes',paragraph(story.readout.filter(v=>v.startsWith('只看')||v.includes('校正后')).concat(
    ['路径、结束距离、用时和调用均为每回合均值。早停失败也可产生短路径和低费用，请优先比较成功率，再看碰撞和 SPL。'])))
  inject('dictionary',D.dictionary.map(([t,d])=>'<div class="definition"><strong>'+esc(t)+'</strong><p>'+esc(d)+'</p></div>').join(''))
}
function go(ep,pair){
  chooseTask(ep,pair)
  if(location.hash==='#explore')$('flightdeck').scrollIntoView({block:'start'})
  else location.hash='explore'
}
function paired(){
  inject('pairedPlot',D.plots.paired||'')
  const segment=(ids,r,kind)=>ids.map(i=>'<button class="episode '+kind+'" data-ep="'+i+'" data-arms="'+
        esc([r.base,r.arm].join(','))+'">'+String(i).padStart(2,'0')+'</button>').join(' ')||'无'
  const comps=D.tests.map(test=>[tag(test.arm)+' / '+tag(test.base),test.n,signed(test.delta_sr*100),
    signed(test.delta_spl*100),signed(test.delta_collision*100),test.wins,test.losses,test.both_success,test.both_fail,
    fmt(test.p_exact,4),fmt(test.p_holm,4)])
  let s=table(['比较 / 对照','配对','Δ 成功率','Δ SPL','Δ 碰撞率','新增','失去','均成功','均失败','双侧 p','校正 p'],comps)
  s+='<details><summary>把成功率变化拆成两个环节</summary><p>成功率等于进入率乘以进入后的成功比例。每项变化乘以另一项的两组均值，得到两个分量，单位为百分点。二者相加是成功率差，只用于描述。</p>'+
    table(['比较 / 对照','进入率分量','进入后成功分量','总变化'],info.decomposition.map(r=>[
     tag(r.arm)+' / '+tag(r.base),signed(r.entry_component==null?null:r.entry_component*100,2),
     signed(r.conversion_component==null?null:r.conversion_component*100,2),signed(r.delta_sr*100,2)]))+'</details>'
  s+='<p class="note">Δ 为左侧方案减右侧对照，以百分点表示。选择下方比较，展开具体胜负和成本差。</p>'
  s+=D.tests.map((r,i)=>'<details '+(i===(D.tests.length>1?1:0)?'open':'')+'><summary>'+esc(f(r.arm)+' 对 '+f(r.base))+
     '　新增 '+r.wins+' 题，失去 '+r.losses+' 题</summary><p>新增　'+segment(r.gained,r,'gain')+'</p><p>失去　'+
     segment(r.lost,r,'loss')+'</p><p class="note">保留原有成功的 '+percent(r.retention)+'。在双方都成功的 '+r.both_success+
     ' 题中，平均路程变化 '+signed(r.both_path_m)+' 米，平均用时变化 '+signed(r.both_wall_s)+' 秒。</p>'+
     '<p class="note">所有配对样本平均调用变化 '+signed(r.delta_vlm_calls)+' 次，平均费用变化 '+signed(r.delta_cost_cny,5)+
     ' 元。按目标名称聚类后的成功率差区间为 '+(r.cluster_sr_ci||[]).map(v=>signed(v==null?null:v*100)).join(' 至 ')+' 个百分点。</p></details>').join('')
  inject('pdetail',s)
  $('pdetail').onclick=e=>{const a=e.target.closest('button[data-ep]');if(a)go(+a.dataset.ep,a.dataset.arms.split(','))}
  inject('pairNotes',paragraph(D.statistics))
  const metrics={sr:'成功与到达',spl:'SPL',dts:'结束距离 m',path_m:'路径 m',collision:'碰撞',wall_s:'用时 s',
    vlm_calls:'模型调用',cost_cny:'估算费用 ¥',triggered:'策略触发次数'}
  inject('metric',Object.entries(metrics).map(([k,v])=>choice(k,v)).join(''))
  $('metric').onchange=matrix
  matrix()
}
function matrix(){
  const m=$('metric').value
  $('gridLegend').textContent=m==='sr'?'深绿为成功，黄色为进入过范围却未成功，灰色为未进入范围。点击格子进入该题。':'数值越大底色越深。空白表示没有该记录。点击格子可查看轨迹。'
  const max=Math.max(.00001,...rows.map(r=>r[m]||0))
  const eps=Object.keys(D.subjects).map(Number).sort((a,b)=>a-b)
  const number=i=>String(i).padStart(2,'0')
  const values=eps.map(i=>['<button class="cell name" data-ep="'+i+'">'+number(i)+'　'+esc(D.subjects[i].name)+'</button>',...arms.map(k=>{
    const r=armRow(k,i)
    if(!r||r[m]==null)return '—'
    const v=r[m]
    let t=m==='spl'?percent(v):fmt(v,m==='cost_cny'?4:['collision','triggered','vlm_calls','wall_s'].includes(m)?0:1)
    let style='background:rgba(0,115,91,'+(.04+.32*v/max)+')'
    if(m==='sr'){
      t=r.sr?'成功':r.osr?'到达未成':'未进入'
      style=r.sr?'background:#00735e;color:white':r.osr?'background:#ffdda4;color:#6f3b06':'background:#e9edeb;color:#506063'
    }
    return '<button class="cell" data-ep="'+i+'" data-k="'+esc(k)+'" title="'+esc(why(r))+'" style="'+style+'">'+esc(t)+'</button>'
  })])
  inject('matrix',table(['题号 / 目标',...arms.map(f)],values))
  $('matrix').onclick=e=>{
    const a=e.target.closest('button[data-ep]')
    if(!a)return
    const k=a.dataset.k||'A4'
    go(+a.dataset.ep,[k,k==='A4'?'A4-fixed':(k==='B1'||k==='B9')?W:'A4'])
  }
}
function diagnosis(){
  inject('failPlot',D.plots.failures||'')
  const failMessage=story.brief.filter(s=>s.includes('个失败回合'))
  const freq=Object.entries(info.planner).slice(0,5).map(([k,v])=>(D.causes[k]||k)+' '+v+' 次')
  if(freq.length)failMessage.push('局部规划中止中，最常出现的终止细节为'+freq.join('、')+'。')
  inject('failureText',paragraph(failMessage))
  const near=info.near
  $('nearPanel').hidden=!near?.bands
  if(near?.bands){
    inject('nearText',paragraph(near.text.slice(0,2)))
    inject('nearTable',table(['分段长度 cm','请求数','收到样条','超时率','过近提示','超时且有提示','因超时终止'],
      near.bands.map(q=>[esc(q.band),q.requests,q.ok,percent(q.timeout_rate),q.near,q.near_timeout,q.terminal])))
    inject('nearWhy',paragraph(near.text.slice(2)))
    $('nearLoad').hidden=!D.audit.final
    inject('nearLoadTable',table(['并发数','请求数','超时 / 请求','超时且有提示','因超时终止'],
      near.loads.map(q=>[q.band||'切换附近',q.requests,den(q.timed_out,q.requests),q.near_timeout,q.terminal])))
  }
  $('impactPanel').hidden=!D.contacts.length
  inject('impactTable',table(['回合','碰撞秒数','末次动作','接管次数','距上次观测 s','最近距目标 m','路径 m','末段最大偏离 cm'],
    D.contacts.map(q=>[esc(q.job_id),fmt(q.sample_s),esc(D.sources[q.source]||q.source),q.triggered,
      fmt(q.last_survey_delay_s),fmt(q.closest_m),fmt(q.path_m),q.usable?fmt(100*q.max_m):'—'])))
  inject('impactChart',D.plots.collisions||'')
  inject('fieldTable',table(['方案','无效回执','仅补空地标即合格','其中写出候选','其中带目标框','两次都仅漏地标的观测'],
    info.contracts.map(q=>[f(q.arm),q.n,q.only_landmarks,q.named,q.target,q.double])))
  inject('firstTable',table(['子集','方案','首次有效选点','首次双空','纠错','派发候选','派发且移动','几何回退','接近目标','补看'],
    info.first_observations.map(q=>[q.subset==='offered'?'均有候选':'候选位置相近',f(q.arm),
      den(q.first_valid,q.n),q.first_null,q.retry,q.model_move+q.score_move,q.picked_moved,q.geometric_move,q.approach,q.look])))
  inject('endAction',table(['动作','规划中止 / 动作数','其中已移动','曾进范围','等待超时','穿过未知区','样条超限','其余中止'],
    info.planning_actions.filter(q=>q.arm==='all').map(q=>[esc(q.name),den(q.ended,q.n),q.earlier_motion,
      q.ever_entered,q.timeout,q.unknown,q.limits,q.other_end])))
  const details=[...new Set(arms.flatMap(k=>Object.keys(info.arms[k].detail)))]
  inject('detailTable',table(['终止细节',...arms.map(f)],details.map(k=>[esc(D.causes[k]||k),...arms.map(x=>info.arms[x].detail[k]||0)])))
  groupTable('receiptTable',['有候选','首轮选中 ↑','首轮双空','纠错次数','重试合格','重试选中','双次无效','补看','复核动作'],
   g=>[g.opportunity_total,den(g.first_valid_total,g.opportunity_total)+' · '+percent(g.first_pick_rate),g.first_null_total,
      g.retry_total,den(g.retry_valid_total,g.retry_total),g.retry_pick_total,g.reject_total,g.look_total,g.check_total])
  groupTable('policyTable',['触发题 / 任务','触发 / 观测','拒选后选点','拒选后移动','局部脱困','原候选改选','终止前补看','触发题成功'],
   (g,a)=>[den(g.hit_policy_total,g.n),den(g.triggered_total,g.scans_total),den(g.repair_total,g.reject_total),
     den(g.repair_move_total,g.reject_total),g.escape_total,g.terminal_alternative_total,g.terminal_look_total,den(a.hit_and_stop,g.hit_policy_total)],
     arms.filter(k=>k===W||k==='B1'||k==='B9'))
  inject('policyText',paragraph(['拒选后选点与移动都以双次无效的提议数为分母。“局部脱困”和“拒选后选点”可以重叠。同次动作只计一次接管，单纯检查不计。',...story.readout.filter(t=>/^B[19] /.test(t))]))
  $('screeningPanel').hidden=!info.screening.length
  inject('screeningTable',table(['方案','检查题数','检查次数','可行 / 全部路线','其中脱困可行 / 脱困路线','改变动作','接管后移动'],
    info.screening.map(q=>[f(q.arm),q.jobs,q.n,den(q.passed,q.candidates),den(q.extra_passed,q.extra),q.intervention,q.move])))
  inject('screeningPlot',D.plots.screening||'')
  const summary=['一次检查可包含多条路线。通过上层筛查后仍需由 EGO 在三维地图上规划。提示触发的补看与 B9 共用每题两次上限，不能连续补看。']
  for(const q of info.screening){
    const causes=Object.entries(q.blocked).map(([k,n])=>(info.screening_names[k]||k)+' '+n+' 条')
    if(causes.length)summary.push(q.arm+' 筛查未通过的原因包括'+causes.join('、')+'。')
  }
  inject('screeningNote',paragraph(summary))
  $('originPanel').hidden=!info.origin_checks.length
  inject('originNote',paragraph(info.origin_notes))
  inject('originTable',table(['回合','第几次观测','二维栅格净距 m','起始格标障碍','起始格通行','通过 / 全部路线'],
    info.origin_checks.map(q=>[esc(q.job_id),Number(q.step.split('-')[1])+1,fmt(q.center_clear_m,2),
      q.center_wall?'是':'否',q.center_blocked?'否':'是',den(q.passed,q.candidates)])))
  groupTable('searchTable',['新增 m² / m','接近量 m / m','回访率','回环次数','规划通过率','局部规划','实际样条','未知区拒绝','均用时 s'],
    g=>[fmt(g.area_per_m,2),fmt(g.progress_per_m,3),percent(g.repeat_rate),g.cycle_total,percent(g.plan_rate),
       g.plans_total,g.bsplines_total,g.unknown_plans_total,fmt(g.wall_s)])
  groupTable('targetTable',['有报告 / 任务','报告次数','误差中位 m','误差 >20 m','进入未成','其中无报告','主动停下','停止精确率','进入后成功'],
    (g,a)=>[den(g.has_report_total,g.n),g.target_reports_total,fmt(a.prediction_m),g.far_reports_total,g.missed,a.no_report,
         g.stopped,percent(g.stop_precision),percent(g.stop_given_enter)])
  const m=info.alignment
  inject('alignment','<div class="chart">'+(D.plots.alignment||'')+'</div>'+paragraph(story.readout.filter(t=>t.includes('拟合角')))+
    '<p>实测位置和导航估计位置在结束时相差的中位数为 '+fmt(m.median_error,2)+' 米，最大瞬时差为 '+fmt(m.max_error,2)+' 米。若把相同的终点判定换到估计坐标，'+m.switches+' 条轨迹的范围内外标志将改变。</p>')
}
function evidence(){
  const o=D.ops,a=D.audit
  inject('protocol',paragraph(D.protocol))
  inject('slotPlot',D.plots.slots||'')
  let body=''
  if(o.launches){
    body=paragraph(['按正式任务计，共 '+o.completed+' 个有效回合，另有 '+o.infra+' 次基础设施异常启动。自动降档 '+o.drops+' 次，升档 '+o.ups+
      ' 次。三个槽位累计占用 '+fmt(o.slot_hours,2)+' 小时，实际墙钟跨度 '+fmt(o.run_hours,2)+' 小时。'])
    body+=table(['活跃槽位','重叠时长 h','CPU 中位 %','GPU 中位 %','显存中位 MiB','温度中位 ℃'],[1,2,3].map(n=>
      [n,fmt((o.by_slots_s[n]||0)/3600,2),...['cpu_pct','gpu_pct','vram_mib','temp_c'].map(k=>fmt(o.load_by_slots[k][n]))]))
  }
  inject('resources',body)
  inject('audit',paragraph(D.auditNotes)+'<p>冻结飞行程序的 SHA-256 为 <code>'+esc(a.revision)+'</code></p>')
  inject('advice',story.advice.map(v=>'<li>'+esc(v)+'</li>').join(''))
}
