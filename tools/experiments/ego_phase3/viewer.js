'use strict';
const data=JSON.parse(document.getElementById("records").textContent);
const $=id=>document.getElementById(id);
const {order,groups:G,labels,colors,names,tests,tracks,subjects,details,ops,verification:V}=data;
const ids=Object.keys(subjects).map(Number).sort((a,b)=>a-b);
const rows=new Map(data.rows.map(r=>[r.job_id,r]));
const esc=s=>String(s??'').replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
const num=(x,n=1)=>x==null?'—':Number(x).toFixed(n);
const pct=(x,n=1)=>x==null?'—':num(100*x,n)+'%';
const signed=(x,n=1)=>x==null?'—':(x>0?'+':'')+num(x,n);
const fmt=x=>Number(x).toLocaleString('zh-CN');
const pp=x=>signed(100*x)+' 个百分点';
const number=i=>String(i).padStart(2,'0');
const task=i=>'#'+number(i)+' '+names[i];
const key=(k,i)=>k+'-'+number(i);
const row=(k,i)=>rows.get(key(k,i));
const state=r=>r.collision?'crash':r.sr?'win':r.osr?'miss':'lost';
const reason=r=>r.sr?'成功':(details[r.detail]||r.detail);
const arm=k=>'<span class="arm" style="color:'+colors[k]+'"><b>'+k+'</b> '+esc(labels[k])+'</span>';
const option=(id,text)=>'<option value="'+esc(id)+'">'+esc(text)+'</option>';
const card=(h,v,s)=>'<article class="card"><h3>'+esc(h)+'</h3><div class="big">'+esc(v)+'</div><p>'+esc(s)+'</p></article>';
const small=(h,v,s)=>'<div class="resultCell">'+esc(h)+'<strong>'+esc(v)+'</strong>'+esc(s)+'</div>';
const definition=x=>'<dl>'+x.map(([a,b])=>'<dt>'+esc(a)+'</dt><dd>'+esc(b)+'</dd>').join('')+'</dl>';
const table=(headers,body)=>'<table><thead><tr>'+headers.map(h=>'<th scope="col">'+h+'</th>').join('')+'</tr></thead><tbody>'+
 body.map(r=>'<tr>'+r.map(v=>'<td>'+v+'</td>').join('')+'</tr>').join('')+'</tbody></table>';
const vs=t=>labels[t.base]+' → '+labels[t.arm];
const colorText=(s,c)=>'<strong class="'+c+'">'+esc(s)+'</strong>';
const both=(k,i)=>k[0]==='L'?['F'+k[1],k]:k[0]==='F'?[k,'L'+k[1]]:[k,'F'+k[1]];
const guess=(r,i)=>{const [a,b]=both(r.arm,i);return ' data-task="'+i+'" data-a="'+a+'" data-b="'+b+'"';};
const successfulChange=(a,b)=>b.sr>a.sr?colorText('新增成功','green'):b.sr<a.sr?colorText('丢失成功','red'):b.sr?'共同成功':'共同失败';
const metrics={
 status:['终局',r=>reason(r),'每回合只记一个最终状态。颜色优先标记碰撞，其次标记是否到过 20 米内。'],
 sr:['成功 ↑',r=>r.sr?'成功':r.osr?'进入未成':'失败','到过范围仍可能因未主动停止、驶离、碰撞或超预算失败。'],
 entry_stage:['进入后动作',r=>({outside:'未进入',success:'成功',no_decision:'无决策',no_confirmation:'未确认',approach_only:'仅接近',recheck:'已复看',stop_issued:'已发停止'})[r.entry_stage],'进入未成功时，先查是否发出过停止，再查范围内是否有决策、目标确认、近距复看。该分类只用于解释。'],
 spl:['SPL ↑',r=>pct(r.spl),'成功加权路径效率。失败记 0，成功时为参考路径长度除以参考长度与实际长度的较大者。'],
 dts:['终距 ↓',r=>num(r.dts),'结束时到最近目标的三维距离，单位为米。'],
 closest_m:['最近距离 ↓',r=>num(r.closest_m),'全程最接近目标时的三维距离，单位为米。'],
 path_m:['路径长度',r=>num(r.path_m),'从计分起点开始逐段相加，绕路和折返都算。机载里程计达到 200 米时结束回合，仿真器复算的实际路径可能超过 200 米。'],
 wall_s:['耗时',r=>num(r.wall_s,0),'计分段实际经过的秒数，含模型等待，不含启动与部署。'],
 plans:['规划请求',r=>r.accepted+' / '+r.plans,'被接收的规划次数 / 规划请求次数。另计后续跟踪失败。'],
 unknown_plans:['未知空间拒绝',r=>r.unknown_plans,'因轨迹穿过未知区域被拒绝的规划请求数。遇到未知区域多也可能源于飞得更远。'],
 timeout:['规划超时',r=>r.timeouts,'单次规划等待超时的累计次数。'],
 xy_revisit:['重复访问',r=>r.xy_revisit,'同一回合中，位置距先前任一主要观察点不超过 2.5 米的次数，包含主动补看。'],
 rms_xy_m:['水平误差 ↓',r=>num(r.rms_xy_m,2),'配准后的机载位置与仿真位置之差的平面均方根，单位为米。'],
 rtf:['仿真时间比',r=>num(r.rtf,3),'仿真时钟经过时长 / 真实耗时，1 为实时。'],
 vlm_calls:['模型调用',r=>r.vlm_calls,'主提示、重试和目标复核的用量回执数量。'],
 cost_cny:['估算费用',r=>num(r.cost_cny,4),'按模型回执估算的人民币费用，不含 GPU。']
};
function overview(){
 $('lead').textContent=data.lead;
 $('historyTable').innerHTML=table(['范围','方案','成功','成功率 ↑','进入率 ↑','SPL ↑','碰撞 ↓'],data.history.map(r=>
  [esc(r.stage),esc(r.label),r.success+' / '+r.n,pct(r.sr,2),pct(r.osr,2),pct(r.spl,2),r.collisions]));
 $('effect').innerHTML='<h3>同一提示下，加入雷达后</h3>'+tests.slice(0,2).map(t=>
  '<div class="statsline"><span>P'+t.base[1]+' 成功数</span><b>'+G[t.base].success+' → '+G[t.arm].success+'</b><em>'+signed(t.wins-t.losses,0)+' 题</em></div>'
 ).join('')+'<div class="sub">每组 15 题，每多成功 1 题相当于 6.7 个百分点。</div>';
 let s=table(['方案','成功',...ids.map(number),'成功率 ↑','SPL ↑','碰撞 ↓'],order.map(k=>{
  const g=G[k];return [arm(k),'<b>'+g.success+'/15</b>',...ids.map(i=>{
    const r=row(k,i),hint=task(i)+' · '+labels[k]+' · '+reason(r);
    return '<button class="cell '+state(r)+'" title="'+esc(hint)+'" aria-label="'+esc(hint)+'"'+guess(r,i)+'>'+
    (r.collision?'×':r.sr?'✓':r.osr?'○':'·')+'</button>';
  }),pct(g.sr),pct(g.spl),g.collisions];
 }));
 $('strip').innerHTML=s;
 $('strip').querySelectorAll('tbody tr')[3].classList.add('separate');
 $('findings').innerHTML=data.findings.map(x=>card(...x)).join('');
 $('notes').innerHTML=data.discussion.map((v,i)=>'<details'+(i===1?' open':'')+'><summary>'+esc(v.title)+'</summary>'+
  v.body.map(line=>'<p>'+esc(line)+'</p>').join('')+'</details>').join('');
}
function exportFile(){
 const lines=[['组别','方案','回合','成功','成功率','SPL','进入率','碰撞数','规划中止回合','未知空间拒绝次数','规划请求次数','均程(m)','平均耗时(s)','调用次数','计分回合估算费用(元)']];
 for(const k of order){
  let g=G[k];lines.push([k,labels[k],g.n,g.success,g.sr,g.spl,g.osr,g.collisions,g.planner_end,g.unknown_plans_total,g.plans_total,
    num(g.path_m,3),num(g.wall_s,2),g.calls_total,g.cost_total]);
 }
 const url=URL.createObjectURL(new Blob(['\ufeff'+lines.map(r=>r.map(x=>'"'+String(x).replaceAll('"','""')+'"').join(',')).join('\r\n')],{type:'text/csv;charset=utf-8'}));
 const a=document.createElement('a');a.download='CabinLake-15题配对汇总.csv';a.href=url;a.click();setTimeout(()=>URL.revokeObjectURL(url),1500);
}
function compare(){
 $('inputs').innerHTML=table(['对照','提议文本相同','提议完整输入相同','复核文本相同','复核四图相同','复核完整输入相同'],
  tests.map(t=>[t.base+' → '+t.arm,...['proposal_identical_text','proposal_identical_input'].map(k=>t[k]+' / '+t.proposal_available),
    ...['verifier_identical_text','all_views_identical','verifier_identical_input'].map(k=>t[k]+' / '+t.verifier_available)]));
 const t=tests[+$('contrast').value];
 const a=G[t.base],b=G[t.arm];
 const p=t.p_holm==null?'按第一阶段的故障选题，历史差异只描述这 15 题。':
 '双侧精确检验 p = '+num(t.p_exact,3)+'，两项同类比较经 Holm 校正后 p = '+num(t.p_holm,3)+'。';
 $('pairSummary').innerHTML='<div class="summaryRow">'+
 small('成功数',a.success+' → '+b.success,'差 '+pp(t.delta_sr))+
 small('新增 / 丢失',t.wins+' / '+t.losses,'共同成功 '+t.both_success+'，共同失败 '+t.both_fail)+
 small('规划中止',a.planner_end+' → '+b.planner_end,'未知区域中止 '+a.unknown_end+' → '+b.unknown_end)+
 small('碰撞',a.collisions+' → '+b.collisions,'SPL 变动 '+pp(t.delta_spl))+
 '</div><p>成功率差的 95% 自助区间为 '+signed(100*t.sr_ci[0])+' 至 '+signed(100*t.sr_ci[1])+' 个百分点。'+p+'</p>';
 const u=ids.map(i=>[i,row(t.base,i),row(t.arm,i)]);
 u.sort((a,b)=>(b[2].sr-b[1].sr)-(a[2].sr-a[1].sr)||a[0]-b[0]);
 $('pairDetail').innerHTML=table(['题目','结果','参照 · '+t.base,'对比 · '+t.arm,'未知拒绝次数','终距变化 (m)','路径变化 (m)'],u.map(([i,l,r])=>[
  '<button class="link" data-task="'+i+'" data-a="'+t.base+'" data-b="'+t.arm+'">'+esc(task(i))+'</button>',successfulChange(l,r),
  esc(reason(l)),esc(reason(r)),l.unknown_plans+' → '+r.unknown_plans,signed(r.dts-l.dts),signed(r.path_m-l.path_m)]));
}
function matrix(){
 const subset=$('subset').value,[title,get,note]=metrics[$('metric').value];
 let values=subset==='all'?ids:data.subsets.find(v=>v.subset===subset).episodes;
 $('matrix').innerHTML=table(['题目',...order.map(arm)],values.map(i=>[esc(task(i)),...order.map(k=>{
  const r=row(k,i);
  return '<button class="cell '+state(r)+'"'+guess(r,i)+' title="'+esc(task(i)+' · '+reason(r))+'">'+esc(get(r))+'</button>';
 })]));
 $('explainMetric').textContent=title+'　'+note+' 当前 '+values.length+' 道题。绿底为成功，黄底为进入后失败，灰底为未进入，红底为碰撞。';
}
function maps(){
 const filter=$('clearance').checked;
 $('clearanceColor').hidden=!filter;
 $('cellMaps').innerHTML=['F1','L1','F3','L3'].map(k=>{
  const g=data.grids[k],paths=['','','',''];
  [...g.cells].forEach((v,i)=>{paths[+v]+='M'+i%25+' '+Math.floor(i/25)+'h1v1h-1z'});
  const fill=['#e5ebef',filter?'#ecba73':'#8dcdbb','#8dcdbb','#253d4a'];
  const cells=paths.map((p,j)=>p?'<path d="'+p+'" fill="'+fill[j]+'"/>':'').join('');
  const edges=[[12.5,11.5],[11.5,12.5],[13.5,12.5],[12.5,13.5]].map(([x,y])=>
    '<circle cx="'+x+'" cy="'+y+'" r=".22" fill="white" stroke="#222" stroke-width=".08"/>').join('');
  return '<figure><p>'+arm(k)+'</p><svg role="img" aria-label="'+esc(labels[k])+' 第 37 题首次局部网格" viewBox="0 0 25 25">'+
   '<g shape-rendering="crispEdges">'+cells+'</g><circle cx="12.5" cy="12.5" r=".46" fill="none" stroke="#fff" stroke-width=".14"/>'+edges+
   '</svg><p>可走邻格 '+g.open_neighbors+' / 4 · 全图可走 '+fmt(g.known_cells)+' 格</p></figure>';
 }).join('');
}
function diagnosis(){
 const columns=(keys,headers,build)=>table(headers,keys.map(k=>[arm(k),...build(G[k])]));
 maps();$('clearance').onchange=maps;
 $('emptyTable').innerHTML=columns(['F1','L1','F3','L3'],['方案','主观察','空列表','四邻不通','空列表且四邻不通','其中净空不足','空列表且中心标为障碍'],
  g=>[g.grids_checked,g.empty_lists,g.isolated,g.empty_isolated,g.empty_clearance_block,g.empty_center_wall]);
 $('initialTable').innerHTML=table(['方案','主观察','有靠近候选','派发候选','选最大增益','选靠近方向','选远离方向','有近选远'],
   ['F1','L1','F3','L3'].map(k=>{const r=data.initial[k];return [arm(k),r.n,r.exists_closer,r.compared,r.highest_gain,r.chosen_closer,r.chosen_farther,r.candidate_gap]}));
 $('formatTable').innerHTML=columns(order,['方案','提议未通过','已写合法选点编号','只缺地标数组','其中含目标','两次只缺地标','格式终止回合'],
  g=>[g.invalid_replies,g.invalid_with_candidate,g.only_landmarks,g.only_landmarks_with_target,g.double_missing_landmarks,g.schema_ends]);
 $('matchTable').innerHTML=table(['对照','首次同选 / 可比较','首次目标确认不同','终局成败翻转','翻转且首次已分歧','分歧翻转题号'],
   data.agreement.map(x=>[x.a+' → '+x.b,x.same+' / '+x.applicable,x.verification_changed.length,x.flipped.length,x.flipped_and_changed.length,
    x.flipped_and_changed.map(i=>'<button class="link" data-task="'+i+'" data-a="'+x.a+'" data-b="'+x.b+'">#'+number(i)+'</button>').join(' ')||'—']));
 const codes=[['success','成功','#007868'],['planner','规划中止','#376f9f'],['limit','超限','#986221'],
              ['collision','碰撞','#b33338'],['wrong_stop','区外停止','#925487'],['other','其他','#687887']];
 $('outcomes').innerHTML='<div class="legend">'+codes.map(([key,label,c])=>'<span style="--marker:'+c+'">'+label+'</span>').join('')+'</div>'+
  order.map(k=>{
   const g=G[k],known=codes.slice(0,-1).map(x=>g.categories[x[0]]||0),counts=[...known,15-known.reduce((a,b)=>a+b,0)];
   return '<div class="outcome">'+arm(k)+'<div class="segment">'+codes.map(([,label,c],i)=>counts[i]?
     '<span style="flex:'+counts[i]+';background:'+c+'" title="'+label+' '+counts[i]+'">'+counts[i]+'</span>':'').join('')+'</div></div>';
  }).join('');
 $('endTable').innerHTML=columns(order,['方案','进入 / 15 ↑','进入未成功','区外停止','规划中止','其中未知','其中超时','其中超限','碰撞 ↓'],
  g=>[g.entered,g.missed,g.stopped_outside,g.planner_end,g.unknown_end,g.timeout_end,g.limit_end,g.collisions]);
 $('entryTable').innerHTML=table(['方案','未成功题号','无决策','未确认','仅接近','已复看','已发停止','另计稳定仍接近'],
   order.map(k=>{
    const g=G[k],ref=({P1:'F1',P3:'F3',F1:'L1',F3:'L3',L1:'F1',L3:'F3'})[k];
    const q=ids.filter(i=>row(k,i).osr&&!row(k,i).sr).map(i=>'<button class="link" data-task="'+i+'" data-a="'+k+'" data-b="'+ref+'">#'+number(i)+'</button>').join(' ');
    return [arm(k),q||'—',g.miss_no_decision,g.miss_no_confirmation,g.miss_approach_only,g.miss_recheck,g.miss_stop_issued,g.miss_stable_approach];
   }));
 $('planTable').innerHTML=columns(order,['方案','通过 / 请求','通过率 ↑','未知拒绝','未知占比','超时','样条超限','补看后通过 / 补看','跟踪偏差'],
  g=>[g.accepted_total+' / '+g.plans_total,pct(g.plan_rate),g.unknown_plans_total,pct(g.unknown_rate,2),g.timeouts,g.outside_limits,g.unknown_retry_pass+' / '+g.unknown_observe,g.tracking_faults]);
 $('sensorTable').innerHTML=columns(order,['方案','深度帧','融合帧 / 发布帧','确认点数','地图次数','仿真时间比','水平误差 (m) ↓','终点误差 (m) ↓'],
  g=>[fmt(g.depth_frames_total),g.published?fmt(g.fused)+' / '+fmt(g.published):'—',g.points_fused?fmt(g.points_fused):'—',g.map_resets_total,num(g.rtf,3),num(g.rms_xy_m,2),num(g.end_error_m,2)]);
 $('costTable').innerHTML=columns(order,['方案','均程 (m)','均时 (s)','新增 m²/m','重复率','首次选点率','补看','评分改选','总调用','合计 (元)'],
  g=>[num(g.path_m),num(g.wall_s,0),num(g.area_per_m,2),pct(g.repeat_rate),pct(g.first_pick_rate),g.look_total,g.score_changed_total,g.calls_total,num(g.cost_total,4)]);
 let ss={unknown:'未知区域中止',other_planning:'其他规划失败',initial_outside:'起点在范围外',initial_near:'起点已在范围内'};
 $('sensitivity').innerHTML='<p>下表均为成功题数。前两行按旧故障分层，后两行按规定起点分层，这两种划分有重叠。</p><div class="scroll">'+table(['子集','题数',...order.map(arm)],Object.keys(ss).map(k=>{
  const blocks=data.subsets.filter(s=>s.subset===k);
  return [ss[k],blocks[0].n,...order.map(a=>blocks.find(s=>s.arm===a).success)]
 }))+'</div><p class="note">'+esc(data.sensitivity)+'</p>';
}
function audit(){
 $('auditStats').innerHTML=card('正式成绩',V.verified+' / 60',fmt(V.samples)+' 个轨迹点，逐回合复算成功、路径、SPL 和碰撞。')+
  card('雷达与深度',fmt(V.fused)+' 帧',fmt(V.points)+' 个已确认帧内回波点。两个纯深度组没有雷达回执。')+
  card('模型回执',V.calls+' 次','计分回合逐条核对。另有 '+ops.extra_calls+' 次来自未完成的尝试。');
 $('smoke').innerHTML=data.repairs.map(s=>'<p>'+esc(s)+'</p>').join('');
 $('runStats').innerHTML=definition([
 ['任务与调度','60 条新成绩，'+ops.attempts+' 次启动，经历 '+(ops.attempts-60)+' 次未计分中断。三路实际重叠 '+num(ops.seconds_by_concurrency['3']/60,1)+' 分钟，正式队列历时 '+num(ops.hours,2)+' 小时。'],
 ['起点与采样','最大起点位置误差 '+num(V.max_initial_m,3)+' 米，航向误差 '+num(V.max_initial_deg,2)+'°，最大采样间隔 '+num(V.max_gap_s,3)+' 秒。'],
 ['预算复核','按机载里程计执行 200 米上限，按仿真实测路径复核。'+V.beyond_limit+' 回合至少一项超限，均保留在分母且成功记零。'],
 ['输入核对','四个任务视图，'+V.proposal_texts+' 条主提议与纠错文本已重建，另有 '+V.verification_calls+' 次目标复核。点云只进入规划，模型不接收目标位置和参考路径。'],
 ['本阶段模型费用',num(V.finished_cny,6)+' 元计分用量 + '+num(ops.extra_cny,6)+' 元未计分用量，共 '+num(ops.actual_cny,6)+' 元。'],
 ['累计模型费用',num(ops.previous_cny,6)+' 元历史用量 + 本次用量，共 '+num(ops.total_cny,6)+' 元。按用量估算，未计 GPU 费用，实际金额以服务商账单为准。'],
 ['飞行代码 SHA-256',V.revision]]);
 $('interruptTable').innerHTML=table(['方案','重启题数','其中成功','中断次数','起点检查后中断','设备丢失','中断分钟','三路占比'],
    ['F1','L1','F3','L3'].map(k=>{const x=G[k];return [arm(k),x.restarted_tasks,x.wins_after_restart,x.unscored,
      x.unscored_after_start,x.unscored_vk,num(x.unscored_seconds/60,1),pct(x.three_slot_fraction)];}));
 $('selection').innerHTML=table(['题目','选题层','A4','P1','P3','P1 与 P3 未知拒绝次数'],data.selection.map(x=>[esc(task(x.episode)),x.reason==='unknown_trajectory'?'未知空间':'其他规划',
  ...['A4','P1','P3'].map(k=>esc(x[k]==='success'?'成功':details[x[k]]||x[k])),x.unknown_P1_P3]));
 $('definitions').innerHTML=definition(Object.values(metrics).map(r=>[r[0],r[2]]));
}
function page(){
 const sections=['overview','pairs','route','diagnosis','audit'];
 let id=location.hash.slice(1);
 if(!sections.includes(id)) id='overview';
 for(const name of sections){
  $(name).hidden=name!==id;
  const link=document.querySelector('nav [href="#'+name+'"]');
  link.classList.toggle('active',name===id);
  if(name===id)link.setAttribute('aria-current','page');else link.removeAttribute('aria-current');
 }
 window.scrollTo(0,0);
}
function init(){
 $('contrast').innerHTML=tests.map((t,i)=>option(i,vs(t))).join('');
 $('metric').innerHTML=Object.keys(metrics).map(k=>option(k,metrics[k][0])).join('');
 $('task').innerHTML=ids.map(i=>option(i,task(i))).join('');
 for(const k of ['left','right','traceArm'])$(k).innerHTML=order.map(a=>option(a,a+' · '+labels[a])).join('');
 $('examples').innerHTML=data.cases.map(x=>'<button data-task="'+x.episode+'" data-a="'+x.a+'" data-b="'+x.b+'">'+esc(task(x.episode)+' · '+x.topic)+'</button>').join('');
 overview();compare();matrix();diagnosis();audit();
 const first=data.cases[0];setCase(first.episode,first.a,first.b);
 $('contrast').onchange=compare;
 $('metric').onchange=$('subset').onchange=matrix;
 $('export').onclick=exportFile;
 document.addEventListener('click',e=>{
  const b=e.target.closest('button[data-task]');
  if(!b)return;
  setCase(+b.dataset.task,b.dataset.a,b.dataset.b);
  if(location.hash!=='#route')location.hash='route';
  else $('plots').scrollIntoView({block:'center'});
 });
 window.addEventListener('hashchange',page);
 page();
}
