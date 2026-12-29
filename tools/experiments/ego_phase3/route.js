let plotState=null;
const linePoints=(a,fn)=>a.map(p=>fn(...p).map(x=>x.toFixed(2)).join(',')).join(' ');
function setCase(i,a,b){
 if(a===b)b=both(a,i).find(k=>k!==a);
 $('task').value=i;$('left').value=a;$('right').value=b;$('traceArm').value=b;
 const jobs=[row(a,i),row(b,i)];
 const bounds=[];
 const mark=data.cases.find(x=>x.episode===i&&x.a===a&&x.b===b);
 const subj=subjects[i],stepSelection=data.selection.find(r=>r.episode===i);
 const max=Math.max(...jobs.map(r=>Math.ceil(r.wall_s)));
 for(const t of subj.target)bounds.push([t[0]-20,t[1]-20],[t[0]+20,t[1]+20]);
 for(const r of jobs){
  for(const p of tracks[r.job_id])bounds.push(p.slice(1,3),p.slice(4,6));
 }
 const x=bounds.map(x=>x[0]),y=bounds.map(x=>x[1]);
 const cx=(Math.max(...x)+Math.min(...x))/2,cy=(Math.max(...y)+Math.min(...y))/2;
 const scale=Math.min(430/(Math.max(...x)-Math.min(...x)),275/(Math.max(...y)-Math.min(...y)));
 const place=(u,v)=>[250+(u-cx)*scale,171-(v-cy)*scale];
 const background='<defs><pattern id="grid-X" width="'+(10*scale)+'" height="'+(10*scale)+'" x="250" y="171" patternUnits="userSpaceOnUse"><path d="M0 '+10*scale+'V0H'+10*scale+'" stroke="#d6e3e8" fill="none" stroke-width="1"/></pattern></defs><rect width="500" height="350" fill="url(#grid-X)"/>'+
  '<path d="M25 54V26 l-5 8 m5 -8 l5 8" stroke="#355663" stroke-width="1.9" fill="none"/><text x="25" y="19" text-anchor="middle" font-size="13" font-weight="600" fill="#355663">北</text>'+
  '<g transform="translate(18 330)"><rect x="-4" y="-17" width="'+(10*scale+50)+'" height="28" fill="#ffffff" opacity=".93"/><path d="M0 -5 V0 H'+(10*scale)+' v-5" stroke="#355663" stroke-width="2" fill="none"/><text x="'+(10*scale+5)+'" y="2" font-size="13" fill="#355663">10 m</text></g>';
 plotState={jobs,place,background,scale,subj,max,i};
 $('progress').max=max;$('progress').value=max;
 $('caseWhy').innerHTML='<strong>'+esc(task(i))+' · '+esc(subj.name)+'</strong>　'+
  esc(stepSelection.reason==='unknown_trajectory'?'历史未知区域中止题':'历史规划故障题')+'，参考路径 '+num(subj.distance,0)+' 米。'+
  (mark?'<p>'+esc(mark.text)+'</p>':'<p>'+esc(labels[a])+'与'+esc(labels[b])+'的最近距离分别为 '+num(jobs[0].closest_m)+' 和 '+num(jobs[1].closest_m)+' 米。</p>');
 document.querySelectorAll('#examples button').forEach(e=>e.classList.toggle('selected',+e.dataset.task===i&&e.dataset.a===a&&e.dataset.b===b));
 const images=data.photos.filter(v=>v.episode===i&&(v.arm===a||v.arm===b));
 $('photos').hidden=!images.length;
 const choice=images.some(v=>v.aligned)?'取两组首次观察中相同编号的视图，方便对照动作分歧前的画面。两次独立采集，画面可能有差别。':'优先取最后一次目标复核通过时的对应视图，否则取最后一次决策的前视图。各组观察位置和时刻可不同。';
 $('photos').innerHTML=images.length?'<h2>当时模型看到的一帧</h2><p>'+choice+'</p><div class="thumbnails">'+images.map(v=>
 '<figure><img alt="'+esc(task(i)+' '+labels[v.arm]+'视图 '+v.view)+'" src="'+v.src+'"><figcaption>'+arm(v.arm)+'　'+esc(v.step)+' · 视图 '+v.view+'<br>'+
 num(v.when)+' 秒，距目标 '+num(v.distance)+' 米。'+(v.verified?'该视图通过目标复核。':v.aligned?'首次观察。':'最后一次决策。')+'</figcaption></figure>').join('')+'</div>':'';
 plot();decisions();
}
function clipPath(p,t){
 const v=p.filter(s=>s[0]<=t);
 if(!v.length)return [p[0]];
 if(v.length===p.length)return v;
 const a=v[v.length-1],b=p[v.length],u=(t-a[0])/(b[0]-a[0]);
 v.push(a.map((z,i)=>z+(b[i]-z)*u));return v;
}
function plot(){
 const {jobs,place,background,scale,subj,max} = plotState;
 const t=+$('progress').value;
 $('seconds').value=t+' / '+max+' 秒';
 $('plots').innerHTML=jobs.map((r,i)=>{
  const v=clipPath(tracks[r.job_id],t),pos=v[v.length-1],k=r.arm,c=colors[k];
  const first=place(...v[0].slice(1,3)),end=place(pos[1],pos[2]);
  const color=r.collision?'red':r.sr?'green':'orange';
  let s=background.replaceAll('grid-X','grid-'+i);
  for(const point of subj.target){
   const [x,y]=place(...point);
   if($('radius').checked) s+='<circle cx="'+x+'" cy="'+y+'" r="'+20*scale+'" stroke="#51ac91" stroke-width="1.4" fill="#bcecd5" fill-opacity=".37" stroke-dasharray="6 3"/>';
   s+='<circle cx="'+x+'" cy="'+y+'" r="6.5" fill="#fff" stroke="#007868" stroke-width="2.4"><title>目标位置，仅用于评测</title></circle><circle cx="'+x+'" cy="'+y+'" r="3.1" fill="#007868"/>';
  }
  if($('estimate').checked)s+='<polyline points="'+linePoints(v.map(p=>p.slice(4,6)),place)+'" stroke="#bf6328" stroke-dasharray="6 4" stroke-width="2.3" stroke-linejoin="round" fill="none"/>';
  s+='<polyline points="'+linePoints(v.map(p=>p.slice(1,3)),place)+'" stroke="'+c+'" stroke-width="3" fill="none" stroke-linejoin="round" stroke-linecap="round"/>';
  if($('surveys').checked)for(const z of data.steps.filter(x=>x.job_id===r.job_id&&x.capture_s<=t)){
   const [x,y]=place(...z.telemetry);
   s+='<circle cx="'+x+'" cy="'+y+'" r="3.6" fill="#fff" stroke="'+c+'" stroke-width="2"><title>第 '+(+z.step.slice(-3)+1)+' 次主观察，'+num(z.capture_s)+' 秒</title></circle>';
  }
  if($('rejections').checked)for(const z of data.rejected.filter(x=>x.job_id===r.job_id&&x.time_s<=t)){
   const [x,y]=place(...z.observer_enu);
   s+='<path transform="translate('+x+' '+y+')" d="M-5 -5L5 5M-5 5L5 -5" stroke="'+(z.reason==='unknown_trajectory'?'#bc3149':'#733893')+'" stroke-width="2.3"><title>'+esc(num(z.time_s)+' 秒 · '+(details[z.reason]||z.reason))+'</title></path>';
  }
  s+='<rect x="'+(first[0]-5)+'" y="'+(first[1]-5)+'" width="10" height="10" fill="#163244" stroke="white" stroke-width="1.2"/>';
  s+='<circle cx="'+end[0]+'" cy="'+end[1]+'" r="5.8" fill="'+(t>=r.wall_s?(r.sr?'#007953':'#b63848'):c)+'" stroke="#fff" stroke-width="2"/>';
  const dist=t>=r.wall_s?r.dts:Math.min(...subj.target.map(g=>Math.hypot(g[0]-pos[1],g[1]-pos[2],g[2]-pos[3])));
  return '<div class="plot"><div class="plotHead">'+arm(k)+' '+colorText('终局 · '+reason(r),color)+'</div>'+
  '<svg viewBox="0 0 500 350" role="img" aria-label="'+esc(labels[k]+' 轨迹')+'">'+s+'</svg><div class="plotFoot">'+
  '当前距目标约 <b>'+num(dist)+' m</b>　'+(t>=r.wall_s?'已结束':'第 '+t+' 秒')+'<br>全程 '+num(r.path_m)+' m　最近 '+num(r.closest_m)+' m　终距 '+num(r.dts)+' m<br>规划通过 '+r.accepted+'/'+r.plans+'　未知拒绝 '+r.unknown_plans+' 次　耗时 '+num(r.wall_s,0)+' s</div></div>';
 }).join('');
}
function decisions(){
 const r=row($('traceArm').value,plotState.i),seen=data.steps.filter(s=>s.job_id===r.job_id);
 const sources={score:'按评分排序',direct:'模型直接选点',approach:'接近目标',geometry:'几何回退',look:'补看',check:'目标复核',stop:'主动停止',halt:'终止',visit:'访问',none:'未发出动作'};
 const content=seen.map((s,i)=>{
  const scores=s.scores?Object.entries(s.scores).map(([letter,v])=>esc(letter)+' '+num(v,2)).join('　'):'—';
  const start=+s.capture_s;
  const proposalSite=(n,id)=>{
   const invalid=s.invalid_fields.find(x=>x.request===n);
   if(invalid)return (invalid.named_candidate?'已选点 · ':'')+(invalid.empty_landmarks_passes?'缺地标数组':'未通过校验');
   return esc(id||'无有效选点');
  };
  const initial=s.proposal_calls?proposalSite(1,s.first_site):'—';
  const proposal=initial+(s.retry?' → '+proposalSite(2,s.model_site):'');
  const confirmed=!s.issued?'—':s.verified?'通过'+(s.view!=null?' · 视图 '+s.view:''):'未确认';
  return [i+1,'<button class="link" data-sec="'+start+'">'+num(start)+' s</button>',s.n_choices,proposal,scores,
   s.proposal_calls?(s.proposal_target?'有':'无'):'—',confirmed,esc(sources[s.source]||s.source),esc(s.site||'—'),
   num(s.d0_m,2),num(s.predicted_range_m,2),num(s.previous_target_shift_m,2),
   s.plans,num(s.step_distance_m)+' m',signed(s.net_progress_m)+' m'];
 });
 $('decisions').innerHTML=table(['观察','定位','候选数','初选 → 纠错','独立评分','提议含目标','目标复核','动作来源','派发选点','真距 m','估距 m','两次确认差 m','规划次数','净位移','接近目标'],content)+
 '<p class="note">模型可先选探索点，再由独立复核确认目标并改为接近。箭头只在纠错时出现。回复含选点也可能未通过字段检查。真距只用于离线评测，估距按采集时的机载位置计算。控制器在发出动作时再次检查 12 米距离与 3.25 米连续确认门槛。净位移比较本次观察与下次观察或终局，接近目标为距离减少量，负数可能来自必要绕行。</p>';
}
for(const id of ['estimate','radius','rejections','surveys'])$(id).onchange=plot;
$('progress').oninput=plot;
$('reset').onclick=()=>{$('progress').value=plotState.max;plot()};
$('traceArm').onchange=decisions;
$('decisions').onclick=e=>{
 const el=e.target.closest('button[data-sec]');if(!el)return;
 const k=$('traceArm').value;
 if(!plotState.jobs.some(r=>r.arm===k))setCase(plotState.i,$('left').value,k);
 $('progress').value=Math.ceil(+el.dataset.sec);plot();$('plots').scrollIntoView({block:'center'});
};
$('task').onchange=()=>setCase(+$('task').value,$('left').value,$('right').value);
for(const side of ['left','right'])$(side).onchange=()=>{
 let l=$('left').value,r=$('right').value;
 if(l===r){
  if(side==='left')r=plotState.jobs[0].arm;
  else l=plotState.jobs[1].arm;
 }
 setCase(+$('task').value,l,r);
};
for(const [id,d] of [['prev',-1],['next',1]])$(id).onclick=()=>{
 const x=(ids.indexOf(+$('task').value)+d+ids.length)%ids.length;
 setCase(ids[x],$('left').value,$('right').value);
};
init();
