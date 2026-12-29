"use strict";
const $=id=>document.getElementById(id);
const d=JSON.parse($('records').textContent),pre=d.preliminary;
const names={F3:"P3 修复版",L1:"P1 修复加雷达",P3:"原 P3",P1:"原 P1"};
const roles={F3:"评分决策 · 深度",L1:"纠错重试 · 深度与雷达",P3:"第一阶段 · 评分决策",P1:"第一阶段 · 纠错重试"};
const fates={stop:"成功停止",no_site:"未选出航点",outside_20m:"停在范围外",unknown_trajectory:"轨迹穿越未知区",planner_timeout:"规划超时",spline_outside_limits:"轨迹超出约束",invalid_or_occupied_goal:"航点无效或被占用",distance_limit:"用完里程",schema_failure:"回复无效",collision:"发生碰撞",tracking_divergence:"轨迹跟踪偏离",occupied_trajectory:"轨迹被占用",wall_limit:"用完时间",call_limit:"用完调用额度",survey_limit:"观察次数耗尽",observation_limit:"用完观察次数",over_budget_stop:"超限后停止",repeat_limit:"重复访问超限",decision_timeout:"决策超时",unsettled:"未稳定抵达",planner_exhausted:"规划未通过"};
const verbs={visit:"前往",approach:"接近",stop:"停止",check:"复核",look:"补看",halt:"终止",none:"未发出"};
const sources={direct:"模型选点",score:"评分排序",geometry:"几何回退",approach:"接近目标",look:"补充观察",check:"目标复核",stop:"停止",none:"未发出",halt:"终止",policy:"策略接管"};
const subjects={FoodCart:"餐车",Human:"人",FlowerPot:"花盆",Table:"桌子",Chair:"椅子",Pig:"猪",GlobeSculpture:"地球仪雕塑",Dumpster:"垃圾箱",CoolerBox:"保温箱",Surfboard:"冲浪板",LookingStand:"观景台",SwimRing:"游泳圈",StatueDeer:"鹿雕像",RecycleBin:"回收箱",Sign:"标牌",FruitCrate:"水果箱",Umbrella:"伞",JunkPile:"杂物堆",BarberPole:"理发店灯柱",StreetSign:"路牌",Flag:"旗帜",HandTruck:"手推车",InflatableMattress:"充气床",PicnicTable:"野餐桌",LogBench:"原木长凳",Penguin:"企鹅",BasketballHoop:"篮球架",PicnicBlanket:"野餐毯",SatelliteDish:"卫星天线"};
Object.assign(subjects,{CardboardBoxes:"纸箱",Awning:"遮阳篷",Boat:"船",BottleDisplay:"瓶装陈列架",TrashCan:"垃圾桶",EggBasket:"鸡蛋篮",PubSign:"酒馆招牌",PosterPillar:"海报柱",ShipwrightSign:"造船厂招牌",Tarp:"篷布",TennisNet:"网球网"});
Object.assign(fates,{stale_map_or_session:"地图或会话已过期",time_limit:"时间用尽",step_limit:"达到步数上限",occupied_goal:"航点被占用"});
let group="new36",a=pre?"P3":"F3",b=pre?"P1":"L1",id=0,handle=0,visible=[];
const color=["#00726d","#a54b19"];
const dict=Object.fromEntries(d.rows.map(r=>[r.job_id,r]));
const num=(x,n=1)=>x==null||!isFinite(x)?"—":Number(x).toFixed(n);
const pc=(x,n=1)=>x==null?"—":num(100*x,n)+"%";
const delta=(x)=> (x>0?"+":"")+num(100*x,2)+" 个百分点";
const number=i=>String(i).padStart(2,"0");
const esc=x=>String(x==null?"—":x).replace(/[&<>"']/g,c=>({"&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;","'":"&#39;"}[c]));
const rFor=(arm,i)=>dict[arm+"-"+number(i)];
const name=i=>subjects[d.subjects[i].name]||d.subjects[i].name;
const reason=r=>r.sr?"成功":(fates[r.detail]||r.detail||r.reason);
const outcome=r=>({empty_list:"无候选点",uncertain:"声明不确定",low_score:"候选评分过低"}[r.no_site_origin]||reason(r));
const timefmt=seconds=>Math.floor(seconds/60)+"′"+number(Math.floor(seconds%60))+"″";
const opt=(v,label)=>'<option value="'+esc(v)+'">'+esc(label)+'</option>';
const list=(heads,rows)=>'<table><thead><tr>'+heads.map(x=>'<th>'+x+'</th>').join("")+'</tr></thead><tbody>'+rows.map(r=>'<tr>'+r.map(x=>'<td>'+x+'</td>').join("")+'</tr>').join("")+'</tbody></table>';
const pair=i=>[rFor(a,i),rFor(b,i)];
const kind=([x,y])=>x.sr?(y.sr?"both":"left"):(y.sr?"right":"neither");
const mini=items=>'<div class="mini">'+items.map(([label,v])=>'<div><small>'+esc(label)+'</small><b>'+esc(v)+'</b></div>').join("")+'</div>';
const badge=(cls,t)=>'<span><i class="'+cls+'"></i>'+esc(t)+'</span>';
const jobButton=i=>'<button class="textbtn" type="button" data-id="'+i+'">'+number(i)+'</button>';
const hard=new Set(d.scopes.old15);
const clickTask=(i,jump=true)=>{id=i;stop();renderMatrix();route();if(jump)$("routes").scrollIntoView()};
const sets={new36:pre?"待测 36 题":"新增 36 题",old15:"旧 15 题",mixed51:"合计 51 题"};
const allKeys=()=>Object.keys(d.groups[group]).sort((x,y)=>Object.keys(names).indexOf(x)-Object.keys(names).indexOf(y));
const isNew=(r)=>r.period===4;
const periodLabel=r=>r.period===4?"第四阶段 · 允许省略地标":r.period===3?"第三阶段 · 地标必填":"第一阶段 · 地标必填";
$("eyebrow").textContent="UAV-ON   /   AIRSIM   /   CABINLAKE    ·    "+(pre?"历史数据复核":"第四阶段");
$("heading").textContent=pre?"补测前，先看同一批任务的原始表现":"修复规划后，哪些任务飞到了目标？";
$("subtitle").textContent=pre?"这里只展示已完成的第一阶段和第三阶段。新增 36 题尚未计入。可切换到旧 15 题，查看修复后的两种方案。":"P3 修复版用候选点评分和深度相机，P1 修复加雷达用纠错重试，并把激光点云送进局部规划。两者都运行修复版 EGO。";
function modes(){
 $("scopes").innerHTML=Object.entries(sets).map(([key,v])=>'<button data-scope="'+key+'" type="button" aria-pressed="'+(key===group)+'" class="'+(key===group?"active":"")+'">'+v+'</button>').join("");
 const copy=pre?{new36:"这 36 题的修复版正在等待补测。当前对比两种第一阶段方案。",old15:"这批任务是上轮按规划困难筛选的 15 题，四组记录均使用严格校验。",mixed51:"这里的 51 题只有原 P1 和原 P3。修复版尚未形成完整覆盖。"}:
 {new36:"本轮主比较。同一批 36 题各飞一次，修复版两组均允许省略 landmarks。旧 P1、P3 按第一阶段原始记录对照。",old15:"第三阶段的 15 题来自第一阶段规划困难样本，沿用地标必填规则，不能代表全场景。",mixed51:"混合版本汇总。修复组复用严格校验 15 题，另加允许省略地标的 36 题。原 P1 和原 P3 均为第一阶段的完整 51 题。"};
 $("scopeNote").textContent=copy[group];
 for(const side of ["left","right"])$(side).innerHTML=allKeys().map(k=>opt(k,names[k])).join("");
 $("left").value=a;$("right").value=b;
}
function setScope(key){
 group=key;const keys=allKeys();
 if(pre||!keys.includes(a)||!keys.includes(b)){[a,b]=keys}
 reset();
}
function reset(){
 stop();modes();$("filter").value="all";
 const ids=d.scopes[group];
 const focus=ids.find(i=>kind(pair(i))==="left"||kind(pair(i))==="right");
 id=focus??ids[0];overall();renderMatrix();route();diagnosis();
}
function parentsForScope(){
 const tests=d.tests.filter(t=>t.phase===group&&((t.base==="P3"&&t.arm==="F3")||(t.base==="P1"&&t.arm==="L1")));
 const box=$("parents");
 box.hidden=tests.length!==2;
 if(box.hidden){box.innerHTML="";return}
 const gs=d.groups[group];
 function link(t,key,count){
  return count?'<button type="button" data-change="'+key+'" data-arm="'+t.arm+'" class="textbtn" aria-label="'+names[t.arm]+(key==="left"?"由胜转败":"由败转胜")+count+' 题">'+count+' 题</button>':"0 题";
 }
 box.innerHTML='<h3>比第一阶段多做对了几题？</h3><div class="scroll">'+list(["同题对照","成功数","净变化","维持成功","由败转胜","由胜转败","规划终止"],tests.map(t=>{
  const p=gs[t.base],q=gs[t.arm],change=q.success-p.success;
  return [names[t.base]+" → "+names[t.arm],p.success+" → "+q.success,(change>0?"+":"")+change+" 题",t.both_success+" 题",link(t,"right",t.wins),link(t,"left",t.losses),p.planner_end+" → "+q.planner_end];
 }))+'</div><p class="muted">点击变化题数，左侧切到原方案，右侧切到修复组，只列出对应的题目。每个配置每题只飞一次，跨阶段变化可能同时受到规划、传感器、回复校验和采样波动影响。</p>';
}
function overall(){
 parentsForScope();
 const ids=d.scopes[group], gs=d.groups[group], x=gs[a], y=gs[b];
 $("score").innerHTML=[a,b].map((arm,j)=>{
  const g=gs[arm];
  return '<div class="card score '+(j?'r':'l')+'"><div class="who"><b>'+esc(names[arm])+'</b><small>'+esc(roles[arm])+'</small></div><div class="totals"><span class="big">'+pc(g.sr)+'</span><strong>'+g.success+' / '+g.n+' 成功</strong></div><div class="track"><span style="width:'+pc(g.sr,3)+'"></span></div>'+
  mini([["SPL ↑",pc(g.spl)],["曾进圈 ↑",g.entered+" 题"],["碰撞 ↓",g.collisions+" 次"],["均程",num(g.path_m)+" m"]])+'</div>';
 }).join("");
 const counts={left:0,both:0,right:0,neither:0};
 ids.forEach(i=>counts[kind(pair(i))]++);
 const diff=counts.right-counts.left;
 const primary=group==="new36"&&!pre&&[a,b].every(k=>["F3","L1"].includes(k));
 const test=d.tests.find(t=>t.primary);
 let proof=primary&&test?"精确配对检验 p = "+num(test.p_exact,3)+"。"+(test.p_exact>=.05?"本次差异不足以证明一方稳定占优。":"本次样本存在配对差异，建议复测稳定性。"):"同题配对的描述性差值。每个配置只飞一次。";
 const desc={left:"左侧独赢",right:"右侧独赢",both:"共同成功",neither:"共同失败"};
 $("bridge").innerHTML='<div><h3>'+(diff===0?"成功数持平":esc(names[diff>0?b:a])+" 多成功 "+Math.abs(diff)+" 题")+'</h3><p>右侧减左侧，成功率 '+delta(y.sr-x.sr)+'，SPL '+delta(y.spl-x.spl)+'。</p><p class="muted">'+proof+'</p></div><div><b>配对结果 · '+ids.length+' 题</b><div class="strip">'+Object.keys(counts).map(k=>'<span class="'+k+'" style="flex:'+counts[k]+'"></span>').join("")+'</div><div class="legend">'+Object.entries(counts).map(([k,v])=>badge(k,desc[k]+" "+v)).join("")+'</div></div>';
 const fields=[
 ["成功率 ↑","sr",pc],["SPL ↑","spl",pc],["进入率 ↑","osr",pc],["进圈未成功 ↓","missed"],["碰撞 ↓","collisions"],["规划终止 ↓","planner_end"],["用完里程","distance_end_total"],["规划请求数","plans_total"],["通过的规划请求","accepted_total"],["未知区拒绝次数","unknown_plans_total"],["无候选观察","no_options_total"],["首次有效选点率 ↑","first_pick_rate",pc],["最终有效选点率 ↑","final_pick_rate",pc],["纠错重试次数","retry_total"],["纠错后回复有效率 ↑","retry_rate",pc],["模型直接选点移动","direct_motion_total"],["按评分移动","rank_motion_total"],["主动补看","look_total"],["重复访问率 ↓","repeat_rate",pc],["覆盖增益 m²/m ↑","area_per_m",num],["平均里程 m","path_m",num],["平均飞行耗时 s","wall_s",num],["模型调用","calls_total"],["计分回合 API 费用 ¥","cost_total",v=>num(v,4)]];
 $("more").innerHTML=list(["指标",names[a],names[b]],fields.map(([label,k,f])=>[label,...[x,y].map(g=>g[k]==null?"—":f?f(g[k]):g[k])]));
}
function renderMatrix(){
 const mode=$("filter").value, ids=d.scopes[group];
 visible=ids.filter(i=>{
   const p=pair(i),k=kind(p);
   return mode==="all"||mode===k||(mode==="change"&&["left","right"].includes(k))||(mode==="inside"&&p.some(r=>r.missed))||(mode==="plan"&&p.some(r=>r.planner_end))||(mode==="relief"&&p.some(r=>isNew(r)&&r.changed_receipts));
 });
 $("cells").innerHTML=visible.map(i=>'<button class="cell '+kind(pair(i))+(id===i?" chosen":"")+'" aria-label="'+esc(number(i)+" "+name(i)+"，"+pair(i).map(reason).join("，"))+'" title="'+esc(name(i)+" · "+pair(i).map(reason).join(" / "))+'" type="button" data-id="'+i+'">'+number(i)+'</button>').join("");
 $("count").textContent=visible.length+" / "+ids.length+" 题"+(visible.length?"":"，本筛选没有匹配任务");
 $("episodes").innerHTML=list(["编号","目标",names[a],names[b],"左侧 SPL","右侧 SPL","左侧路径 m","右侧路径 m"],visible.map(i=>{const p=pair(i);return [jobButton(i),esc(name(i)),...p.map(x=>esc(outcome(x))),...p.map(x=>pc(x.spl)),...p.map(x=>num(x.path_m))]}));
 $("task").innerHTML=ids.map(i=>opt(i,number(i)+" · "+name(i))).join("");$("task").value=id;
 const samples=d.cases.slice();
 if(d.highlights?.[49]&&!samples.some(c=>c.episode===49))samples.push({episode:49,label:"无候选时接近目标"});
 $("cases").innerHTML=samples.filter(c=>ids.includes(c.episode)).map(c=>'<button data-id="'+c.episode+'" type="button" class="'+(id===c.episode?"active":"")+'">'+number(c.episode)+"　"+esc(c.label)+'</button>').join("");
}
let paths=[], frame=null;
function delta3(v,target){return Math.hypot(v[1]-target[0],v[2]-target[1],v[3]-target[2])}
function pointAt(path,t){
 const k=path.findIndex(v=>v[0]>t);
 if(k<0)return path[path.length-1];
 if(k===0)return path[0];
 const v=path[k-1], w=path[k],q=(t-v[0])/(w[0]-v[0]);
 return v.map((z,i)=>z+(w[i]-z)*q);
}
// Local visual map at the time of the proposal. Never infer full-scene reachability.
function inspectGrid(observations){
 const box=$("localGrid");
 const entries=observations.map(({s,r})=>({s,r,v:d.grids[r.job_id+":"+s.step]})).filter(x=>x.v);
 box.hidden=!entries.length;
 box.innerHTML="";
 if(!entries.length)return;
 box.innerHTML='<h3>没有候选点时，第一步能往哪里走？</h3><div class="grid-inspect"><svg id="patch" viewBox="0 0 250 250" role="img"></svg><div><label>选择一次候选点为空的观察<select id="gridStep">'+entries.map(({r,s},i)=>opt(i,names[r.arm]+" · "+s.step.slice(-3)+" · "+timefmt(s.capture_s))).join("")+'</select></label><b id="gridFact"></b><div class="legend">'+["未知","已标记但不可走","可通行","视觉障碍"].map((label,i)=>badge("map"+i,label)).join("")+'</div><p>圆点是无人机，方框圈出上下左右四个邻格。上北下南，每格 0.5 米。候选生成器只能经可通行的邻格向外搜索。</p><p id="gridWhy" class="muted"></p><p class="muted">只显示上层视觉地图的中心 25 × 25 格。EGO 使用单独的三维局部地图。</p><button type="button" id="gridTime">定位到拍摄时刻</button></div></div>';
 const field=$("gridStep");
 function show(){
   const {v,s}=entries[+field.value];
   const paths=["","","",""];
   for(let i=0;i<v.cells.length;i++)paths[+v.cells[i]]+="M"+(i%25)*10+" "+Math.floor(i/25)*10+"h10v10h-10z";
   const label="第一步有 "+v.open_neighbors+" / 4 个方向可走";
   const svg=$("patch");
   svg.setAttribute("aria-label",label);
   svg.innerHTML=paths.map((p,i)=>p?'<path stroke="#fff" stroke-opacity=".42" stroke-width=".5" fill="'+["#e1e8ec","#fac58a","#6dc8b9","#203a4e"][i]+'" d="'+p+'"/>':"").join("")+
    '<path d="M120 110h10v10h-10zM110 120h10v10h-10zM130 120h10v10h-10zM120 130h10v10h-10z" stroke="#843050" stroke-width="1.8" fill="none"/><circle cx="125" cy="125" r="4.5" stroke="white" stroke-width="1.5" fill="#843050"/>';
   $("gridFact").textContent=label;
   $("gridWhy").textContent=v.blocked_origin?(v.all_neighbor_flags?"四个邻格均已标记，但都未达到距障碍至少 7 格的净空条件。搜索无法离开中心。":"四个邻格都不可走，至少一个邻格缺少覆盖标记。搜索无法离开中心。"):"第一步存在通路。还需结合后续连通性、候选距离、历史访问和观察收益检查空列表原因。";
   $("gridTime").onclick=()=>{stop();$("time").value=s.capture_s;paint();$("routes").scrollIntoView()};
 }
 field.onchange=show;show();
}
function route(){
 stop();const rows=pair(id),subject=d.subjects[id],target=subject.target[0];
 $("routeTitle").textContent=number(id)+"　"+name(id)+" · "+subject.name;
 const note=[a,b].every(k=>["F3","L1"].includes(k))&&d.highlights?.[id];
 $("caseNote").hidden=!note;
 $("caseNote").textContent=note||"";
 $("task").value=id;
 paths=rows.map(r=>d.tracks[r.job_id]);
 const bounds=paths.flat().map(p=>p.slice(1,3));
 if($("est").checked)paths.flat().forEach(p=>bounds.push(p.slice(4,6)));
 bounds.push([target[0]-20,target[1]-20],[target[0]+20,target[1]+20]);
 const ext=i=>[Math.min(...bounds.map(p=>p[i])),Math.max(...bounds.map(p=>p[i]))];
 const [x0,x1]=ext(0),[y0,y1]=ext(1),scale=Math.min(534/(x1-x0),318/(y1-y0));
 const map=(x,y)=>[300+(x-(x1+x0)/2)*scale,191-(y-(y1+y0)/2)*scale];
 const wall=Math.max(1,...paths.map(p=>p[p.length-1][0]));
 const top=Math.max(25,...paths.flat().map(p=>delta3(p,target)))*1.08;
 frame={map,wall,scale,target,top};
 $("time").max=Math.ceil(wall*10)/10;$("time").value=$("time").max;
 $("trackLegend").innerHTML=badge("left",names[a])+badge("right",names[b])+badge("both","目标 · 半径 20 m");
 const details=rows.map((r,j)=>'<div class="light-'+(j?'r':'l')+'"><div class="who"><h3 class="'+(j?"r":"l")+'">'+esc(names[r.arm])+'</h3><b>'+esc(outcome(r))+'</b></div><small>'+periodLabel(r)+'</small>'+
 mini([["最近距离",num(r.closest_m)+" m"],["终点距离",num(r.dts)+" m"],["SPL",pc(r.spl)],["路径",num(r.path_m)+" m"],["未知区拒绝",r.unknown_plans+" 次"],["模型调用",r.vlm_calls+" 次"]])+
 '<p>'+esc(r.start_inside?"起点已在评测区。":r.osr?"飞行中曾进入评测区。":"全程未进入评测区。")+(r.detail==="distance_limit"&&r.odometry_path_m!=null?"里程计累计 "+num(r.odometry_path_m)+" m。":r.over?"触及预算上限。":"")+'</p><p class="muted" id="current'+j+'"></p></div>').join("");
 $("readout").innerHTML=details+'<p class="muted">俯视图的圆为水平投影。评测使用三维距离，垂直方向也影响判定。两次飞行按各自起飞后的计分时间对齐。</p>';
 const selected=rows.flatMap((r,j)=>(d.steps[r.job_id]||[]).map(s=>({s,j,r}))).sort((x,y)=>x.s.capture_s-y.s.capture_s);
 inspectGrid(selected);
 $("decisionTable").innerHTML=list(["时间","方案","观察点","航点数","模型选点","最高分","声明不确定","实际来源","实际动作","已移动","距目标","复核通过","选点请求"],selected.map(({s,j,r})=>{
   let site=s.model_site||"—";
   const val=(s.scores||{})[site];if(val!=null)site+=" · "+num(val,2);
   return ['<button type="button" class="textbtn" data-sec="'+s.capture_s+'">'+timefmt(s.capture_s)+'</button>', '<b class="'+(j?"r":"l")+'">'+names[r.arm]+'</b>',esc(s.step.slice(-3)),s.n_choices,esc(site),num(s.max_score,2),s.uncertain==null?"—":s.uncertain?"是":"否",esc(sources[s.source]||s.source),esc(!s.issued?"未发出":(verbs[s.action]||s.action)+(s.site?" "+s.site:"")),s.moved?"是":"—",num(s.d0_m)+" m",s.verified?"是":"—",s.proposal_calls];
 }));
 $("photos").innerHTML=d.photos.filter(p=>p.episode===id&&(p.arm===a||p.arm===b)).map(p=>'<figure class="card"><img alt="该回合保存的 AirSim 单视角画面" src="'+p.src+'"><figcaption>'+esc(names[p.arm])+" · "+esc(p.step)+" · 视角 "+p.view+" · "+timefmt(p.when)+(p.verified?" · 目标复核通过":" · 观察画面")+'</figcaption></figure>').join("");
 paint();
}
function paint(){
 const t=+$("time").value,{map,wall,scale,target,top}=frame;
 const digits=v=>v.map(x=>+x.toFixed(2)).join(",");
 const pos=(point,k=1)=>digits(map(point[k],point[k+1]));
 const [tx,ty]=map(target[0],target[1]);
 const line=(points,c,width,dash="",opacity=1)=>'<polyline points="'+points+'" fill="none" stroke="'+c+'" stroke-linecap="round" stroke-linejoin="round" opacity="'+opacity+'" stroke-width="'+width+'" stroke-dasharray="'+dash+'"/>';
 const stroke=(x1,y1,x2,y2,c="#becfd4",w=1,dash="")=>line(x1+","+y1+" "+x2+","+y2,c,w,dash);
 const mark=(x,y,text,anchor="start")=>'<text x="'+x+'" y="'+y+'" text-anchor="'+anchor+'">'+esc(text)+'</text>';
 let content='<defs><pattern id="tiles" width="'+scale*10+'" height="'+scale*10+'" patternUnits="userSpaceOnUse"><path stroke="#dbe6e9" d="M0 '+scale*10+' V0 H'+scale*10+'" fill="none"/></pattern></defs><rect width="600" height="390" fill="url(#tiles)"/><circle cx="'+tx+'" cy="'+ty+'" r="'+20*scale+'" fill="#44538a13" stroke="#596896" stroke-width="1.5" stroke-dasharray="6 5"/><path d="M-6 0H6M0 -6V6" stroke="#313d78" stroke-width="3" transform="translate('+tx+' '+ty+')"/>';
 const ruler=scale*10<37?20:10;
 content+=mark(24,23,"北","middle")+line("18,43 24,30 30,43","#42606d",2)+stroke(24,31,24,57,"#42606d",2)+stroke(18,365,18+scale*ruler,365,"#42606d",2.6)+mark(26+scale*ruler,369,ruler+" m");
 const px=u=>58+u/wall*800,py=dist=>192-151*dist/top;
 let height='<rect x="58" y="'+py(20)+'" width="800" height="'+(192-py(20))+'" fill="#eaf2fa"/>';
 for(const v of [0,20,Math.ceil(top/10)*10]){
   height+=stroke(58,py(v),858,py(v),v===20?"#8392af":"#d7e4e7",1,v===20?"6 4":"")+mark(49,py(v)+5,v+" m","end");
 }
 [0,.25,.5,.75,1].forEach(v=>{height+=mark(px(v*wall),217,timefmt(v*wall),"middle")});
 const layers=[];
 paths.forEach((path,j)=>{
   const point=pointAt(path,t), trace=path.filter(p=>p[0]<t).concat([point]),c=color[j];
   const [x,y]=map(point[1],point[2]),start=map(path[0][1],path[0][2]);
   content+=line(path.map(p=>pos(p)).join(" "),c,2,"",.16);
   if($("est").checked)content+=line(trace.map(p=>pos(p,4)).join(" "),c,1.9,"5 5",.65);
   content+=line(trace.map(p=>pos(p)).join(" "),c,3.3);
   layers.push('<rect x="'+(start[0]-4)+'" y="'+(start[1]-4)+'" width="8" height="8" stroke="'+c+'" fill="white" stroke-width="2"/><circle cx="'+x+'" cy="'+y+'" r="5.3" stroke="white" stroke-width="1.8" fill="'+c+'"/>');
   height+=line(path.map(p=>digits([px(p[0]),py(delta3(p,target))])).join(" "),c,2.8);
   height+='<circle cx="'+px(point[0])+'" cy="'+py(delta3(point,target))+'" r="5" stroke="white" stroke-width="1.5" fill="'+c+'"/>';
   $("current"+j).textContent=(t>=point[0]+.05||t>=path[path.length-1][0]?"已结束":"当前")+" · 距目标 "+num(delta3(point,target))+" m · 地图 Z "+num(point[3])+" m";
 });
 height+=stroke(px(Math.min(wall,t)),30,px(Math.min(wall,t)),192,"#627d86",1.5,"4 3");
 $("plot").innerHTML='<svg role="img" aria-label="真实飞行路径俯视图，方框为起点，实心圆为当前点，十字为目标" viewBox="0 0 600 390">'+content+layers.join("")+mark(579,370,"□ 起点　● 当前　＋ 目标","end")+'</svg>';
 $("height").innerHTML='<h3>飞行中与目标的三维距离</h3><p class="muted">下方浅色区域为评测范围。时间轴与上方轨迹联动，提前结束的轨迹停在最后一个采样点。</p><svg role="img" aria-label="与目标的距离随时间变化" viewBox="0 0 919 231">'+height+'</svg>';
 $("timeLabel").value=timefmt(t)+" / "+timefmt(wall);
}
function stop(){if(handle)cancelAnimationFrame(handle);handle=0;$("play").textContent="播放"}
function play(){
 if(handle){stop();return}
 const el=$("time"),max=+el.max;
 if(+el.value>=max)el.value=0;
 const begun=performance.now(),initial=+el.value;
 function tick(now){
  el.value=Math.min(max,initial+(now-begun)*max/13000);
  paint();if(+el.value<max)handle=requestAnimationFrame(tick);else stop();
 }
 $("play").textContent="暂停";handle=requestAnimationFrame(tick);
}
function diagnosis(){
 const ids=d.scopes[group], gs=d.groups[group];
 const words=pre?"历史原始回执已逐条复核，尚未纳入第四阶段飞行结果。":"宽松校验只作用于第四阶段新请求。模型仍被要求返回 landmarks，省略时内部补空列表。显式返回错误类型仍然需要纠正。";
 let summary='<h3>回复格式 ≠ 实际移动 ≠ 成功</h3><p>'+words+'</p>';
 if(!pre){
   const live=["F3","L1"].map(k=>d.groups.new36[k]);
   summary+='<div class="scroll">'+list(["第四阶段 · 36 题","选点及重试","新通过","涉及任务","关联到动作","其中直接移动","评分移动"],live.map(v=>[names[v.arm],v.schema.requests,v.schema.newly_valid,v.schema.cases,v.schema.linked,v.schema.model_move,v.schema.score_move]))+'</div>';
   const changes=d.changes.filter(x=>x.period===4&&x.changed);
   summary+='<p class="muted">同一条回复分别执行两种校验。“新通过”只计旧规则会拒绝而新规则通过的回复。关联到动作包含目标复核、补看等动作。无法由此推算旧规则重试后是否成功。</p>';
   if(changes.length)summary+='<details><summary>查看新通过的原始请求所在步骤</summary><div class="scroll">'+list(["任务","方案","观察点","请求顺序","有目标框","实际动作","终局"],changes.map(x=>[jobButton(x.episode),names[x.arm],esc(x.step),x.request,x.has_target?"是":"否",esc(verbs[x.action]||x.action||"未发出"),esc(reason(dict[x.job_id]))]))+'</div></details>';
 }
 const label={P1:"原 P1",P3:"原 P3",F1:"P1 修复版",F3:"P3 修复版",L1:"P1 修复加雷达",L3:"P3 修复加雷达"};
 summary+='<p><b>历史校验</b>　725 条旧选点回复里，18 条只缺地标列表，均来自 P1 系列。第一阶段的 08、14 和第三阶段 P1 修复加雷达的 02，都在同一步连续两次缺这个字段，最终因格式失败。新规则会让这三处首答进入目标复核。</p><details><summary>展开按方案复核的历史回执</summary><div class="scroll">'+list(["阶段","方案","回复数","旧规则通过","新规则通过","多通过","涉及回合"],d.parent.map(x=>[x.period,label[x.arm],x.requests,x.old_valid,x.new_valid,x.newly_valid,x.cases]))+'</div></details>';
 $("schema").innerHTML=summary;
 const all=[a,b].map(k=>d.rows.filter(r=>ids.includes(r.episode)&&r.arm===k&&!r.sr));
 const causes=Array.from(new Set(all.flat().map(reason))).sort((u,v)=>all.flat().filter(r=>reason(r)===v).length-all.flat().filter(r=>reason(r)===u).length);
 $("fates").innerHTML='<h3>当前所选 '+ids.length+' 题 · 每个失败回合只计最终原因</h3><div class="scroll">'+list(["原因",names[a],names[b]],causes.map(k=>[esc(k),...all.map(rows=>rows.filter(r=>reason(r)===k).length)]))+'</div><p class="muted">规划中途出现过未知区拒绝，后续仍有机会恢复。200 米限制累计航程。飞行控制按机载里程计判断，评测按仿真真实轨迹复算，因此路径列有时会超过 200 米。</p>';
 if(gs[a].no_site_origins&&gs[b].no_site_origins){
   $("fates").innerHTML+='<h3 style="margin-top:20px">无选点终止时，模型看到了什么</h3><div class="scroll">'+list(["末次提议状态",names[a],names[b]],
    [["候选列表为空","empty_list"],["有候选但声明不确定","uncertain"],["其余最高分低于 0.4","low_score"],["其他","other"],["未提议","no_proposal"]].map(([label,k])=>[label,gs[a].no_site_origins[k]||0,gs[b].no_site_origins[k]||0]))+'</div><p class="muted">模型给出编号后，P3 还会检查评分和不确定性。各行互斥，先检查候选是否为空，再看不确定标志，最后看最高分。</p>';
 }
 const gridIds=ids.filter(i=>pair(i).some(r=>(d.steps[r.job_id]||[]).some(s=>d.grids[r.job_id+":"+s.step])));
 if(gridIds.length){
  const entries=gridIds.flatMap(i=>pair(i).flatMap(r=>(d.steps[r.job_id]||[]).map(s=>d.grids[r.job_id+":"+s.step]).filter(Boolean)));
  $("fates").innerHTML+='<h3 style="margin-top:20px">哪些任务连第一步也走不出去？</h3><p>当前所选方案中，第四阶段有 '+entries.length+' 次观察没有候选航点，其中 '+entries.filter(x=>x.blocked_origin).length+' 次在当前位置周围找不到可通行邻格。计数包括补看，同一回合可能出现多次。点题号查看当时的视觉地图。</p><div class="grid-links" id="gridLinks">'+gridIds.map(jobButton).join("")+'</div>';
 }
 const lidar=gs.L1;
 $("lidar").innerHTML='<h3>雷达在哪里起作用</h3><p>激光点云与深度图一起更新 EGO 的局部障碍地图，影响轨迹碰撞检查和重规划。上层探索仍按原有视觉栅格生成候选点，模型也没有直接读取雷达点云。</p>'+
  (lidar?mini([["参与融合",lidar.n+" 回合"],["融合扫描",Number(lidar.fused).toLocaleString("zh-CN")],["融合点数",num(lidar.points_fused/1e4,1)+" 万"],["未知区拒绝",lidar.unknown_plans_total+" 次"]]):"")+
  '<p class="muted">P3 修复和 P1 修复加雷达同时改变了提示策略和传感器。雷达单独的作用需看第三阶段同提示、同修复版本的开关对照。</p>';
 $("earlier").innerHTML='<h3>此前全景成绩 · 各 51 题</h3><div class="scroll">'+list(["方案","成功","成功率","进入率","SPL","碰撞"],d.history.map(x=>[esc(x.label),x.success,pc(x.sr),pc(x.osr),pc(x.spl),x.collisions]))+'</div><p class="muted">离散 A4 使用既有记录，连续规划比较复用第一、二阶段成绩。B1 和 B9 均以第一阶段胜出的原 P1 作为对照。</p>';
 const o=d.ops,z=d.audit;
 $("audit").innerHTML=pre?"当前只读取旧回合。这里的 132 条轨迹来自第一阶段 P1、P3 共 102 条，加上第三阶段两组各 15 条。":'<strong>本轮复核</strong>　'+z.verified+' 条计分记录，'+z.samples.toLocaleString("zh-CN")+' 个轨迹采样，'+z.bsplines+' 条样条事件。最长采样间隔 '+num(z.max_gap_s,3)+' 秒。<br>共 '+o.requests+' 笔调用，其中中断尝试 '+o.extra_calls+' 笔，估算新增 ¥'+num(o.actual_cny,7)+'，累计 ¥'+num(o.total_cny,7)+'。本轮飞行队列历时 '+num(o.hours,2)+' 小时。';
}
function download(){
 const content=[["题号","目标","方案","阶段","成功","SPL","碰撞","最小距离米","终点距离米","路径米","耗时秒","模型调用","费用元","终止原因"]];
 const cell=s=>'"'+String(s??"").replace(/"/g,'""')+'"';
 for(const i of d.scopes[group])for(const r of pair(i))content.push([number(i),name(i),names[r.arm],r.period,r.sr,r.spl,r.collision,r.closest_m,r.dts,r.path_m,r.wall_s,r.vlm_calls,r.cost_cny,reason(r)]);
 const url=URL.createObjectURL(new Blob(["\uFEFF"+content.map(row=>row.map(cell).join(",")).join("\r\n")],{type:"text/csv;charset=utf-8"}));
 const link=document.createElement("a");link.href=url;link.download="CabinLake-"+(pre?"history-":"")+group+"-"+a+"-"+b+".csv";link.click();setTimeout(()=>URL.revokeObjectURL(url),5000);
}
$("scopes").onclick=e=>{if(e.target.dataset.scope)setScope(e.target.dataset.scope)};
$("parents").onclick=e=>{
 const {change,arm}=e.target.dataset;if(!change)return;
 a=arm==="L1"?"P1":"P3";b=arm;reset();
 $("filter").value=change;$("filter").onchange();
 $("episodes").closest("details").open=true;$("matrix").scrollIntoView();
};
$("left").onchange=e=>{const next=e.target.value;if(next===b)b=a;a=next;reset()};
$("right").onchange=e=>{const next=e.target.value;if(next===a)a=b;b=next;reset()};
$("swap").onclick=()=>{[a,b]=[b,a];const k=id;reset();id=k;renderMatrix();route()};
$("download").onclick=download;
$("filter").onchange=()=>{renderMatrix();if(visible.length&&!visible.includes(id))clickTask(visible[0],false)};
$("task").onchange=e=>clickTask(+e.target.value,false);
function walk(n){const v=visible.includes(id)?visible:d.scopes[group];clickTask(v[(v.indexOf(id)+n+v.length)%v.length],false)}
$("next").onclick=()=>walk(1);$("prev").onclick=()=>walk(-1);
document.addEventListener("click",e=>{
 const btn=e.target.closest("button[data-id]");if(!btn)return;
 const i=+btn.dataset.id;
 if(btn.closest("#gridLinks")){
  $("filter").value="all";clickTask(i,false);$("localGrid").scrollIntoView();return;
 }
 if(!d.scopes[group].includes(i))setScope(hard.has(i)?"old15":"new36");
 if(btn.closest("#schema")){a="F3";b="L1";reset()}
 if(!visible.includes(i))$("filter").value="all";clickTask(i);
});
$("decisionTable").onclick=e=>{if(e.target.dataset.sec!=null){stop();$("time").value=e.target.dataset.sec;paint();$("routes").scrollIntoView()}};
$("est").onchange=route;$("time").oninput=()=>{stop();paint()};$("play").onclick=play;
document.addEventListener("visibilitychange",()=>{if(document.hidden)stop()});
reset();
