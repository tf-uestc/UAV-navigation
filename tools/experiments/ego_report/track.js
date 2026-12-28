const taskIds=Object.keys(D.subjects).map(Number).sort((a,b)=>a-b)
let ep, active, main, focusSteps, pct=1, zoom=1, offset=[0,0], dragging,raf=0
const keyFor=(k,id)=>armRow(k,id)?.job_id
const track=k=>D.tracks[keyFor(k,ep)]||[]
const palette=D.colors
function route(){
  const id=location.hash.slice(1)
  const pane=['overview','contrast','explore','diagnose','evidence'].includes(id)?id:'overview'
  document.querySelectorAll('.pane').forEach(n=>{n.hidden=n.id!==pane})
  document.querySelectorAll('nav a').forEach(n=>{
    const yes=n.hash==='#'+pane
    n.classList.toggle('active',yes)
    if(yes)n.setAttribute('aria-current','page')
    else n.removeAttribute('aria-current')
  })
  if(pane!=='explore')pause()
  window.scrollTo(0,0)
}
const mapName=k=>esc(f(k)+(k===W?' · B0':''))
const smallTitle=i=>'第 '+String(i).padStart(2,'0')+' 题'
function chooseTask(i,pair){
  pause()
  ep=i
  $('task').value=String(ep)
  const s=D.subjects[ep]
  const choice=D.cases.find(c=>c.episode===i)
  $('taskName').textContent=smallTitle(i)+'　'+s.name
  $('taskMeta').textContent='参考最短路 '+fmt(s.distance,1)+' m　·　起点高度 '+fmt(s.origin[2],1)+' m　·　'+s.target.length+' 个可计分位置'
  $('why').textContent=choice?choice.why:''
  document.querySelectorAll('#caseChooser button').forEach(b=>b.classList.toggle('on',Number(b.dataset.i)===ep))
  const avail=arms.filter(k=>armRow(k,i))
  if(!pair)pair=choice?.arms||['A4',W,'P1','P3']
  active=Array.from(new Set(pair.filter(k=>avail.includes(k))))
  if(!active.length)active=avail.slice(-1)
  changeFocus(active[0],true)
  const frames=D.photos.filter(img=>img.episode===ep)
  $('imageCard').hidden=!frames.length
  inject('images',frames.map(m=>{
    const b=m.box
    const overlay=b&&b.length===4?'<svg viewBox="0 0 1000 1000" aria-hidden="true"><rect x="'+b[0]+'" y="'+b[1]+'" width="'+
     (b[2]-b[0])+'" height="'+(b[3]-b[1])+'" stroke="#fff" stroke-width="10" fill="none"/><rect x="'+b[0]+'" y="'+b[1]+
     '" width="'+(b[2]-b[0])+'" height="'+(b[3]-b[1])+'" stroke="#c13f0a" stroke-width="5" fill="none"/></svg>':''
    return '<figure><div class="frame"><img alt="'+esc(f(m.arm)+' '+m.step+' '+m.orientation)+'" src="'+m.src+'">'+overlay+
      '</div><figcaption>'+tag(m.arm)+' · '+esc(m.orientation)+' · '+esc(m.step)+'<br>'+esc(m.caption)+'</figcaption>'+
      '<button class="chip" data-image="'+esc(m.step)+'" data-group="'+esc(m.arm)+'">定位到该观测 ↑</button></figure>'
  }).join(''))
}
function changeFocus(k,reset){
  pause()
  main=k
  if(!active.includes(k))active.push(k)
  if(reset){zoom=1;offset=[0,0];pct=1}
  focusSteps=steps.filter(x=>x.job_id===keyFor(k,ep))
  inject('focus',active.map(x=>choice(x,f(x))).join(''))
  $('focus').value=main
  const avail=arms.filter(x=>armRow(x,ep))
  inject('armFilter',avail.map(x=>'<button class="chip '+(active.includes(x)?'on':'')+'" aria-pressed="'+active.includes(x)+
   '" data-arm="'+esc(x)+'"><i class="swatch" style="--c:'+palette[x]+'"></i>'+mapName(x)+'</button>').join(''))
  $('estimate').disabled=k==='A4-fixed'
  $('points').disabled=k==='A4-fixed'
  inject('trackTable',table(['当前叠加','结果','路径 m','最近 m','结束 m','SPL','耗时 s','调用','合计 ¥','回访'],active.map(a=>{
    const r=armRow(a,ep)
    return [tag(a),esc(why(r)),fmt(r.path_m),fmt(r.closest_m),fmt(r.dts),percent(r.spl),fmt(r.wall_s,0),r.vlm_calls,fmt(r.cost_cny,4),r.xy_revisit]
  })))
  const list=focusSteps.map((r,i)=>[
    '<button class="episode" data-step="'+i+'">'+String(i+1).padStart(2,'0')+' · '+fmt(r.t,0)+' s</button>',
    r.n_choices,esc(r.first_site),r.retry?'是':'否',esc(r.model_site),esc(r.site),esc(D.sources[r.source]||r.source),
    r.triggered?'是':'—',r.moved?'是':'—',r.splines,fmt(r.step_distance_m),signed(r.net_progress_m),fmt(r.prediction_error_m)])
  inject('stepTable',list.length?table([f(k)+' · 跳转','候选数','首次有效选点','纠错','最终选点','派发点','动作来源','策略接管',
     '发生移动','样条','位移 m','接近 m','定位误差 m'],list):'<p class="note">本记录没有连续决策序列。离散对照仅复用已有动作和计分结果。</p>')
  $('exportSteps').disabled=!list.length
  $('exportSteps').onclick=()=>csvExport(keyFor(k,ep)+'-observations',focusSteps)
  repaint()
}
function seek(i){
  pause()
  const r=focusSteps[i];if(!r)return
  const path=track(main),last=path[path.length-1][0]
  pct=Math.min(1,Math.max(0,r.t/Math.max(last,.0001)))
  repaint()
  $('flightdeck').scrollIntoView({block:'start'})
}
function partial(k){
  const v=track(k),end=v[v.length-1][0]*pct
  let i=1
  while(i<v.length&&v[i][0]<=end)i++
  const path=v.slice(0,i)
  if(i<v.length&&end>v[i-1][0]){
    const a=v[i-1],b=v[i],z=(end-a[0])/(b[0]-a[0])
    path.push(a.map((x,j)=>x+(b[j]-x)*z))
  }
  return path
}
const dist=(a,targets)=>Math.min(...targets.map(b=>Math.hypot(b[0]-a[0],b[1]-a[1],b[2]-a[2])))
const pointText=(x,y,label,anchor='start',color='#385359',size=13)=>'<text x="'+x+'" y="'+y+'" font-size="'+size+
        '" fill="'+color+'" text-anchor="'+anchor+'" font-weight="500">'+esc(label)+'</text>'
const line=(x,y,X,Y,c='#d1ddd6',w=1,d='')=>'<line x1="'+x+'" x2="'+X+'" y1="'+y+'" y2="'+Y+'" stroke="'+c+
        '" stroke-width="'+w+'" stroke-dasharray="'+(d||'none')+'"/>'
const dot=(x,y,r,fill,c='white',w=1.6)=>'<circle cx="'+x+'" cy="'+y+'" r="'+r+'" fill="'+fill+'" stroke="'+c+'" stroke-width="'+w+'"/>'
const poly=(pts,color,width,dash='none')=>'<polyline fill="none" stroke="'+color+'" stroke-width="'+width+
   '" stroke-linecap="round" stroke-linejoin="round" stroke-dasharray="'+dash+'" points="'+pts.map(v=>v.map(q=>q.toFixed(2)).join(',')).join(' ')+'"/>'
function mapView(sub,step,now){
  const phone=window.matchMedia('(max-width:540px)').matches
  const width=phone?390:700,height=phone?400:460
  const positions=active.flatMap(k=>track(k).map(p=>[p[1],p[2]]))
  if($('estimate').checked&&main!=='A4-fixed')positions.push(...track(main).map(p=>p.slice(4,6)))
  for(const [x,y] of sub.target)positions.push([x+20,y+20],[x-20,y-20])
  if($('points').checked&&main!=='A4-fixed')for(const s of focusSteps){
    if(s.predicted)positions.push(s.predicted)
    for(const p of s.options||[])positions.push([p.x,p.y])
  }
  const xs=positions.map(p=>p[0]),ys=positions.map(p=>p[1])
  const xl=Math.min(...xs),xr=Math.max(...xs),yl=Math.min(...ys),yr=Math.max(...ys)
  const scale=zoom*Math.min((width-95)/Math.max(xr-xl,1),(height-66)/Math.max(yr-yl,1))
  const X=x=>width/2+(x-(xl+xr)*.5)*scale+offset[0], Y=y=>height/2-(y-(yl+yr)*.5)*scale+offset[1]
  const XY=p=>[X(p[1]),Y(p[2])]
  const grid=[.25,.5,1,2,5,10,20,50,100,200,500].find(u=>scale*u>=48)||1000
  let m=''
  for(let i=Math.floor((xl+xr)*.5/grid)-25;i<=Math.floor((xl+xr)*.5/grid)+25;i++){
    const x=X(i*grid)
    if(x>=0&&x<width)m+=line(x,0,x,height,'#dfe9e1')
  }
  for(let j=Math.floor((yl+yr)*.5/grid)-25;j<=Math.floor((yl+yr)*.5/grid)+25;j++){
    const y=Y(j*grid)
    if(y>=0&&y<height)m+=line(0,y,width,y,'#dfe9e1')
  }
  for(const q of sub.target){
    const x=X(q[0]),y=Y(q[1])
    m+='<circle cx="'+x+'" cy="'+y+'" r="'+scale*20+'" fill="#108768" fill-opacity=".08" stroke="#008368" stroke-width="1.7" stroke-dasharray="6 5"/>'
    m+=dot(x,y,8,'white','#00765d',2)+line(x-5,y,x+5,y,'#00765d',2.1)+line(x,y-5,x,y+5,'#00765d',2.1)
  }
  const order=active.filter(k=>k!==main).concat([main])
  const crisp=$('estimate').checked&&main!=='A4-fixed'
  if(crisp)m+=poly(partial(main).map(p=>[X(p[4]),Y(p[5])]),'#713ea1',2.9,'4 4')
  for(const [idx,k] of order.entries()){
    const v=partial(k),c=palette[k],p=v.at(-1)
    const dash=k===main?'none':['9 4','3 4','8 2 2 2'][idx%3]
    if(pct<1)m+=poly(track(k).map(XY),c+'38',2.1,dash)
    m+=poly(v.map(XY),c,k===main?3.5:2.6,dash)
    if(k==='A4-fixed')for(const x of v)m+=dot(...XY(x),2.2,c,'none')
    m+=dot(...XY(p),k===main?6:5,c)
  }
  const ox=X(sub.origin[0]),oy=Y(sub.origin[1])
  m+='<rect x="'+(ox-5)+'" y="'+(oy-5)+'" width="10" height="10" fill="#162e31" stroke="white" stroke-width="1.3"/>'
  if($('points').checked){
    for(let i=0;i<focusSteps.length;i++){
      const s=focusSteps[i]
      if(s.t>now+.03||!s.telemetry)continue
      const x=X(s.telemetry[0]),y=Y(s.telemetry[1])
      m+='<g data-jump="'+i+'" style="cursor:pointer"><title>第 '+(i+1)+' 次观测</title>'+
         dot(x,y,s===step?6:3.8,s===step?'#efb044':'white',palette[main],1.9)+'</g>'
    }
    if(step){
      for(const opt of step.options||[]){
        const x=X(opt.x),y=Y(opt.y),yes=opt.id===step.site
        m+=dot(x,y,9.5,yes?palette[main]:'white',palette[main],1.3)+pointText(x,y+4,opt.id,'middle',yes?'white':palette[main],12)
      }
    }
  }
  if(step?.predicted){
    const x=X(step.predicted[0]),y=Y(step.predicted[1])
    m+=line(X(step.x),Y(step.y),x,y,'#bb661e',1.8,'5 3')+
       '<path d="M'+x+' '+(y-8)+' l8 8 -8 8 -8 -8 Z" fill="#ffe2b5" stroke="#a84a19" stroke-width="2"/>'
  }
  m+='<rect x="11" y="11" width="33" height="54" rx="6" fill="white" opacity=".87"/>'+
    pointText(28,29,'N','middle',D.ink,15)+'<path d="M28 34 35 55 28 51 21 55Z" fill="#183c3b"/>'
  m+='<rect x="10" y="'+(height-42)+'" width="'+(grid*scale+23)+'" height="34" rx="5" fill="#fff" opacity=".88"/>'
  m+=pointText(21+grid*scale/2,height-26,grid+' m','middle',D.ink,13)+line(21,height-19,21+grid*scale,height-19,D.ink,2.3)
  if(crisp)m+=pointText(width-15,height-18,'紫色虚线为导航估计','end','#713ea1',14)
  $('map').setAttribute('viewBox','0 0 '+width+' '+height)
  $('map').style.aspectRatio=width+'/'+height
  $('map').classList.toggle('zoomin',zoom>1.01)
  inject('map',m)
}
function profile(sub){
  const width=window.matchMedia('(max-width:540px)').matches?390:700
  const data=active.map(k=>({k,pts:track(k).map(p=>[p[0],dist(p.slice(1,4),sub.target)])}))
  const max=Math.max(30,Math.ceil(Math.max(...data.flatMap(o=>o.pts.map(p=>p[1])))/10)*10)
  const X=x=>42+(width-66)*x,Y=y=>133-y*104/max
  let s=pointText(42,17,'到目标的三维距离 · 米','start',D.ink,15)
  s+='<rect x="42" y="'+Y(20)+'" width="'+(width-66)+'" height="'+(133-Y(20))+'" fill="#def1e5"/>'
  for(const n of [0,20,max]){
    s+=line(42,Y(n),X(1),Y(n),n===20?'#07866c':'#dbe4df',1,n===20?'5 3':'')
    s+=pointText(33,Y(n)+5,n,'end')
  }
  for(const {k,pts} of data){
    const end=pts.at(-1)[0]||1
    s+=poly(pts.map(p=>[X(p[0]/end),Y(p[1])]),palette[k],k===main?3:2,k===main?'none':'7 4')
    const node=partial(k).at(-1)
    s+=dot(X(pct),Y(dist(node.slice(1,4),sub.target)),4,palette[k])
  }
  s+=line(X(pct),23,X(pct),133,'#162d30',1.5,'3 3')
  s+=pointText(42,153,'起点')+pointText(X(1),153,'结束','end')
  inject('profile','<svg role="img" aria-label="到最近评分目标的三维距离" viewBox="0 0 '+width+' 159">'+s+'</svg>')
}
function facts(entries){
  return '<div class="facts">'+entries.map(x=>'<div class="fact"><small>'+esc(x[0])+'</small><strong>'+esc(x[1])+'</strong></div>').join('')+'</div>'
}
function repaint(){
  const sub=D.subjects[ep],r=armRow(main,ep)
  const fixed=main==='A4-fixed'
  const now=track(main).at(-1)[0]*pct,p=partial(main).at(-1)
  $('time').value=Math.round(1000*pct)
  $('elapsed').textContent=Math.round(pct*100)+'% · '+fmt(now,0)+(fixed?' 步':' s')
  let si=-1
  for(const [i,a] of focusSteps.entries())if(a.t<=now+.03)si=i
  const s=focusSteps[si]
  mapView(sub,s,now);profile(sub)
  inject('liveInfo',facts([['当前距离',fmt(dist(p.slice(1,4),sub.target))+' m'],['当前高度',fmt(p[3])+' m'],
    ['全程最近',fmt(r.closest_m)+' m'],['最终 SPL',percent(r.spl)]])+
    '<p class="'+(r.sr?'green':'amber')+'">最终结果　<strong>'+esc(why(r))+'</strong></p>')
  if(!s){
    inject('decision','<p>'+(fixed?'历史离散 A4 只连接动作落点，动画采用位置插值，不能反映两个落点之间的运动细节。':'尚未完成第一次观测。')+'</p>')
    return
  }
  const phrase=esc(D.sources[s.source]||s.source)
  let desc='<h3>第 '+(si+1)+' 次观测 · '+phrase+'</h3><p>'+fmt(s.t,0)+' 秒　候选 '+s.n_choices+' 个　提议 '+s.proposal_calls+' 次</p>'
  if(s.reject)desc+='<p class="attention">两次回复都没有通过校验。首个错误为 '+esc(s.invalid_first)+'。</p>'
  else if(s.retry)desc+='<p>首个错误为 '+esc(s.invalid_first)+'，重试'+(s.retry_valid?'合格':'仍未通过')+'。</p>'
  if(s.triggered)desc+='<p class="attention">本次触发 '+esc(s.arm)+'。'+(s.policy_move?'已核对实际样条和至少 0.5 米位移。':'此次接管未计入有效移动。')+'</p>'
  if(s.predicted)desc+='<p>复核位置误差 '+fmt(s.prediction_error_m)+' 米。</p>'
  if(s.options?.length)desc+=table(['候选','评分','预估路程 m','预估增益'],s.options.map(o=>[
    esc(o.id)+(o.id===s.site?' · 派发':''),fmt(s.scores?.[o.id],2),fmt(o.path_m),fmt(o.gain,0)]))
  desc+='<p>本次决策结束后，局部规划 '+s.plans+' 次，收到 '+s.splines+' 条样条。至下个观测或终点，三维位移 '+fmt(s.step_distance_m)+' 米，目标距离净缩短 '+signed(s.net_progress_m)+' 米。</p>'
  desc+='<div class="controls">'+(si>0?'<button class="btn" data-jump="'+(si-1)+'">上次观测</button>':'')+
    (si+1<focusSteps.length?'<button class="btn" data-jump="'+(si+1)+'">下次观测</button>':'')+'</div>'
  inject('decision',desc)
}
