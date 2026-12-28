function pause(){
  if(raf)cancelAnimationFrame(raf)
  raf=0
  $('play').textContent='播放'
}
function play(){
  if(raf){pause();return}
  if(pct>=.9999)pct=0
  const t0=performance.now()-pct*19000
  let drawn=0
  $('play').textContent='暂停'
  const frame=t=>{
    if(t-drawn>60){
      pct=Math.max(0,Math.min(1,(t-t0)/19000))
      drawn=t;repaint()
    }
    if(pct>=1)pause()
    else raf=requestAnimationFrame(frame)
  }
  raf=requestAnimationFrame(frame)
}
function zoomBy(m){
  const old=zoom
  zoom=Math.max(1,Math.min(8,zoom*m))
  offset=zoom<=1?[0,0]:offset.map(s=>s*zoom/old)
  repaint()
}
function setup(){
  inject('task',taskIds.map(i=>choice(i,String(i).padStart(2,'0')+' · '+D.subjects[i].name)).join(''))
  inject('caseChooser',D.cases.map(c=>'<button class="chip" data-i="'+c.episode+'">'+String(c.episode).padStart(2,'0')+
     ' · '+esc(c.title)+'</button>').join(''))
  $('task').onchange=e=>chooseTask(+e.target.value)
  $('caseChooser').onclick=e=>{
    const c=e.target.closest('button[data-i]')
    if(c)chooseTask(+c.dataset.i)
  }
  $('armFilter').onclick=e=>{
    const c=e.target.closest('button[data-arm]');if(!c)return
    const k=c.dataset.arm
    if(active.includes(k)){
      if(active.length===1)return
      active=active.filter(x=>x!==k)
    }else active.push(k)
    changeFocus(active.includes(main)?main:active[0],true)
  }
  $('focus').onchange=e=>changeFocus(e.target.value,true)
  $('time').oninput=e=>{pause();pct=+e.target.value/1000;repaint()}
  $('play').onclick=play
  $('points').onchange=repaint
  $('estimate').onchange=repaint
  $('prev').onclick=()=>chooseTask(taskIds[(taskIds.indexOf(ep)+taskIds.length-1)%taskIds.length])
  $('next').onclick=()=>chooseTask(taskIds[(taskIds.indexOf(ep)+1)%taskIds.length])
  $('zoomin').onclick=()=>zoomBy(1.5)
  $('zoomout').onclick=()=>zoomBy(1/1.5)
  $('reset').onclick=()=>{zoom=1;offset=[0,0];repaint()}
  $('map').onpointerdown=e=>{
    if(zoom<=1||e.target.closest('[data-jump]'))return
    dragging=[e.clientX,e.clientY,...offset]
    $('map').setPointerCapture(e.pointerId)
  }
  $('map').onpointermove=e=>{
    if(!dragging)return
    const k=$('map').viewBox.baseVal.width/Math.max(1,$('map').getBoundingClientRect().width)
    offset=[(e.clientX-dragging[0])*k+dragging[2],(e.clientY-dragging[1])*k+dragging[3]]
    offset=offset.map((a,i)=>Math.max(-(i?230:350)*zoom,Math.min((i?230:350)*zoom,a)))
    repaint()
  }
  $('map').onpointerup=$('map').onpointercancel=()=>{dragging=null}
  $('images').onclick=e=>{
    const b=e.target.closest('[data-image]')
    if(!b)return
    changeFocus(b.dataset.group,true)
    const i=focusSteps.findIndex(r=>r.step===b.dataset.image)
    if(i>=0)seek(i)
  }
  $('flightdeck').onclick=e=>{
    const el=e.target.closest('[data-jump]')
    if(el)seek(+el.dataset.jump)
  }
  $('stepTable').onclick=e=>{
    const b=e.target.closest('button[data-step]')
    if(b)seek(+b.dataset.step)
  }
  if(taskIds.length)chooseTask(D.cases[0]?.episode??taskIds[0])
}
overview()
paired()
diagnosis()
evidence()
setup()
window.addEventListener('hashchange',route)
window.matchMedia('(max-width:540px)').addEventListener('change',()=>{if(main)repaint()})
route()
