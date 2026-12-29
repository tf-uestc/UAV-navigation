// Local regression test. Use a fresh isolated headless process with offline pages.
const {chromium}=require('playwright')
const path=require('node:path')
const fs=require('node:fs')
const {pathToFileURL}=require('node:url')
const assert=require('node:assert/strict')
const [report,output,executablePath]=process.argv.slice(2)
async function main(){
  const launched=await chromium.launch({headless:true,executablePath,args:[
    '--disable-background-networking','--disable-component-update','--disable-extensions',
    '--disable-sync','--no-default-browser-check','--no-first-run','--no-pings']})
  fs.mkdirSync(output,{recursive:true})
  const checks=[]
  try{
    for(const width of [1376,390]){
      const errors=[],downloads=[]
      const page=await launched.newPage({viewport:{width,height:width>500?900:844},offline:true})
      page.setDefaultTimeout(5200)
      page.on('pageerror',e=>errors.push(e.message))
      page.on('request',r=>{if(/^https?:/.test(r.url()))errors.push('external request')})
      page.on('download',r=>downloads.push(r.suggestedFilename()))
      await page.goto(pathToFileURL(path.resolve(report)).href)
      const root=await page.locator('#records').evaluate(el=>{
        const x=JSON.parse(el.textContent)
        return {n:x.audit.sealed,arms:Object.keys(x.totals).length,episodes:Object.keys(x.subjects).length,
          pictures:x.photos.length,examples:x.cases.length,complete:x.audit.complete_matrix,
          finalActions:x.insights.planning_actions.filter(r=>r.arm==='all').length}
      })
      assert.deepEqual(errors,[])
      if(root.complete){assert.equal(root.episodes,51);assert.equal(root.arms,6);assert.equal(root.n,255)}
      let sections=0,viewed=0
      const shot=async label=>page.screenshot({path:path.join(output,label+'-'+width+'.png'),animations:'disabled'})
      for(const id of ['overview','contrast','explore','diagnose','evidence']){
        await page.locator('nav a[href="#'+id+'"]').click()
        await page.locator('#'+id).waitFor({state:'visible'})
        assert.equal(await page.locator('.pane:visible').count(),1)
        assert(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth+1),id+' page width')
        if(id==='overview'){
          assert.equal(await page.locator('#mainChart .outcome:not(.header)').count(),root.arms)
          await shot(id)
          if(width>500){
            await Promise.all([page.waitForEvent('download'),page.click('#exportGroups')])
          }
        }
        if(id==='contrast'){
          assert.equal(await page.locator('#matrix tbody tr').count(),root.episodes)
          await page.selectOption('#metric','path_m')
          assert((await page.locator('#matrix .cell[data-k]').first().textContent()).includes('.'))
          await page.selectOption('#metric','sr')
          await page.locator('#matrix button[data-k]').first().click()
          await page.locator('#explore').waitFor({state:'visible'})
        }
        if(id==='explore'){
          await page.selectOption('#task','29')
          await page.locator('#flightdeck').scrollIntoViewIfNeeded()
          await page.evaluate(()=>document.querySelector('#flightdeck').scrollIntoView({block:'start'}))
          await shot(id)
          assert(await page.locator('#map polyline').count()>=1)
          await page.locator('#prev').click();await page.locator('#next').click()
          assert.equal(await page.locator('#task').inputValue(),'29')
          await page.locator('#armFilter [data-arm="A4-fixed"]').click()
          await page.selectOption('#focus','A4-fixed')
          assert(await page.locator('#estimate').isDisabled())
          await page.selectOption('#focus','P3')
          await page.check('#estimate')
          await page.check('#points')
          await page.click('#zoomin')
          await page.click('#reset')
          await page.click('#play')
          await page.waitForFunction(()=>Number(document.querySelector('#time').value)<1000)
          await page.click('#play')
          assert.equal(await page.locator('#play').textContent(),'播放')
          await page.locator('#stepTable button[data-step]').first().click()
          assert(await page.locator('#decision').evaluate(n=>n.textContent.includes('观测')))
          if(root.pictures){
            assert(await page.locator('#images img').count()>=1)
            await page.locator('#images button').first().click()
            assert(await page.locator('#images img').first().evaluate(async img=>{await img.decode();return !!img.naturalWidth}))
          }
          const result=await page.evaluate(()=>{
            const task=document.getElementById('task')
            const entry=document.getElementById('focus')
            let count=0,all=0,missing=0
            for(const option of Array.from(task.options)){
              task.value=option.value
              task.dispatchEvent(new Event('change'))
              const disabled=[...document.querySelectorAll('#armFilter button:not(.on)')]
              for(const b of disabled)document.querySelector('#armFilter [data-arm="'+b.dataset.arm+'"]').click()
              for(const opt of Array.from(entry.options)){
                entry.value=opt.value
                entry.dispatchEvent(new Event('change'))
                const map=document.getElementById('map')
                if(!map.children.length||/NaN|undefined|Infinity/.test(map.innerHTML))missing++
                count++
              }
              if(document.documentElement.scrollWidth>innerWidth+1)missing++
              all++
            }
            return {count,all,missing}
          })
          assert.equal(result.all,root.episodes)
          assert.equal(result.missing,0)
          viewed=result.count
          if(root.complete)assert.equal(viewed,306)
        }
        if(id==='diagnose'){
          assert((await page.locator('#searchTable tbody tr').count())>0)
          assert.equal(await page.locator('#endAction tbody tr').count(),root.finalActions)
          if(root.complete)assert.equal(await page.locator('#firstTable tbody tr').count(),6)
          if(root.complete)assert((await page.locator('#originTable tbody tr').count())>=10)
          if(await page.locator('#nearPanel').isVisible()){
            assert.equal(await page.locator('#nearTable tbody tr').count(),4)
            assert((await page.locator('#nearWhy').textContent()).includes('Close to goal'))
            if(root.complete){
              await page.locator('#nearLoad summary').click()
              assert.equal(await page.locator('#nearLoadTable tbody tr').count(),4)
              await page.locator('#nearLoad summary').click()
            }
            await page.locator('#nearPanel').screenshot({path:path.join(output,'short-legs-'+width+'.png')})
          }else assert(!root.complete)
          await shot(id)
          if(width>500){
            const graph=page.locator('#alignment .chart svg')
            assert((await graph.locator('circle').count())>2)
            await graph.screenshot({path:path.join(output,'registration.png')})
            const screening=page.locator('#screeningPlot svg')
            if(await screening.count()){
              assert((await screening.locator('g title').count())>=32)
              await screening.screenshot({path:path.join(output,'screening.png')})
            }else assert(!root.complete)
            const impact=page.locator('#impactChart svg')
            if(await impact.count()){
              assert((await impact.locator('polyline').count())>=2)
              await impact.screenshot({path:path.join(output,'impact.png')})
            }else assert(!root.complete)
          }
        }
        if(id==='evidence')assert((await page.locator('#audit').textContent()).includes('SHA-256'))
        assert.deepEqual(errors,[])
        sections++
      }
      checks.push({width,root,viewed,sections,downloads,errors})
      await page.close()
    }
    fs.writeFileSync(path.join(output,'browser.json'),JSON.stringify(checks,null,2))
    console.log(checks.map(c=>[c.width,c.viewed,c.sections,c.errors.length]))
  }finally{await launched.close()}
}
main().catch(err=>{console.error(err);process.exitCode=1})
