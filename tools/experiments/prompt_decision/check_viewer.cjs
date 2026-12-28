// Run with node and Playwright. The report must work without a network or external CDNs.
const {chromium} = require('playwright')
const {pathToFileURL} = require('node:url')
const path = require('node:path')
const assert = require('node:assert/strict')
const [root, publicFile, executablePath] = process.argv.slice(2)
async function run() {
 const browser=await chromium.launch({headless:true,executablePath,args:['--disable-background-networking','--disable-component-update','--disable-sync','--no-first-run']})
 try {
  for (const isLocal of [true,false]) {
   for(const width of [1366,390]) {
    const issues=[]
    const file=isLocal?path.join(root,'reports/index.html'):publicFile
    const page=await browser.newPage({viewport:{width,height:width>800?877:844},offline:true})
    page.setDefaultTimeout(4200)
    page.on('pageerror',e=>issues.push(e.message))
    page.on('request',r=>{if(!r.url().startsWith('file:')&&!r.url().startsWith('data:'))issues.push('external request')})
    await page.goto(pathToFileURL(path.resolve(file)).href)
    const screenshot=async name=>{
      await page.screenshot({path:path.join(root,'tests',name+'-'+width+'.png')})
    }
    const layout=async name=>{
      const extra=await page.evaluate(()=>document.documentElement.scrollWidth-innerWidth)
      assert.ok(extra<=1, name+' page extends by '+extra)
    }
    assert.deepEqual(issues,[])
    await layout('home')
    if(isLocal)await screenshot('home')
    assert.ok((await page.locator('#home').innerText()).includes('183'))
    assert.match(await page.locator('#home').innerText(),/少用 20 次请求/)
    await page.locator('#showPairs').click()
    for(const k of ['extra','paired','tune','persistent','main']) {
      await page.selectOption('#which',k)
      for(const n of ['3','10','5']) {
        await page.selectOption('#radius',n)
        await layout('pairs')
      }
    }
    await page.click('#go-design')
    const comparison=await page.locator('#pairs').textContent()
    assert.match(comparison,/204 → 185/)
    assert.match(comparison,/标注方向与实测深度相合时/)
    assert.ok(comparison.includes('P3 独立评分54178613'))
    assert.match(comparison,/偏好一致 148 次/)
    assert.match(comparison,/P3 评分145549/)
    for(const a of ['P1','P2','P3']) {
      await page.selectOption('#armPrompt',a)
      assert.ok((await page.innerText('#pr')).includes('Candidates'))
    }
    await layout('prompt')
    await page.click('#go-cases')
    const examples=await page.locator('#pickCase option').evaluateAll(list=>list.map(x=>x.value))
    assert.equal(examples.length,isLocal?230:8)
    for(const k of examples.slice(0,8)) {
      await page.selectOption('#pickCase',k)
      for(const a of ['P1','A4','P2','P3'])await page.click('[data-arm="'+a+'"]')
      await layout('case '+k)
      assert.equal(await page.locator('img').count(),isLocal?5:0)
      await page.evaluate(async()=>{for(const img of document.images) await img.decode()})
    }
    if(isLocal) {
      const checked=await page.evaluate(async items=>{
        for(const k of items){
          const pick=document.querySelector('#pickCase')
          pick.value=k
          pick.dispatchEvent(new Event('change'))
          const imgs=[...document.images]
          if(imgs.length!==5||imgs.some(im=>!im.src.startsWith('file:')||!im.src.includes('/gallery/'+k+'/')))throw Error('missing '+k)
          await Promise.all(imgs.map(im=>im.decode().catch(()=>{throw Error('image at '+k+' / '+im.alt)})))
          if(document.documentElement.scrollWidth>innerWidth+1)throw Error('overflow '+k)
          for(const a of ['P1','A4','P2','P3']) {
            document.querySelector('[data-arm="'+a+'"]').click()
            if(!document.querySelector('[data-arm="'+a+'"][aria-pressed="true"]'))throw Error('panel '+k)
          }
        }
        return items.length
      },examples.slice(8))
      assert.equal(checked,222)
    }
    await page.selectOption('#pickCase','26-004')
    await page.click('[data-route="C"]')
    assert.equal(await page.locator('[data-route="C"]').getAttribute('aria-pressed'),'true')
    await page.evaluate(()=>document.querySelector('#cases').scrollIntoView())
    if(isLocal)await screenshot('case')
    await page.click('#go-audit')
    for(const [k,n] of [['lost',20],['new',26],['all',183]]) {
      await page.selectOption('#effect',k)
      assert.ok((await page.innerText('#lines')).includes('共 '+n+' 个状态'))
    }
    if(isLocal) {
      await page.fill('#search','02-009')
      await page.click('[data-open="02-009"]')
      await page.click('[data-arm="P1"]')
      assert.ok((await page.innerText('#cases')).includes('首答未通过'))
      await page.click('#go-audit')
      await page.fill('#search','')
    }
    await page.selectOption('#pool','all')
    assert.ok((await page.innerText('#lines')).includes('230 个状态'))
    await page.click('#next')
    await page.click('#back')
    await page.selectOption('#pool','persistent')
    assert.ok((await page.innerText('#lines')).includes('10 个状态'))
    await page.fill('#search','26-004')
    await layout('records')
    await page.click('[data-open="26-004"]')
    assert.equal(await page.inputValue('#pickCase'),'26-004')
    assert.deepEqual(issues,[])
    console.log(isLocal?'local':'portable',width,'OK, 5 tabs, 15 group/radius pairs, '+examples.length+' cases, 0 external requests')
    await page.close()
   }
  }
 } finally {await browser.close()}
}
run().catch(e=>{console.error(String(e).slice(0,320));process.exitCode=1})
