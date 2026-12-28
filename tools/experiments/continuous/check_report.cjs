// Offline browser verification of a locally generated report. No cloud or external assets.
const {chromium} = require('playwright')
const {pathToFileURL} = require('node:url')
const path = require('node:path')
const assert = require('node:assert/strict')
const [root, executablePath] = process.argv.slice(2)
async function check(){
  const browser = await chromium.launch({headless:true,executablePath,args:[
    '--disable-background-networking','--disable-component-update','--disable-sync','--no-first-run']})
  try{
    for(const width of [1366,390]){
      const errors = []
      const page = await browser.newPage({viewport:{width,height:width>400?945:860},offline:true})
      page.on('pageerror',e=>errors.push(e.message))
      page.on('request',r=>{if(/^https?:/.test(r.url()))errors.push(r.url())})
      await page.goto(pathToFileURL(path.resolve(root,'reports/index.html')).href)
      await page.locator('#diagram').evaluate(n=>n.decode())
      await page.screenshot({path:path.resolve(root,'tests','report-'+width+'.png')})
      for (let i=0;i<5;i++){
        await page.locator('#nav button').nth(i).click()
        assert.equal(await page.locator('.section.active').count(),1)
        assert(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth+1))
        for(const button of await page.locator('.active .tabs button').all()){
          await button.click()
          for(const img of await page.locator('.active img').all()){
            await img.evaluate(el=>el.decode())
            assert(await img.evaluate(el=>el.naturalWidth>0))
          }
        }
        if(i===1)assert.equal(await page.locator('#history tr').count(),4)
        if(i===2){
          await page.locator('#play').click()
          await page.waitForFunction(()=>+document.querySelector('#progress').value>3)
          await page.locator('#play').click()
          assert.equal(await page.locator('#play').textContent(),'播放')
          await page.locator('#evidence button').last().click()
          if(width>400)await page.locator('#plot').screenshot({path:path.resolve(root,'tests','climb.png')})
        }
        if(i===3)assert((await page.locator('#bars').textContent()).includes('补看 12'))
        if(i===4){
          assert.equal(await page.locator('#sumC').textContent(),'¥38.43')
          await page.locator('#tasks').fill('3')
          assert.equal(await page.locator('#sumN').textContent(),'15')
        }
      }
      assert.deepEqual(errors,[])
      await page.close()
      console.log(width,'OK, all tabs and sliders, no external requests or page errors')
    }
  }finally{await browser.close()}
}
check().catch(e=>{console.error(e);process.exitCode=1})
