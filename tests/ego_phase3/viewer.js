// Read the self-contained release in a separate offline Chrome process.
const {chromium}=require('playwright');
const path=require('node:path'),fs=require('node:fs');
const assert=require('node:assert/strict');
const {pathToFileURL}=require('node:url');
const [file,output,executablePath]=process.argv.slice(2);
async function main(){
 const publicFile=path.basename(file)==='index.html';
 const browser=await chromium.launch({headless:true,executablePath,args:[
  '--disable-background-networking','--disable-component-update','--disable-extensions',
  '--disable-sync','--no-default-browser-check','--no-first-run','--no-pings']});
 fs.mkdirSync(output,{recursive:true});
 const evidence=[];
 try{
  for(const width of [1392,390]){
   const errors=[],external=[];
   const page=await browser.newPage({viewport:{width,height:width>500?940:844},offline:true});
   page.setDefaultTimeout(5400);
   page.on('pageerror',e=>errors.push(e.message));
   page.on('request',r=>{if(/^https?:/.test(r.url())) external.push(r.url())});
   page.on('console',e=>{if(e.type()==='error')errors.push(e.text().slice(0,145))});
   await page.goto(pathToFileURL(path.resolve(file)).href);
   const inspect=()=>page.evaluate(()=>{
    const d=JSON.parse(document.getElementById('records').textContent);
    const found=[...document.querySelectorAll('.page:not([hidden])')];
    return {page:found[0]?.id,n:found.length,wide:document.documentElement.scrollWidth>innerWidth+1,
        groups:Object.keys(d.groups).length,jobs:d.verification.verified,photos:d.photos.length,
        tasks:Object.keys(d.subjects).length,options:d.cases.length,rows:d.rows.length,paths:Object.keys(d.tracks).length};
   });
   const summary=await inspect();
   assert.deepEqual(errors,[]);
   assert.equal(summary.tasks,15);assert.equal(summary.groups,6);assert.equal(summary.jobs,60);
   assert.equal(summary.rows,90);assert.equal(summary.paths,90);
   assert(publicFile?summary.photos===0:summary.photos>0&&summary.photos<=12);
   const show=async id=>{
    await page.locator('nav a[href="#'+id+'"]').click();
    await page.locator('#'+id).waitFor({state:'visible'});
    const metadata=await inspect();
    assert.equal(metadata.n,1);assert.equal(metadata.page,id);assert(!metadata.wide,id+' viewport');
   };
   const shot=async id=>page.screenshot({path:path.join(output,id+'-'+width+'.png'),animations:'disabled'});
   await show('overview');
   assert.equal(await page.locator('#strip .cell').count(),90);
   await shot('top');
   await page.locator('#historyRecap summary').click();
   assert.equal(await page.locator('#historyTable tbody tr').count(),6);
   assert((await page.locator('#historyTable').innerText()).includes('13 / 51'));
   await page.locator('#historyRecap summary').click();
   assert.equal(await page.locator('#notes summary').count(),3);
   assert((await page.locator('#notes details[open]').innerText()).includes('第 19 题'));
   await page.locator('#notes summary').last().click();
   assert((await page.locator('#notes details').last().innerText()).includes('候选'));
   await page.locator('#notes summary').last().click();
   await page.locator('#discussion').scrollIntoViewIfNeeded();
   await shot('discussion');
   await page.locator('#discussion button[data-task="2"]').click();
   await page.locator('#route').waitFor({state:'visible'});
   assert.equal(await page.locator('#left').inputValue(),'F3');
   assert.equal(await page.locator('#right').inputValue(),'L3');
   assert.equal(await page.locator('#task').inputValue(),'2');
   await show('overview');
   if(width>500){
    const [dl]=await Promise.all([page.waitForEvent('download'),page.click('#export')]);
    assert(dl.suggestedFilename().endsWith('.csv'));
    assert.equal(fs.readFileSync(await dl.path(),'utf8').trim().split('\n').length,7);
   }
   await show('pairs');
   for(let i=0;i<8;i++){
    await page.selectOption('#contrast',String(i));
    assert.equal(await page.locator('#pairDetail tbody tr').count(),15);
   }
   for(const [k,count] of [['unknown',9],['other_planning',6],['initial_outside',13],['initial_near',2],['all',15]]){
    await page.selectOption('#subset',k);
    assert.equal(await page.locator('#matrix tbody tr').count(),count);
   }
   for(const k of ['path_m','sr','cost_cny','plans','status']){
    await page.selectOption('#metric',k);
    assert.equal(await page.locator('#matrix .cell').count(),90);
   }
   await page.locator('#matrix button').first().click();
   await page.locator('#route').waitFor({state:'visible'});
   assert.equal(await page.locator('#task').inputValue(),'0');
   await show('route');
   const imagesSeen=new Set();
   for(let i=0;i<summary.options;i++){
    await page.locator('#examples button').nth(i).click();
    await page.evaluate(()=>Promise.all(Array.from(document.querySelectorAll('#photos img'),el=>el.decode())));
    for(const src of await page.locator('#photos img').evaluateAll(arr=>arr.map(e=>e.alt))){
      imagesSeen.add(src);
    }
   }
   assert.equal(imagesSeen.size,summary.photos);
   await page.selectOption('#task','25');
   await page.selectOption('#left','F1');await page.selectOption('#right','L1');
   await page.locator('#plots').scrollIntoViewIfNeeded();
   assert.equal(await page.locator('#plots svg').count(),2);
   await shot('plot');
   await page.uncheck('#estimate');
   assert.equal(await page.locator('#plots polyline').count(),2);
   for(const k of ['estimate','rejections','surveys','radius']){
    await page.check('#'+k);
    await page.uncheck('#'+k);
    await page.check('#'+k);
   }
   const arms=await page.locator('#traceArm option').evaluateAll(a=>a.map(y=>y.value));
   const ids=await page.locator('#task option').evaluateAll(a=>a.map(y=>y.value));
   let viewed=0;
   for(const id of ids){
    await page.selectOption('#task',id);
    for(const k of arms){
     await page.selectOption('#traceArm',k);
     const n=await page.evaluate(({id,k})=>{
       const p=JSON.parse(document.getElementById('records').textContent);
       return p.steps.filter(x=>x.arm===k&&x.episode===Number(id)).length;
     },{id,k});
     assert.equal(await page.locator('#decisions tbody tr').count(),n);
     viewed++;
    }
    await page.fill('#progress','0');
    assert((await page.locator('#seconds').textContent()).startsWith('0 /'));
    if((await page.locator('#decisions [data-sec]').count())>0)await page.locator('#decisions [data-sec]').first().click();
    await page.click('#reset');
    assert.equal(await page.locator('#progress').inputValue(),await page.locator('#progress').getAttribute('max'));
    assert(!(await inspect()).wide);
   }
   await page.click('#next');assert.equal(await page.locator('#task').inputValue(),ids[0]);
   await page.click('#prev');assert.equal(await page.locator('#task').inputValue(),ids[14]);
   await show('diagnosis');
   for(const k of ['planTable','endTable','sensorTable','costTable']){
    assert.equal(await page.locator('#'+k+' tbody tr').count(),6);
   }
   await shot('diagnosis');
   await page.locator('#cellMaps').scrollIntoViewIfNeeded();
   assert.equal(await page.locator('#cellMaps svg').count(),4);
   assert.equal(await page.locator('#emptyTable tbody tr').count(),4);
   await shot('grid');
   await page.uncheck('#clearance');
   assert.equal(await page.locator('#clearanceColor').isVisible(),false);
   await page.check('#clearance');
   assert.equal(await page.locator('#clearanceColor').isVisible(),true);
   await show('audit');
   assert.equal(await page.locator('#selection tbody tr').count(),15);
   const all=await page.locator('main').textContent();
   assert(!/undefined|NaN|\[object Object\]/.test(all));
   assert.deepEqual(external,[]);assert.deepEqual(errors,[]);
   evidence.push({width,viewed,tasks:summary.tasks,rows:summary.rows,photos:imagesSeen.size,errors,external});
   await page.close();
  }
  fs.writeFileSync(path.join(output,'checks.json'),JSON.stringify(evidence,null,2));
  console.log(JSON.stringify(evidence));
 }finally{await browser.close()}
}
main().catch(e=>{console.error(e);process.exitCode=1});
