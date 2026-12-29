// Open our generated offline artifact in a temporary isolated headless browser.
const {chromium}=require("playwright");
const assert=require("node:assert/strict");
const fs=require("node:fs"),path=require("node:path");
const {pathToFileURL}=require("node:url");
const [file,output,executablePath]=process.argv.slice(2);
async function main(){
 const browser=await chromium.launch({headless:true,executablePath,args:["--disable-background-networking",
   "--disable-component-update","--disable-extensions","--disable-sync","--no-default-browser-check",
   "--no-first-run","--no-pings"]});
 fs.mkdirSync(output,{recursive:true});
 const report=[];
 try{
  for(const width of [1392,390]){
   const page=await browser.newPage({viewport:{width,height:width>500?970:844},offline:true});
   page.setDefaultTimeout(6500);
   const errors=[],external=[];
   page.on("pageerror",e=>errors.push(e.message));
   page.on("console",e=>{if(e.type()==="error")errors.push(e.text().slice(0,100))});
   page.on("request",r=>{if(/^https?:/.test(r.url()))external.push(r.url())});
   await page.goto(pathToFileURL(path.resolve(file)).href);
   if(errors.length)throw Error(errors.join(", "));
   const reportState=await page.evaluate(()=>{
    const d=JSON.parse(document.getElementById("records").textContent);
    return {pre:d.preliminary,rows:d.rows.length,photos:d.photos.length,paths:Object.keys(d.tracks).length};
   });
   const pre=reportState.pre;
   assert.equal(reportState.rows,pre?132:204);
   assert.equal(reportState.rows,reportState.paths);
   if(pre||path.basename(file)==="index.html")assert.equal(reportState.photos,0);
   else assert(reportState.photos>0&&reportState.photos<=12);
   const shot=async id=>await page.screenshot({path:path.join(output,id+"-"+width+".png"),animations:"disabled"});
   const check=async()=>{
    const okay=await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth+1 &&
          document.querySelectorAll("#score .score").length===2 && !!document.querySelector("#plot svg") &&
          !!document.querySelector("#height svg") && !/NaN|undefined|Infinity/.test(document.body.innerText) &&
          !/NaN|undefined|Infinity/.test(document.querySelector("#plot").innerHTML));
    assert(okay,"overflow or incomplete chart for "+width);
   };
   await check();await shot("top");
   const [dl]=await Promise.all([page.waitForEvent("download"),page.click("#download")]);
   assert.equal(fs.readFileSync(await dl.path(),"utf8").trim().split("\n").length,73);
   const viewed=new Set();
   let gridSteps=0;
   for(const [scope,count] of [["new36",36],["old15",15],["mixed51",51]]){
    await page.click('button[data-scope="'+scope+'"]');
    assert.equal(await page.locator(".cell").count(),count);
    assert.equal(await page.locator("#episodes tbody tr").count(),count);
    await page.click("#swap");
    await page.click("#swap");
    await check();
    for(const filter of ["change","left","right","both","neither","plan","inside","relief","all"]){
     await page.selectOption("#filter",filter);
     await check();
    }
    if(!pre){
     assert(await page.locator("#parents").isVisible());
     const buttons=page.locator("#parents button");
     for(let j=0;j<await buttons.count();j++){
      const button=buttons.nth(j),which=await button.getAttribute("data-change");
      const expected=parseInt(await button.textContent());
      await button.click();
      assert.equal(await page.locator("#cells .cell").count(),expected);
      assert.equal(await page.locator("#cells ."+which).count(),expected);
      assert.equal(await page.locator("#filter").inputValue(),which);
      await check();
     }
     await page.selectOption("#filter","all");
     await page.locator("#episodes").evaluate(el=>{el.closest("details").open=false});
    }
    const result=await page.evaluate(()=>{
     const seen=[],available=[...document.querySelectorAll("#left option")].map(o=>o.value);
     const both=available.length===4?[["F3","L1"],["P3","P1"]]:[["P3","P1"]];
     function select(id,value){
      const e=document.getElementById(id);e.value=value;e.dispatchEvent(new Event("change"));
     }
     for(const [x,y] of both){
      select("left",x);select("right",y);
      for(const o of [...document.querySelectorAll("#task option")]){
       select("task",o.value);
       const key=o.value.padStart(2,"0");
       // Arbitrary base64 bytes can contain "NaN". Check all text and geometry,
       // and decode the actual JPEGs independently below.
       const markup=document.querySelector("#routes").innerHTML.replace(/src="data:image\/jpeg;base64,[A-Za-z0-9+/=]+"/g,'');
       if(!document.getElementById("routeTitle").textContent.startsWith(key)||
          !document.querySelector("#plot polyline")||
          /NaN|Infinity|undefined/.test(markup))throw Error("bad path "+key);
       for(const name of [x,y])seen.push(name+"-"+key);
      }
     }
     return seen;
    });
    result.forEach(key=>viewed.add(key));
   }
   assert.equal(viewed.size,reportState.rows);
   await page.click('button[data-scope="old15"]');await page.selectOption("#left","F3");
   await page.selectOption("#right","L1");await page.selectOption("#task","2");
   await page.locator("#routes").evaluate(el=>el.scrollIntoView());
   await check();await shot("route");
   await page.click("#prev");await page.click("#next");await page.check("#est");
   const hasDash=await page.locator('#plot polyline[stroke-dasharray="5 5"]').count();
   assert.equal(hasDash,2);
   await page.click("#play");await page.waitForFunction(()=>document.getElementById("play").textContent==="暂停");
   await page.click("#play");await page.locator("#decisionTable button").first().click();
   await page.locator("#diagnosis").evaluate(el=>el.scrollIntoView());
   await check();await shot("diagnosis");
   await page.click('button[data-scope="new36"]');
   const cases=await page.locator("#cases button").count();
   if(!pre){
    assert(cases===7);
    let images=0;
    for(let i=0;i<cases;i++){
     await page.locator("#cases button").nth(i).click();
     assert(await page.locator("#caseNote").isVisible());
     await page.evaluate(()=>Promise.all([...document.images].map(im=>im.decode())));
     images+=await page.locator("#photos img").count();
     await check();
    }
    assert.equal(images,reportState.photos);
    await shot("case");
    const expected=await page.evaluate(()=>Object.keys(JSON.parse(document.getElementById("records").textContent).grids).length);
    const links=page.locator("#gridLinks button");
    assert((await links.count())>0&&expected>0);
    for(let i=0;i<await links.count();i++){
     await links.nth(i).click();
     assert(await page.locator("#localGrid").isVisible());
     for(const value of await page.locator("#gridStep option").evaluateAll(options=>options.map(o=>o.value))){
      await page.selectOption("#gridStep",value);
      await check();
      const state=await page.evaluate(()=>{
       const counts=document.getElementById("patch").querySelectorAll("path[d]");
       const cells=[...counts].slice(0,-1).reduce((n,path)=>n+path.getAttribute("d").split("M").length-1,0);
       return [cells,document.getElementById("gridFact").textContent];
      });
      assert.equal(state[0],625);
      assert.match(state[1],/[0-4] \/ 4/);
      gridSteps++;
     }
    }
    assert.equal(gridSteps,expected);
    await page.locator("#localGrid").evaluate(el=>el.scrollIntoView());
    await shot("grid");
    await page.click("#gridTime");
    await page.click('button[data-scope="old15"]');
    assert(!await page.locator("#localGrid").isVisible());
    assert.equal(await links.count(),0);
   }
   assert.deepEqual(errors,[]);assert.deepEqual(external,[]);
   report.push({width,viewed:viewed.size,images:reportState.photos,cases,gridSteps,errors,external});
   await page.close();
  }
  console.log(JSON.stringify(report));
  fs.writeFileSync(path.join(output,"checks.json"),JSON.stringify(report,null,2));
 }finally{await browser.close()}
}
main().catch(e=>{console.error(e);process.exitCode=1});
