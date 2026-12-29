// Offline usability and data checks for the standalone research report.
const assert = require("node:assert/strict");
const {chromium} = require("playwright");
const fs = require("node:fs"), path = require("node:path");
const {pathToFileURL} = require("node:url");
const source = path.resolve(process.argv[2]||"docs/ego-fix/index.html");
const evidence = process.argv[3] && path.resolve(process.argv[3]);

async function inspect(browser, width, theme){
  const page = await browser.newPage({offline:true, viewport:{width,height:948}, colorScheme:theme});
  const errors=[], files=[];
  page.on("pageerror", e=>errors.push(e.message));
  page.on("request", req=>{ if(!/^(file|blob|data):/.test(req.url()))errors.push("external request"); });
  const url = pathToFileURL(source).href;
  const query = (id)=>page.locator("#"+id);
  const check = async (id)=>{
    const problems=await page.evaluate(key=>{
      const found=[];
      const section=document.getElementById(key);
      if(document.documentElement.scrollWidth>innerWidth+1)found.push("viewport overflow");
      if(section.hidden||document.querySelectorAll("main > section:not([hidden])").length!==1)found.push("active panel");
      for(const svg of section.querySelectorAll(".plot svg")){
        if(!svg.clientWidth)continue;
        if(/NaN|undefined|Infinity/.test(svg.outerHTML))found.push("bad series");
        const box=svg.getBoundingClientRect();
        for(const label of svg.querySelectorAll("text")){
          const b=label.getBoundingClientRect();
          if(b.left<box.left-3||b.right>box.right+3||b.top<box.top-3||b.bottom>box.bottom+3)
            found.push([svg.parentElement.id,label.textContent,"label overflow"]);
        }
      }
      if(/NaN|undefined|Infinity/.test(section.innerText)) found.push("nonfinite");
      return found;
    }, id);
    assert.deepEqual(problems,[],JSON.stringify({width,id,problems}));
  };
  const snap = async name=>{
    if(!evidence||![1366,390].includes(width)) return;
    const file=name+"-"+width+".png";
    await page.screenshot({path:path.join(evidence,file),fullPage:true});
    files.push(file);
  };
  const select = async key=>{
    await page.locator('nav [data-open="'+key+'"]').click();
    assert.equal(new URL(page.url()).hash,"#"+key);
    await check(key);
  };
  const slide = async (id,v)=>query(id).evaluate((el,value)=>{
    el.value=String(value==="max"?el.max:value);
    el.dispatchEvent(new Event("input",{bubbles:true}));
  },v);
  const download = async contains=>{
    if(width!==1366) return;
    const done=page.waitForEvent("download",{timeout:4000});
    await query("save").click();
    const file=await done;
    const raw=fs.readFileSync(await file.path(),"utf8");
    assert.ok(raw.includes(contains)&&!raw.includes("undefined"),"export content");
    await file.delete();
  };
  try{
    await page.goto(url);
    await check("brake");
    assert.equal(await page.locator("#brakeTable tbody tr").count(),9);
    assert.equal(await page.locator("#brakeTable tr.highlight").count(),5);
    await snap("overview");
    await download("first_hold_m");
    await slide("tolerance",0);
    assert.match(await query("sensitivity").innerText(),/0 \/ 167/);
    await slide("tolerance",7);
    assert.match(await query("sensitivity").innerText(),/167 \/ 167/);
    await page.locator("#brake summary").click();
    await query("stable").check();
    assert.match(await query("slots").innerText(),/972/);
    await select("accel");
    await snap("accel");
    assert.equal(await page.locator("#accChart polyline").count(),2);
    await query("long").check();
    await slide("distance","max");
    assert.match(await query("distValue").innerText(),/240/);
    await query("dataset").selectOption("lengths");
    await query("velocity").selectOption("0.05");
    assert.match(await query("passing").innerText(),/2 \/ 24/);
    assert.match(await query("selectedPair").innerText(),/漏掉峰值/);
    await page.locator("#missed summary").click();
    await query("detailChart").locator("polyline").waitFor();
    assert.equal(await query("detailChart").locator("circle").count(),6);
    await check("accel");
    await snap("peak");
    await download("0.28019");
    for(const v of ["-0.05","0","0.05"]){
      await query("velocity").selectOption(v);
      await slide("distance","max");
      await check("accel");
    }
    await select("yaw");
    await query("zoom").check();
    assert.equal(await page.locator("#yawChart polyline").count(),2);
    await check("yaw");
    await snap("yaw");
    await download("plan_deg");
    await select("path");
    await snap("track");
    assert.match(await query("position").innerText(),/5\.265/);
    await slide("at",0);
    await download("原东_m");
    await page.locator('[data-route="loop"]').click();
    await check("path");
    assert.match(await query("position").innerText(),/0\.142/);
    await snap("loop");
    await slide("at",25);
    await download("vx_mps");
    await select("next");
    assert.equal(await page.locator("#cases tbody tr").count(),8);
    await download("old_task_success");
    await page.locator('.kpis [data-open="brake"]').click();
    await check("brake");
    await page.goto(url+"#yaw");
    await page.waitForFunction(()=>!document.getElementById("yaw").hidden);
    assert.deepEqual(errors,[]);
    return {width,theme,errors,files};
  }finally{await page.close()}
}

(async()=>{
  if(evidence)fs.mkdirSync(evidence,{recursive:true});
  const browser = await chromium.launch({headless:true,executablePath:process.env.CHROME_BIN||undefined,
     args:["--disable-background-networking","--disable-sync","--disable-extensions"]});
  try{
    const results=[];
    for (const [width,theme] of [[1366,"light"],[390,"light"],[320,"light"],[768,"dark"],[1536,"dark"]]){
      results.push(await inspect(browser,width,theme));
      console.log(width,theme,"ok");
    }
    for(const name of ["registration","acceleration"]){
      const page=await browser.newPage({offline:true,viewport:{width:1200,height:720},deviceScaleFactor:2});
      await page.goto(pathToFileURL(path.join(path.dirname(source),"figures",name+".svg")).href);
      const bad=await page.evaluate(()=>Array.from(document.querySelectorAll("text")).filter(node=>{
        const b=node.getBoundingClientRect();
        return b.left<0||b.right>1200||b.top<0||b.bottom>720;
      }).map(node=>node.textContent));
      assert.deepEqual(bad,[],"static figure overflow "+name);
      if(evidence){
        await page.screenshot({path:path.join(evidence,name+".png"),scale:"css"});
        await page.screenshot({path:path.join(path.dirname(source),"figures",name+".png")});
      }
      await page.close();
    }
    if(evidence)fs.writeFileSync(path.join(evidence,"browser.json"),JSON.stringify(results,null,2));
  }finally{await browser.close()}
})().catch(e=>{console.error(e);process.exitCode=1});
