/** Exercise the offline report in an isolated browser, checking every local link. */
import { chromium } from "playwright";
import assert from "node:assert/strict";
import { resolve } from "node:path";
import { stat } from "node:fs/promises";
import { pathToFileURL,fileURLToPath } from "node:url";

const root=resolve(process.argv[2]), draft=process.argv.includes("--draft");
const file=resolve(root,draft?"preview":"reports","index.html");
const browser=await chromium.launch({headless:true,executablePath:process.argv[3],
  args:["--disable-background-networking","--disable-component-update","--disable-sync"]});
try {
  const page=await browser.newPage({viewport:{width:1365,height:900},offline:true});
  const errors=[];
  page.on("pageerror",e=>errors.push(e.message));
  page.on("request",r=>{if(!r.url().startsWith("file:"))errors.push("nonlocal")});
  await page.goto(pathToFileURL(file).href);
  const check=async (query,n)=>assert.equal(await page.locator(query).count(),n,query);
  const choose=async (id,x)=>page.selectOption("#"+id,x);
  const show=async (id,expected)=>assert.match(await page.locator("#"+id).innerText(),expected);
  const size=async ()=>assert.ok(await page.evaluate(()=>document.documentElement.scrollWidth<=window.innerWidth+1));
  const links=await page.locator("a[href]").evaluateAll(nodes=>nodes.map(a=>a.href).filter(h=>!h.includes("#")));
  const missing=[];
  for(const link of links){
    assert.ok(link.startsWith("file:"));
    try {assert.ok((await stat(fileURLToPath(link))).size>0)} catch {missing.push(link)}
  }
  if(!draft)assert.deepEqual(missing,[]);
  await check("#ends tbody tr",22); await check("#verify tbody tr",11);
  await check("#task option",52); await check("#scans tbody tr",9);
  await show("counts",/469/);await page.click("#next"); await show("pager",/^2 /);
  await choose("filter","open"); await check("#scans tbody tr",4);
  await choose("task","49");await check("#scans tbody tr",2);
  await choose("group","A4-90");await check("#scans tbody tr",1);
  await choose("task","25");await check("#scans tbody tr",0);
  await choose("filter","lost");await check("#scans tbody tr",1);
  await page.click("#reset");await show("counts",/469/);await show("pager",/^1 /);
  await check("#time tbody tr",draft?4:6);
  if(!draft)await check("#edgeTable tbody tr",4);
  for(const family of ["cabins","aisles","courtyards"]){
    await choose("family",family);await check("#seed option",draft?1:16);
    for (const mode of ["0","1"]){
      await choose("noise",mode);
      await check("#view svg",4);await check("#view polyline",4);
      if(!draft)await check("#closed tbody tr",4);
    }
  }
  await show("decision",/0.0313/);
  await page.locator("#losses").fill("1"); await show("decision",/未达到/);
  await page.locator("#wins").fill("8"); await show("decision",/0.0391/);
  await page.locator("#wins").fill("51"); await show("decision",/同结果 0/);
  await page.locator("details").evaluateAll(nodes=>nodes.forEach(x=>x.open=true));
  await page.locator("img").evaluateAll(async images=>Promise.all(images.map(i=>{i.loading="eager";return i.decode()})));
  await size();
  if(!draft)await page.screenshot({path:resolve(root,"checks","desktop.png")});
  for(const width of [820,390,350]){
    await page.setViewportSize({width,height:820});await size();
  }
  if(!draft)await page.screenshot({path:resolve(root,"checks","mobile.png")});
  assert.deepEqual(errors,[]);
  console.log("OK",links.length,"links",missing.length,"unavailable, draft",draft);
}finally{await browser.close()}
