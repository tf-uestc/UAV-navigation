/** Test the delivered file:// report with a clean local browser. No HTTP access. */
import {chromium} from "playwright";
import {resolve} from "node:path";
import {fileURLToPath, pathToFileURL} from "node:url";
import {stat} from "node:fs/promises";
import assert from "node:assert/strict";

const root=resolve(process.argv[2]), pagePath=resolve(root,"reports/index.html");
const browser=await chromium.launch({headless:true,executablePath:process.argv[3],
    args:["--disable-background-networking","--disable-component-update","--disable-sync"]});
try {
  const page=await browser.newPage({viewport:{width:1360,height:900},offline:true});
  const issues=[];
  page.on("pageerror",e=>issues.push(e.message));
  page.on("request",r=>{if(!r.url().startsWith("file:")) issues.push("external request")});
  await page.goto(pathToFileURL(pagePath).href);
  const count=async (selector,expected)=>assert.equal(await page.locator("#"+selector+" tbody tr").count(),expected);
  await count("history",204);
  await count("single",10);
  await count("variants",10);
  await count("jet",40);
  assert.equal(await page.locator("#clips a").count(),6);
  const links=await page.locator("a[href]:not([href^='#'])").evaluateAll(nodes=>nodes.map(n=>n.href));
  for(const url of links){
    if(process.argv.includes("--draft")&&/\.md$|\.xlsx$/.test(url))continue;
    assert((await stat(fileURLToPath(url))).size>0);
  }
  const check=async()=>assert.equal(await page.evaluate(()=>document.body.innerText.match(/undefined|NaN|\bnull\b/)),null);
  await check();
  await page.screenshot({path:resolve(root,"logs/html-desktop.png")});
  for(const [id,key,n] of [["group","A4",51],["split","development",33],["cause","wrong_stop",3],["episode","32",1],["split","reserved",0]]){
    await page.selectOption("#"+id,key);
    await count("history",n);
  }
  assert((await page.locator("#count").innerText()).includes("—"));
  await page.click("#reset");await count("history",204);
  await page.click('button[data-id="26"]');
  assert((await page.locator("#detail h3").innerText()).includes("26"));
  await page.selectOption("#size","small");await count("history",140);
  await page.selectOption("#arm","B3");await count("jet",8);
  await page.selectOption("#grade","0");await count("jet",1);
  assert((await page.locator("#jet tbody").innerText()).includes("13"));
  await page.click("#next");assert.equal(await page.locator("#pick").evaluate(el=>el.selectedIndex),0);
  for(let i=0;i<33;i++){
    await page.selectOption("#pick",{index:i});
    await page.locator("#plate").evaluate(img=>img.decode());
    assert(await page.locator("#plate").evaluate(img=>img.naturalWidth>=2000));
  }
  for(const width of [1360,810,390]){
    await page.setViewportSize({width,height:840});
    assert(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth),"overflow "+width);
  }
  await page.evaluate(()=>window.scrollTo(0,0));
  await page.screenshot({path:resolve(root,"logs/html-mobile.png")});
  await check();assert.deepEqual(issues,[]);
  console.log("OK browser, 3 widths, 33 images, filter/empty/detail, 6 clips, links",links.length);
} finally { await browser.close() }
