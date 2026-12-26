/** Generate and reopen the standalone research workbook using the bundled Node runtime. */
import fs from "node:fs/promises";
import {join, resolve} from "node:path";
import assert from "node:assert/strict";
import {Workbook, SpreadsheetFile, FileBlob} from "@oai/artifact-tool";

const root=resolve(process.argv[2]), out=join(root,"reports"), previews=join(root,"logs","sheets");
await fs.mkdir(previews,{recursive:true});
const data=JSON.parse(await fs.readFile(join(out,"tables.json"),"utf8"));
const wb=Workbook.create(), ink="#173349",accent="#056B65",gray="#526579";
const font={name:"Microsoft YaHei",size:10,color:ink};
const tabs=[], col=i=>String.fromCharCode(65+i);
const R=(s,key)=>s.getRange(key);
function put(s,pos,val){R(s,pos).values=[[val]]}
function formula(s,pos,val,fmt="0"){const a=R(s,pos);a.formulas=[[val]];a.setNumberFormat(fmt)}
const pct="0.00%",real="#,##0.000",money="0.0000000";
function sheet(name,title,note,end,rows) {
  const s=wb.worksheets.add(name); tabs.push({name,end,rows});
  s.showGridLines=false;
  const region=R(s,"A1:"+end+rows);region.format.font=font;
  region.format.rowHeight=20;region.format.verticalAlignment="center";region.format.columnWidth=14;
  R(s,"A1:A"+rows).format.columnWidth=2;
  put(s,"B2",title);put(s,"B3",note);
  R(s,"B2").format.font={...font,size:15,bold:true};
  R(s,"B2:"+end+"2").format.borders={bottom:{style:"thin",color:accent}};
  R(s,"B2").format.rowHeight=32;R(s,"B3").format.font={...font,color:gray};
  return s;
}
function heading(s,i,end,title){
  put(s,"A"+i,"x");R(s,"A"+i).format.font={...font,color:"#B6C7D1"};
  put(s,"B"+i,title);
  const r=R(s,"B"+i+":"+end+i);r.format.fill="#D9EEEC";r.format.font={...font,bold:true,color:accent};
}
function headers(s,n,values){
  const h=R(s,"B"+n+":"+col(values.length)+n);h.values=[values];
  h.format.fill="#E9EFF3";h.format.font={...font,bold:true};h.format.rowHeight=24;
  h.format.horizontalAlignment="center";
}
const groups=["A4","D4","A4-90","D4-90"];
const summary=sheet("研究概览","自主探索导航　|　四类证据的适用范围","优先在线比较 B0、B9 和 B8。离线改变动作后，历史图像不再代表新轨迹。","I",31);
for(const c of "BCDEFGHI")R(summary,c+"1").format.columnWidth=c==="B"?21:14;
const names={history:"历史实测",variants:"单步消融",tasks:"任务消融",prefix:"严格前缀",trials:"主试验",extra:"追加试验",pilots:"预试",paired:"主试验配对",resources:"资源",timing:"计时",sweep:"开发集敏感性",costs:"调用费用",queue:"未来队列",forecast:"时间费用估算"};
const numFields="episode pair seed".split(" ");
function detail(id,title,source,desc,definition){
  const fields=definition.split(/ (?=[a-z_0-9]+\|)/).map(token=>token.split("|"));
  assert(fields.every(f=>f.length>=2&&f.length<=4),id+" header parsing");
  const end=col(fields.length), n=data[id].length+6;
  const s=sheet(names[id],title,desc,end,n);
  heading(s,5,end,source);headers(s,6,fields.map(a=>a[1]));
  const matrix=data[id].map(r=>fields.map(([key])=>{
    if(!(key in r))throw new Error(id+"."+key);
    const x=r[key];
    return x==null||x===""?null:typeof x==="boolean"||numFields.includes(key)?Number(x):x;
  }));
  R(s,"B7:"+end+n).values=matrix;
  const t=s.tables.add("B6:"+end+n,true,"Raw_"+id);
  t.style="TableStyleLight1";t.showFilterButton=true;
  fields.forEach(([key,label,width,fmt],j)=>{
    const c=col(j+1), a=R(s,c+"7:"+c+n);
    a.format.columnWidth=Number(width)||14;
    if(fmt)a.setNumberFormat(({r:real,m:money,p:pct,i:"#,##0",d:"0.00"})[fmt]||fmt);
    if(key==="success"||key==="sr"||key==="exact")a.conditionalFormats.add("cellIs",
      {operator:"equal",formula:1,format:{fill:"#D8F2E8",font:{color:"#075F53",bold:true}}});
  });
  s.freezePanes.freezeRows(6);
  return s;
}
detail("history","CabinLake　|　204 轮历史回合","diagnostics/episodes.csv","每行一个历史回合。成功、到达和碰撞取 1 或 0。估费按历史单价，空白为未记录。",
  "group|历史策略 episode|任务号 split|划分|18 sr|成功 osr|曾到达 steps|动作数 turns|转向 calls|调用 tokens|Token|14|i estimated_cny|估费元|16|m size|尺寸 name|目标|31 direction|方向 start_m|起距m|14|d cause|终因|24 path_m|航程m|14|d spl|SPL|13|r dts|DTS|14|r collision|碰撞 observations|观测 first_empty|开局空站 revisits|回访 cycles|循环 source|批次");
detail("variants","单步消融　|　每种方案 359 个状态","metrics/anchor/variants.csv · cb7a487","获准平移同时要求预算和几何通过。可执行包含补拍和复核。定位误差单位 m，计时单位 ms。",
 "variant|方案 tasks|任务数 states|状态数 executable|可执行 moves|提议平移 move_ok|获准平移 repair|修复拒选 escape|空站脱困 looks|补拍 stop_ok|正确停 stop_bad|误停 first_ok|首步通过 gain_samples|增益样本 gain|增益|13|r relative_gain_per_action|单位动作增益|18|r estimates|定位数 avg_err|平均误差|14|r med_err|中位误差|14|r ms|平均决策|14|r ms95|P95决策|14|r support_ms|平均建图|14|r");
detail("tasks","同任务对照　|　51 题 × 10 方案","metrics/anchor/task_variants.csv · cb7a487","原成功列仅作分层。首次改变留空表示未观察到变化，末决策是对原终态的单步建议。",
 "episode|任务号 variant|方案 split|划分|18 success|原成功 states|状态数 executable|可执行 moves|提议平移 move_ok|获准平移 looks|补拍 first_change|首次改变|17 final|末决策|16 end_reason|理由|32 stop_ok|正确停 stop_bad|误停 turns|转向数");
detail("prefix","严格前缀　|　首次不相容事件即停止","replay/anchor-prefix/summary.csv · cb7a487","原成功指历史 A4。完整一致含复现失败。分歧事件为空时结合完整一致列判断。",
 "variant|方案 episode|任务号 split|划分|18 success|原成功 exact|完整一致 matched|匹配动作 steps|原动作 calls|匹配调用 observations|观测 last_step|末步|16 proposed|提议|16 issue|分歧事件|52 original|原终因|22");
const trialFields="variant|方案 pair|配对号 success|成功 elapsed_s|耗时s|14|d path_length_m|航程m|14|r vlm_calls|调用 target_error_m|误差m|14|r condition|条件|20 layout|布局 seed|种子 reason|终止记录|33 check_failed|未通过项|33 entered|曾进入 landed|落地 no_collision|无碰撞 escaped|脱困 rank_changes|改选 observation_batches|观测批次 covered|覆盖|14|d tokens|Token|14|i cny|模型元|15|m trial|回合|20";
detail("trials","主试验　|　Jetson Gazebo 16 对","jetson/summary/graded.csv · 3422c90","同配对共享条件、种子和镜像。成功以独立判分为准，未定位时误差留空。",trialFields);
detail("extra","追加试验　|　第 07–14 对 B3","jetson/summary/extra_attempts.csv · 3422c90","单独的预登记追加臂。第 13 对在两次空选后终止，仍计失败。",trialFields);
detail("pilots","预试　|　仅作环境与接入检查","jetson/summary/preflight.csv","不计入主试验或追加试验。场景和版本各异，仓库单次移动与多房间任务不可合并。",
 "trial|回合|21 variant|方案 scene|场景|31 condition|条件|18 seed|种子 success|成功 landed|落地 no_collision|无碰撞 calls|调用 tokens|Token|13|i cny|模型元|15|m wall_s|墙钟秒 reason|判分说明|50 revision|提交|50");
detail("paired","主试验配对差　|　B8 减 B0","jetson/summary/deltas.csv","配对重抽 10,000 次，区间为 95%。正负计数表示数值变化方向。仅二元指标给出精确检验。",
 "group|子集|22 metric|指标|26 n|配对数 ref|B0|15|r other|B8|15|r diff|差|15|r boot_low|下界|15|r boot_high|上界|15|r positive|增加 negative|减少 tied|持平 p_exact|精确p|14|r");
detail("resources","板端采样　|　主试验和追加试验分回合","jetson/summary/resources.csv + extra_resources.csv","处理器负载为百分数，内存为 MiB，温度为 °C。P95 取该回合的采样分位数。",
 "trial|回合|21 samples|采样数 cpu_pct|CPU %|14|d cpu_pct_p95|CPU P95|14|d gpu_pct|GPU %|14|d gpu_pct_p95|GPU P95|14|d ram_mib|内存|14|d ram_mib_max|内存峰值|14|d cpu_c|CPU 温度|14|d cpu_c_max|CPU 最高|14|d gpu_c|GPU 温度|14|d gpu_c_max|GPU 最高|14|d");
detail("timing","同输入计时　|　19 个状态的模块耗时","metrics/anchor/latency.csv · cb7a487","单位 ms。各策略热身 1 次、计时 5 次，map 每状态只统计一次，动作匹配不适用。",
 "variant|模块 n|样本数 matched|摘要一致 win_mean|Windows均值|20|r win_p95|Windows P95|20|r arm_mean|ARM均值|18|r arm_p95|ARM P95|18|r");
detail("sweep","开发集　|　冻结参数的单因素变化","ablations/anchor/sweep.csv","cap 表示截断动作预算，只统计仍有余额的原状态。不同预算分母不同，不可当作完成率。",
 "setting|配置|26 states|状态数 tasks|任务数 executable|可执行 move_ok|获准平移 looks|补拍 turns|转向 n|计划动作 within|预算内");
detail("costs","仿真费用　|　含 3 轮预试和 8 轮追加","jetson/summary/costs.csv","以元计。按实际用量和设定单价复算，不含租卡费用，未核对服务商账单。",
 "trial|回合|24 calls|调用|16 settled|结算次数|16 tokens|Token|18|i fee|估费元|21|m");
detail("queue","未来队列　|　未在线执行","configs/next/queue.csv · seed 42","同任务三臂交替，三并发动态调度。行顺序是计划顺序，最终完成顺序由运行时决定。",
 "episode|任务号|22 policy|方案|22 id|计划回合|55");
detail("forecast","未来估算　|　不计环境准备和额外重试","configs/next/forecast.csv","完整队列取 153 轮。wall 按历史墙钟外推，ideal3 为理想三并发。102 轮只作预算对照。",
 "source|历史批次|22 scenario|外推方法|16 old_count|原回合 historical_slots|原并发 historical_hours|原小时|14|r runs|未来轮数 hours|预计小时|14|r rental_cny|租卡元|14|d model_cny|模型元|14|d");
const band=(i,t)=>heading(summary,i,"I",t);
band(5,"01　历史 UAV-ON　·　每种策略 51 题");
headers(summary,6,["策略","任务数","成功","成功率","到达数","到达率","动作数","转向占比"]);
for(const [i,g] of groups.entries()){
 const n=i+7;put(summary,"B"+n,g);
 const ref=(k)=>`'历史实测'!$${k}$7:$${k}$210`;
 const sum=k=>`SUMIF(${ref("B")},B${n},${ref(k)})`;
 const ok=`AND(COUNT(${ref("E")})=204,MIN(${ref("E")})>=0,MAX(${ref("E")})<=1,C${n}=51)`;
 formula(summary,"C"+n,`=COUNTIF(${ref("B")},B${n})`);
 formula(summary,"D"+n,`=IF(${ok},${sum("E")},"待核")`);
 formula(summary,"E"+n,`=IF(ISNUMBER(D${n}),D${n}/C${n},"待核")`,pct);
 formula(summary,"F"+n,`=IF(AND(COUNT(${ref("F")})=204,C${n}=51),${sum("F")},"待核")`);
 formula(summary,"G"+n,`=IF(ISNUMBER(F${n}),F${n}/C${n},"待核")`,pct);
 formula(summary,"H"+n,`=IF(COUNT(${ref("G")})=204,${sum("G")},"待核")`,"#,##0");
 formula(summary,"I"+n,`=IF(AND(ISNUMBER(H${n}),H${n}>0,COUNT(${ref("H")})=204),${sum("H")}/H${n},"待核")`,pct);
}
band(12,"02　独立单步　·　可执行包括补拍、复核和停止");
headers(summary,13,["策略","状态数","可执行","可执行率","获准平移","拒选恢复","空站脱困","补拍提议"]);
for(const [i,v] of ["B0","B9","B8"].entries()){
 const n=14+i, j=7+data.variants.findIndex(r=>r.variant===v);
 put(summary,"B"+n,v);
 for(const [dest,src] of Object.entries({C:"D",D:"E",F:"G",G:"H",H:"I",I:"J"}))
   formula(summary,dest+n,`=IF(ISNUMBER('单步消融'!${src}${j}),'单步消融'!${src}${j},"待核")`);
 formula(summary,"E"+n,`=IF(AND(ISNUMBER(C${n}),C${n}>0,ISNUMBER(D${n})),D${n}/C${n},"待核")`,pct);
}
band(18,"03　Gazebo 闭环　·　只有同配对才能直接比较");
headers(summary,19,["实验组","方案","回合数","成功数","成功率","总调用","总航程 m","总耗时 s"]);
for(const [i,v] of ["B0","B8","B3"].entries()){
 const n=20+i, group=i===2?"追加试验":"主试验", count=i===2?8:32;
 put(summary,"B"+n,group);put(summary,"C"+n,v);
 const ref=k=>`'${group}'!$${k}$7:$${k}$${count+6}`;
 formula(summary,"D"+n,`=COUNTIF(${ref("B")},C${n})`);
 for(const [dest,src] of Object.entries({E:"D",G:"G",H:"F",I:"E"}))
   formula(summary,dest+n,`=IF(AND(COUNT(${ref(src)})=${count},D${n}=${i===2?8:16}),SUMIF(${ref("B")},C${n},${ref(src)}),"待核")`,dest==="H"||dest==="I"?"#,##0.00":"0");
 formula(summary,"F"+n,`=IF(ISNUMBER(E${n}),E${n}/D${n},"待核")`,pct);
}
band(24,"04　成本与计划　·　按 43 轮仿真用量估费，未来队列单列");
headers(summary,25,["范围","回合数","调用","结算","Token","估费元","计划回合","已在线跑"]);
put(summary,"B26","仿真含预试");
formula(summary,"C26","=COUNTA('调用费用'!B7:B49)");
for(const [dest,src] of Object.entries({D:"C",E:"D",F:"E",G:"F"}))
 formula(summary,dest+"26",`=IF(COUNT('调用费用'!${src}7:${src}49)=43,SUM('调用费用'!${src}7:${src}49),"待核")`,src==="F"?money:"#,##0");
formula(summary,"H26","=COUNTA('未来队列'!D7:D159)");
put(summary,"I26",0);
put(summary,"B28","主试验 B8 减 B0");formula(summary,"C28",'=IF(COUNT(F20:F21)=2,F21-F20,"待核")',pct);
put(summary,"E28","配对区间与精确检验见「主试验配对」。");
put(summary,"B30","历史记录中已有 11 条成功轨迹，B9 前缀全部一致。其余分歧后的导航结果未知。");
R(summary,"B30").format.font={...font,bold:true,color:accent};
wb.recalculate();
const file=join(previews,"实验汇总.xlsx");
await (await SpreadsheetFile.exportXlsx(wb)).save(file);
const saved=await SpreadsheetFile.importXlsx(await FileBlob.load(file));
const lookup=(name,range)=>saved.worksheets.getItem(name).getRange(range);
const get=key=>lookup("研究概览",key).values[0][0];
const results={D7:11,D8:6,D9:7,D10:4,E7:11/51,F7:22,H7:3297,I7:2039/3297,D14:114,D15:136,D16:350,F15:94,I16:90,E20:14,E21:12,E22:7,C26:43,D26:459,E26:459,F26:720412,G26:.6288266,H26:153,C28:-.125};
function verify(){
 for(const [key,v] of Object.entries(results)){
   assert(lookup("研究概览",key).formulas[0][0]&&Math.abs(get(key)-v)<1e-8,key+" got "+get(key));
 }
}
verify();
for(const [i,t] of tabs.entries()){
 assert.equal(saved.worksheets.getItemAt(i).name,t.name);
 const cells=lookup(t.name,"A1:"+t.end+t.rows).values.flat();
 assert(!cells.some(v=>typeof v==="string"&&/^(#REF!|#NULL!|#VALUE!|#N\/A|#DIV\/0!|#NAME\?|#NUM!|待核$)/.test(v)),t.name);
 const blob=await saved.render({sheetName:t.name,range:"A1:"+t.end+Math.min(t.rows,i===0?31:10),scale:1,format:"png"});
 await fs.writeFile(join(previews,String(i).padStart(2,"0")+".png"),new Uint8Array(await blob.arrayBuffer()));
}
const test=lookup("历史实测","E7");
const original=test.values[0][0];
assert.equal(lookup("历史实测","B7").values[0][0],"A4");
for(const x of [null,2,1,0]){
 test.values=[[x]]; saved.recalculate();
 if(x===null||x>1)assert.equal(get("E7"),"待核");else assert(Math.abs(get("E7")-(11-original+x)/51)<1e-8);
}
test.values=[[original]];saved.recalculate();verify();
assert.equal(lookup("计时","H6").values[0][0],"ARM P95");
await fs.copyFile(file, join(out,"实验汇总.xlsx"));
console.log("Verified saved XLSX",tabs.length,"sheets,",Object.keys(results).length,"formulas, null/invalid/zero/one tests");
