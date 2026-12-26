import fs from "node:fs/promises";
import { join } from "node:path";
import { Workbook, SpreadsheetFile, FileBlob } from "@oai/artifact-tool";

const [src, out, previews] = process.argv.slice(2);
await fs.mkdir(out,{recursive:true});
await fs.mkdir(previews,{recursive:true});
async function csv(name) {
  const raw = (await fs.readFile(join(src,name+".csv"),"utf8")).replace(/^\uFEFF/,"");
  const tmp = await Workbook.fromCSV(raw,{sheetName:"Data"});
  const [headers,...body]=tmp.worksheets.getItemAt(0).getUsedRange().values;
  return body.filter(r=>r[0]!=null && r[0]!=="").map(r=>Object.fromEntries(headers.map((k,i)=>[k,r[i]])));
}
const data=(await csv("episodes")).sort((a,b)=>Number(a.episode_id)-Number(b.episode_id)||a.policy.localeCompare(b.policy));
const summary=(await csv("summary")).filter(r=>r.cohort==="all");
const pairs=await csv("paired-all");
const tests=JSON.parse(await fs.readFile(join(src,"paired.json"),"utf8")).all;
const sched=JSON.parse(await fs.readFile(join(src,"scheduler.json"),"utf8"));
const strata=(await csv("categories")).filter(r=>r.dimension!=="name");
const historical=await csv("historical").catch(err=>{if(err.code==="ENOENT"&&data.length<102)return [];throw err});
const comparisons=await csv("../official4/combined/comparison").catch(err=>{if(err.code==="ENOENT")return [];throw err});
const four=comparisons.length?await csv("../official4/combined/episodes"):[];
if(comparisons.length && (four.length!==102 || historical.length!==6))throw new Error("Incomplete official4 results");
const book=Workbook.create({defaultFont:"Helvetica Neue"});
const sheets=["导航成绩","任务配对","逐轮数据","分层结果","不确定性","并发调度"];
if(historical.length)sheets.push("历史任务");
if(comparisons.length)sheets.push("视角对照","四视角明细");
const tabs=sheets.map(n=>book.worksheets.add(n));
const [main,pair,raw,cats,stats,workers,history,compare,detail4]=tabs;
const c=i=>String.fromCharCode(65+i),num=x=>x===""||x==null?null:Number(x);
const ink="#193A4B",accent="#006A65",muted="#425B71",rule="#C1D7DB";
const font={name:"Helvetica Neue",size:10,color:ink};
const pct="0.0%",dec="#,##0.00",int="#,##0",amount='"¥"#,##0.0000';
const range=(s,a)=>s.getRange(a);
function cell(s,a,v){if(typeof v==="string"&&v.startsWith("="))range(s,a).formulas=[[v]];else range(s,a).values=[[v]]}
function init(s,title,widths,n){
  const end=c(widths.length);
  s.showGridLines=false;
  const full=range(s,"A1:"+end+n);
  full.format.font=font;full.format.verticalAlignment="center";full.format.rowHeight=19;
  range(s,"A1:A"+n).format.columnWidth=2;
  widths.forEach((w,i)=>range(s,c(i+1)+"2").format.columnWidth=w);
  cell(s,"B2",title);cell(s,"B3",s.name);
  range(s,"B2").format.font={...font,size:14,bold:true};
  range(s,"B2:"+end+"2").format.borders={bottom:{style:"thin",color:rule}};
  range(s,"B2").format.rowHeight=29;range(s,"B3").format.font={...font,color:accent,bold:true};
  range(s,"A1").format.rowHeight=9;range(s,"A4").format.rowHeight=9;
}
function note(s,n,t){cell(s,"B"+n,t);range(s,"B"+n).format.font={...font,italic:true,color:muted}}
function section(s,n,label,last){
  cell(s,"A"+n,"x");range(s,"A"+n).format.font={...font,color:"#B3C7D0"};
  cell(s,"B"+n,label);const r=range(s,"B"+n+":"+last+n);
  r.format.fill="#D7EDEB";r.format.font={...font,bold:true,color:accent};
  r.format.borders={preset:"outside",style:"thin",color:rule};r.format.rowHeight=22;
  range(s,"B"+(n+1)).format.rowHeight=6;
}
function header(s,n,heads){
  const r=range(s,"B"+n+":"+c(heads.length)+n);
  r.values=[heads];r.format.fill="#EDF2F5";r.format.font={...font,bold:true};
  r.format.horizontalAlignment="center";r.format.wrapText=true;r.format.rowHeight=29;
}
function fmt(s,col,lo,hi,code){
  const r=range(s,col+lo+":"+col+hi);
  if(code){r.setNumberFormat(code);r.format.horizontalAlignment="right"}
  else r.format.horizontalAlignment="left";
}
function records(s,title,source,heads,widths,rows,formats,id){
  const n=rows.length+6, end=c(heads.length);
  init(s,title,widths,n);note(s,5,source);
  range(s,"B7:"+end+n).values=rows;
  header(s,6,heads);
  const t=s.tables.add("B6:"+end+n,true,id);
  t.style="TableStyleLight1";t.showFilterButton=true;t.showBandedColumns=false;
  formats.forEach((f,i)=>fmt(s,c(i+1),7,n,f));
  if(rows.length>10){s.freezePanes.freezeRows(6);s.freezePanes.freezeColumns(3)}
  return n;
}
const endings={success:"成功",wrong_stop:"误停",step_limit:"动作耗尽",call_limit:"调用耗尽",schema_failure:"回复校验失败",no_site:"无有效移动",collision:"碰撞"};
const end=records(raw,"CabinLake 每轮评分与执行记录","数据来自 episodes.csv。每行是一次有效尝试。SR、OSR 和进入范围以 1 表示满足，以 0 表示未满足。",
  ["编号","组别","目标","起距 m","SR","OSR","SPL","终距 m","最短距 m","进入范围","结束原因","耗时 s","航程 m","动作数","旋转数","观测数","调用数","输入 Token","输出 Token","API 估算 ¥","进程","尝试序号","首报视角","接收问题"],
  [13,14,28,15,11,11,13,14,15,15,19,15,15,13,13,13,13,17,17,17,12,14,14,14],
  data.map(r=>[String(r.episode_id),r.policy+"4-90",r.name,+r.start_m,+r.sr,+r.osr,+r.spl,+r.dts,+r.closest,+r.entered,endings[r.cause]??r.cause,
    +r.elapsed_s,+r.path_m,+r.steps,+r.turns,+r.observations,+r.vlm_calls,+r.input_tokens,+r.output_tokens,+r.estimated_cny,+r.slot,+r.attempt,num(r.first_view),+r.feedback]),
  [null,null,null,dec,int,int,pct,dec,dec,int,null,dec,dec,int,int,int,int,int,int,amount,int,int,int,int],"NavigationTrials");
for(const col of ["F","G"])range(raw,col+"7:"+col+end).conditionalFormats.add("cellIs",{operator:"equal",formula:1,format:{fill:"#DBF2E6",font:{bold:true,color:"#186042"}}});
const pairedNames={both:"两组都成功",A_only:"仅 A 成功",D_only:"仅 D 成功",neither:"两组都失败"};
records(pair,"同编号的 A 与 D","逐对统计来自 paired-all.csv。目标方位以初始机头为零，顺时针为正。每列保留原始计量单位。",
 ["编号","目标","配对结果","起距 m","方位 °","A 终距 m","D 终距 m","A 动作","D 动作","A 耗时 s","D 耗时 s","A 结束原因","D 结束原因"],
 [13,28,17,14,15,16,16,14,14,16,16,20,20],
 pairs.map(r=>[String(r.episode),r.name,pairedNames[r.pair],+r.start_m,+r.angle,+r.A_dts,+r.D_dts,+r.A_steps,+r.D_steps,+r.A_elapsed_s,+r.D_elapsed_s,endings[r.A_cause],endings[r.D_cause]]),
 [null,null,null,dec,dec,dec,dec,int,int,dec,dec,null,null],"TaskPairs");
const label={direction:"初始方向",distance_bin:"起距 m",size:"尺寸"};
records(cats,"按目标与起始位置分层","数据来自 categories.csv。每一分层维度都使用全部有效轮，不同维度的行不能相加。",
 ["维度","类别","组别","轮数","成功数","SR","OSR","SPL","DTS m","Wilson 下界","Wilson 上界","平均耗时 s"],
 [17,16,15,12,14,13,13,13,14,17,17,16],strata.map(r=>[label[r.dimension],String(r.value),r.group,+r.n,+r.success,+r.sr,+r.osr,+r.spl,+r.dts,+r.low,+r.high,+r.elapsed_s]),
 [null,null,null,int,int,pct,pct,pct,dec,pct,pct,dec],"SubgroupRates");
if(history)records(history,"相同 20 条任务的历史比较","数据来自 historical.csv。历史与新运行的代码和负载不同。该表只作描述性比较。",
 ["组别","任务数","成功数","SR","OSR","SPL","DTS m","耗时 s","航程 m","动作数","调用数","API 每轮 ¥"],
 [16,13,13,13,13,13,14,14,14,13,13,18],historical.map(r=>[r.group,+r.n,+r.success,+r.sr,+r.osr,+r.spl,+r.dts,+r.elapsed_s,+r.path_m,+r.steps,+r.vlm_calls,+r.estimated_cny]),
 [null,int,int,pct,pct,pct,dec,dec,dec,dec,dec,amount],"MatchedHistory");
if(compare){
  const block={all51:"全部",history20:"历史编号",new31:"新增编号",outside:"起点超 20 m",new_outside:"新增超 20 m"};
  records(compare,"两种观测协议按相同编号对照","四视角全量合并历史 20 个和新增 31 个。新增编号列可单独比较同一台机器上的两种协议。",
   ["编号范围","组别","任务数","成功数","SR","OSR","SPL","DTS m","耗时 s","航程 m","动作数","调用数"],
   [20,15,13,13,13,13,13,14,14,14,13,13],comparisons.map(r=>[block[r.split],r.group,+r.n,+r.success,+r.sr,+r.osr,+r.spl,+r.dts,+r.elapsed_s,+r.path_m,+r.steps,+r.vlm_calls]),
   [null,null,int,int,pct,pct,pct,dec,dec,dec,dec,dec],"Protocols");
  records(detail4,"官方四视角逐轮成绩","每个编号两条记录。按批次筛选可查看历史 40 轮或本次补跑的 62 轮。表中时间只计该轮。",
   ["编号","组别","批次","目标","成功","曾到达","SPL","DTS m","耗时 s","动作数","调用数","终止原因"],
   [13,13,13,26,13,14,13,14,14,13,13,24],four.map(r=>[+r.episode_id,r.group,r.source==="history20"?"历史":"新增",r.name,+r.sr,+r.osr,+r.spl,+r.dts,+r.elapsed_s,+r.steps,+r.vlm_calls,r.cause]),
   [int,null,null,null,int,int,pct,dec,dec,int,int,null],"Official4Trials");
}
init(stats,"配对效应与抽样不确定性",[28,18,18,18,18,18],24);
note(stats,5,"统计结果来自 paired.json。按任务配对重采样 20,000 次，种子 42。正数表示 D 较高。");
section(stats,6,"D 减 A 的均值差与 95% 区间","E");
header(stats,8,["指标","均值差","下界","上界"]);
const fields=[["sr","SR 百分点",100],["osr","OSR 百分点",100],["spl","SPL 百分点",100],["dts","DTS 米",1],["steps","动作数",1],["turns","旋转数",1],["elapsed_s","耗时 秒",1],["path_m","航程 米",1],["vlm_calls","模型调用数",1],["estimated_cny","API 估算 分",100]];
range(stats,"B9:E18").values=fields.map(([field,name,f])=>[name,...["mean","lo","hi"].map(k=>tests.D_minus_A[field][k]*f)]);
for(const col of "CDE")fmt(stats,col,9,18,dec);
cell(stats,"B20","McNemar 双侧精确 p 值");cell(stats,"C20",tests.exact_p);fmt(stats,"C",20,20,"0.0000");
note(stats,22,"同一地图内的任务可能相关。模型问题、复拍与历史同时变化，无法从这两组单独识别其中一项的效果。");
init(workers,"动态调度时间与费用估算",[24,17,17,17,17,17,17],25);
note(workers,5,"数据来自 scheduler.json。占用包含失败尝试。批次模拟采用同一组有效任务的实际耗时，忽略冷启动和并发负载变化。");
section(workers,6,"各进程的有效轮数和时间","H");
header(workers,8,["进程","有效轮","尝试数","占用 min","空闲 min","利用率","额外重启"]);
range(workers,"B9:H"+(8+sched.workers.length)).values=sched.workers.map(r=>["W"+r.slot,r.n,r.attempts,r.occupied_s/60,r.idle_s/60,r.utilization,r.restarts]);
[null,int,int,dec,dec,pct,int].forEach((f,i)=>fmt(workers,c(i+1),9,11,f));
section(workers,13,"租卡和模型调用","H");
header(workers,15,["计量范围","小时","时租 ¥","租卡 ¥","API 估算 ¥","合计 ¥"]);
range(workers,"B16:C19").values=[["调度会话",sched.dispatch_s/3600],["含阶段间隔",sched.span_s/3600],["静态分批模拟",sched.projected_batch_s/3600],["动态领取模拟",sched.projected_dynamic_s/3600]];
cell(workers,"D16",sched.hourly_price);cell(workers,"F16",sched.api_cny);
for(let i=16;i<=19;i++){
  if(i>16)cell(workers,"D"+i,"=$D$16");
  cell(workers,"E"+i,'=IF(OR(COUNT(C'+i+',$D$16)<2,$D$16<0),"n.a.",C'+i+'*D'+i+')');
}
cell(workers,"F17","=F16");
for(const i of [16,17])cell(workers,"G"+i,'=IF(OR(E'+i+'="n.a.",COUNT($F$16)=0),"n.a.",SUM(E'+i+':F'+i+'))');
for(const col of "CDEFG")fmt(workers,col,16,19,col==="C"?"0.000":'"¥"0.000');
note(workers,21,"时租由实验记录提供。费用未对账。模拟行只比较租卡耗时，未额外调用模型。");
init(main,"CabinLake 五视角导航实验",[21,14,14,14,14,14,15,16,17],29);
section(main,5,"按策略汇总有效成绩","J");
header(main,7,["组别","轮数","成功数","SR","OSR","SPL","DTS m","耗时 s","模型调用数"]);
const dataCol=col=>"'逐轮数据'!$"+col+"$7:$"+col+"$"+end;
for(const [i,g] of summary.entries()){
  const k=8+i, condition=dataCol("C")+",$B"+k;
  cell(main,"B"+k,g.group);cell(main,"C"+k,"=COUNTIFS("+condition+")");
  const score=dataCol("F");
  const valid=`COUNTIFS(${condition},${score},0,${score},"<>")+COUNTIFS(${condition},${score},1)`;
  cell(main,"D"+k,'=IF('+valid+'=C'+k+',SUMIFS('+score+','+condition+'),"n.a.")');
  cell(main,"E"+k,'=IF(OR(C'+k+'=0,D'+k+'="n.a."),"n.a.",D'+k+'/C'+k+')');
  for(const [col,original] of [["F","G"],["G","H"],["H","I"],["I","M"],["J","R"]]){
    cell(main,col+k,'=IF(C'+k+'=0,"n.a.",AVERAGEIFS('+dataCol(original)+','+condition+'))');
  }
}
[null,int,int,pct,pct,pct,dec,dec,dec].forEach((f,i)=>fmt(main,c(i+1),8,9,f));
range(main,"E8:E9").format.font={...font,bold:true,color:accent};
note(main,10,"DTS 为终点到最近标注点的三维距离。DTS、耗时和模型调用数按有效轮取平均，包含失败轮。");
section(main,12,"配对结果","J");
header(main,14,["两组都成功","仅 A 成功","仅 D 成功","两组都失败"]);
for(let i=1;i<=4;i++)cell(main,c(i)+"15","=COUNTIFS('任务配对'!$D$7:$D$"+(6+pairs.length)+","+c(i)+"14)");
for(const col of "BCDE")fmt(main,col,15,15,int);
section(main,17,"观察与停止","J");
header(main,19,["组别","进入范围","平均观测","平均动作","平均旋转","调用总数","输入 Token","输出 Token","API 估算 ¥"]);
for(let i=20;i<=21;i++){
  cell(main,"B"+i,"=B"+(i-12));
  for(const [col,source,how] of [["C","K","SUM"],["D","Q","AVERAGE"],["E","O","AVERAGE"],["F","P","AVERAGE"],["G","R","SUM"],["H","S","SUM"],["I","T","SUM"],["J","U","SUM"]]){
    cell(main,col+i,'='+how+'IFS('+dataCol(source)+','+dataCol("C")+',$B'+i+')');
  }
}
[null,int,dec,dec,dec,int,int,int,amount].forEach((f,i)=>fmt(main,c(i+1),20,21,f));
note(main,23,"进入范围计入起点距目标不超过 20 米的任务。官方 OSR 还考虑碰撞与末帧，数值可能不同。");
note(main,24,"A 使用固定核验。D 同时增加独立复拍、历史判断和下一轮问题。两组均执行六次 15° 左转。");
note(main,25,"任务配对、分层和区间来自同次离线复算。修改原始记录后需重新生成这些统计表。");
book.worksheets.setActiveWorksheet(main.name);
book.recalculate();
const file=join(out,"CabinLake.xlsx");
await (await SpreadsheetFile.exportXlsx(book)).save(file);
const saved=await SpreadsheetFile.importXlsx(await FileBlob.load(file));
const lookup=(name,a)=>saved.worksheets.getItem(name).getRange(a);
console.log((await saved.inspect({kind:"table",range:"导航成绩!B7:J9",include:"values,formulas",tableMaxRows:3,tableMaxCols:9,maxChars:520})).ndjson);
const errors=await saved.inspect({kind:"match",searchTerm:"#REF!|#DIV/0!|#VALUE!|#NAME\\?|#N/A|#NUM!|#NULL!|#SPILL!|#CALC!",options:{useRegex:true,maxResults:10},maxChars:440});
console.log(errors.ndjson);
function check(actual,expected,label){
  if(actual==null||!Number.isFinite(+actual)||Math.abs(+actual-(+expected))>1e-7)throw new Error(label+" "+actual+" expected "+expected);
}
for(let i=0;i<sheets.length;i++){
  if(saved.worksheets.getItemAt(i).name!==sheets[i]||lookup(sheets[i],"B3").values[0][0]!==sheets[i])throw new Error(sheets[i]);
  const view=await saved.render({sheetName:sheets[i],range:["A1:J26","A1:N12","A1:N12","A1:M15","A1:G23","A1:H22","A1:M13","A1:M16","A1:M14"][i],scale:1,format:"png"});
  await fs.writeFile(join(previews,"sheet-"+i+".png"),new Uint8Array(await view.arrayBuffer()));
}
for(const [i,r] of summary.entries()){
  for(const [j,k] of ["n","success","sr","osr","spl","dts","elapsed_s","vlm_calls"].entries()){
    const pos=c(2+j)+(8+i),a=lookup(main.name,pos);
    if(!a.formulas[0][0])throw new Error("Missing "+pos);
    check(a.values[0][0],r[k],pos);
  }
  for(const [j,k] of ["entered","observations","steps","turns","calls","input_tokens","output_tokens","api_cny"].entries()){
    const pos=c(2+j)+(20+i);
    check(lookup(main.name,pos).values[0][0],r[k],pos);
  }
}
for(const [i,k] of Object.keys(pairedNames).entries())check(lookup(main.name,c(i+1)+"15").values[0][0],tests.pairs[k],k);
check(lookup(workers.name,"G16").values[0][0],sched.dispatch_cny+sched.api_cny,"G16");
for(const n of [0,Math.floor(data.length/2),data.length-1]){
  check(lookup(raw.name,"B"+(n+7)).values[0][0],data[n].episode_id,"id");
  check(lookup(raw.name,"I"+(n+7)).values[0][0],data[n].dts,"dts");
}
for(const test of [0,2,null,-1]){
  lookup(workers.name,"D16").values=[[test]];saved.recalculate();
  const price=lookup(workers.name,"G16").values[0][0];
  if(test==null||test<0){if(price!=="n.a.")throw new Error("Missing price "+price)}
  else check(price,sched.dispatch_s/3600*test+sched.api_cny,"Price test");
}
const testRow=summary.findIndex(r=>r.group===data[0].policy+"4-90");
const reference=summary[testRow];
for(const test of [0,1,3,null]){
  lookup(raw.name,"F7").values=[[test]];saved.recalculate();
  const sr=lookup(main.name,"E"+(testRow+8)).values[0][0];
  if(test==null||test>1){if(sr!=="n.a.")throw new Error("Invalid result counted "+sr)}
  else check(sr,(+reference.success-(+data[0].sr)+test)/+reference.n,"Updated SR");
}
console.log("Verified",sheets.length,"sheets",data.length,"trials",pairs.length,"pairs",file);
