/** Generate and reopen the standalone research workbook using the bundled Node runtime. */
import fs from "node:fs/promises";
import {join, resolve} from "node:path";
import assert from "node:assert/strict";
import {Workbook, SpreadsheetFile, FileBlob} from "@oai/artifact-tool";

const root=resolve(process.argv[2]), first=resolve(root,"..","reports");
const draft=process.argv.includes("--draft");
const folder=draft?join(root,"preview"):join(root,"outputs","01a2b2a8-537a-7841-94a1-bbf21365effb");
const previews=join(root,"checks",draft?"sample-sheets":"sheets");
await Promise.all([folder,previews].map(p=>fs.mkdir(p,{recursive:true})));
async function read(name){return JSON.parse(await fs.readFile(join(root,"metrics",name+".json"),"utf8"))}
const one=JSON.parse(await fs.readFile(join(first,"tables.json"),"utf8"));
const data={history:one.history.filter(r=>r.group==="A4"),trials:one.trials.sort((a,b)=>a.variant.localeCompare(b.variant))};
for(const k of ["scans","guard","terminals","stops","verification","timing","power"])data[k]=await read(k);
const choice=new Map(data.guard.map(r=>[[r.group,r.key,r.step].join("/"),r]));
const codes={visit:"平移",look:"补看",halt:"终止"};
const split=s=>s==="development"?"开发":"保留";
for(const r of data.scans){
  const b=choice.get([r.group,r.key,r.step].join("/"));
  r.b10=r.B10_heavy??null;r.b9=r.B9_heavy??null;r.b11=b.heavy??null;r.change=b.changed??null;
  r.before=codes[r.pre_type];r.after=codes[r.post_type];r.subset=split(r.split);
}
data.ends=data.terminals.map(r=>{
 const a=r.decisions.B9,b=r.decisions.B10;
 return {key:r.key,split:split(r.split),step:r.step,reason:r.causes==="no_site"?"无站点":"拒选",budget:r.budget,kind:codes[a.action.kind],
   heavy9:a.audit?.heavy,heavy10:b.audit?.heavy,cost9:a.audit?.cost,cost10:b.audit?.cost,
   move:a.audit?Number(!b.selected.original):null,pass:r.directions.admitted||0};
});
const route=await read("routes"),guard=await read("guard-stats");
const metricNames={heavy:"重档通过率",light:"轻档通过率",gain:"未知空间比例",cost:"命令数",distance:"位移 m"};
data.results=[];
for(const section of ["all","development","reserved","A4-90","D4-90"]){
 for(const metric of Object.keys(metricNames)){
   const item=arm=>(arm==="B11"?guard:route).find(r=>r.stratum===section&&r.metric===metric&&(arm==="B11"||r.arm===arm));
   for(const arm of ["B9","rank","B10","B11"]){
     const r=item(arm);
     data.results.push({...r,section:({all:"全部",development:"开发",reserved:"保留"})[section]||section,
                        name:metricNames[metric],arm:arm==="rank"?"仅重排":arm});
   }
 }
}
for (const t of data.stops)t.subset=split(t.split);
data.verify=data.verification.filter(t=>t.stratum==="all");
for (const t of data.timing)t.sample=t.scope==="four"?"四图":"中断";
if(!draft){
 data.closed=await read("closed");
 data.types=(await read("closed-stats")).filter(r=>r.metric==="fraction");
 data.edge=await read("edge-main");
}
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
const summary=sheet("两轮导览","A4 自主探索   /   两轮研究对照","先看实测与前缀，再看几何迁移。黄色提示行说明不能直接比较的结果。","I",32);
for(const c of "BCDEFGHI")R(summary,c+"1").format.columnWidth=c==="B"?24:15;
const names={history:"历史A4",trials:"机载配对",ends:"真实中断",scans:"扫描明细",results:"迁移统计",stops:"历史停止",
verify:"停止判据",closed:"几何闭环",types:"覆盖率",timing:"排序代价",power:"计划功效"};
names.edge="落点复核";
const numFields=["episode","pair","key"];
function detail(id,title,source,desc,definition){
  const fields=definition.split(/ (?=[a-z_][a-z_0-9]*\|)/).map(token=>token.split("|"));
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
detail("history","第一轮  /  A4 历史实测","上级 reports/tables.json · history","每行对应一个任务。成功与曾到达标为 1。原策略的已知成绩不计入新增实验。",
 "episode|任务号|11 name|目标|27 sr|成功|10 osr|曾到达|12 reason|原终止|22 steps|动作|11 calls|调用|11 spl|SPL|12|r collision|碰撞|10 split|分组|17");
detail("trials","第一轮  /  Gazebo 机载主试验","上级 reports/tables.json · trials","两种方法各 16 回合，同一配对号的数据来自相同任务设置。另有 3 次预试和 8 次补充试验。",
 "pair|配对号|10 variant|方案|10 success|成功|10 seed|种子|10 scene|场景|29 condition|条件|17 layout|方位|12 vlm_calls|调用次数 elapsed_s|用时秒|14|d path_length_m|路径米|14|d");
detail("ends","第二轮  /  真实中断点","metrics/terminals.json","只评估录制末端的下一步。空白表示无平移提议。B11 在这组记录上均保留原 B9。",
 "key|任务号|10 split|分组|10 step|采集|15 reason|原终止|12 budget|剩余动作 kind|接管方式 heavy9|B9 重档|14|p heavy10|B10 重档|14|p cost9|B9 命令 cost10|B10 命令 move|B10 换路 pass|可走方向");
detail("scans","第二轮  /  五图历史的前后配对","metrics/scans.json · guard.json","模拟连续拒选。平移标为 1。四图无平移时重档数据留空。面积为平方米。机位不是独立任务。",
 "key|任务|10 group|来源|12 subset|分组|10 step|采集|15 offset|已用步数 before|四图 after|五图 pre_move|四图平移 sensor_only|仅加图 paid|再扣费 post_move|再改航向 pre_free_m2|四图面积|15|d post_free_m2|五图面积|15|d b9|B9 重档|14|p b10|B10 重档|14|p b11|B11 重档|14|p change|B11 换路");
detail("results","第二轮  /  任务等权的几何指标","metrics/routes.json · guard-stats.json","差与区间均相对 B9。按任务号配对重抽。重档为 0.4 m 与正负 4 度。空白为不适用。",
 "section|分组|16 name|指标|20 arm|方案|14 n|状态数|12 tasks|任务数|12 mean|等权均值|15|r estimate|相对差值|15|r low|区间下界|15|r high|区间上界|15|r");
const rs=wb.worksheets.getItem("迁移统计");
for(let i=0;i<data.results.length;i+=20)R(rs,"G"+(7+i)+":J"+(18+i)).setNumberFormat(pct);
detail("stops","第二轮  /  实际停止位置","metrics/stops.json","各判据分别计数。1 代表该规则允许保留原停止。无新模型请求，拒绝原停止没有后续观测。",
 "key|任务号|11 group|来源|13 subset|分组|10 correct|原正确|12 repeat|重复三维点 baseline|独立机位 angle|方向差 veto|无冲突 surface|表面支持 mentions|导航报告 same_view|视角一致 overlap|框重合 near|三维相近");
const names2={repeat:"过去四站重复",baseline:"独立机位",angle:"方向差达 15 度",veto:"无深度冲突",veto_angle:"无大角度冲突",surface:"有深度支持",surface_angle:"大角度支持",mentions:"导航报告",same_view:"视角一致",overlap:"框重合",near:"三维相近"};
for(const r of data.verify)r.name=names2[r.rule];
detail("verify","第二轮  /  判据的误拦代价","metrics/verification.json","34 次停止，20 个任务。保留率和拦截率分别按存在正确与错误样本的任务等权。",
 "name|判据|23 right|原正确 kept|保留正确 wrong|原错误 blocked|拦截错误 keep_estimate|等权保留率|16|p block_estimate|等权拦截率|16|p tasks|任务数");
if(!draft){
 detail("closed","第二轮  /  机载 CPU 平面几何闭环","metrics/closed.json","每种子 8 个条件。偏差、近障、接触均为二元值。始终拒选，没有模拟语义识别。",
 "key|地图种子|17 family|场景|16 arm|方案|12 noisy|有偏差|12 hidden|初始未见 new|之后发现 fraction|新增覆盖|14|p actions|命令数|12 forward|前进次数|12 looks|补看数|12 near|近障|10 contact|接触|10 scans|观察数|11 reason|终止|22");
 detail("types","第二轮  /  配对地图覆盖对照","metrics/closed-stats.json","相对 B9 的差与区间。每张地图等权。no-look 为禁补看，all 表示三类地形合并。",
 "family|布局|17 noisy|有偏差|12 arm|方案|12 n|地图数 mean|平均覆盖|15|p estimate|相对差|15|p low|区间下界|15|p high|区间上界|15|p higher|提高 equal|相同 lower|降低");
 detail("edge","补充研究  /  新种子的落点复核","metrics/edge-main.json","候选否决数指落点周围观测不足的候选。48 个新种子，每种子 4 条。开发反例不计入。",
 "key|地图种子|17 family|场景|16 arm|方案|12 noisy|有偏差|12 hidden|初始未见 new|之后发现 fraction|新增覆盖|14|p actions|命令数|12 forward|前进次数|12 looks|补看数|12 near|近障|10 contact|接触|10 vetoes|否决候选|14 reason|终止|22");
}
detail("timing","第二轮  /  等价提前终止","metrics/timing.json","两种实现的选择逐一比较。只测候选重排，时延单位为毫秒。前四图与真实末端中断分开列示。",
 "platform|平台|12 sample|样本|13 arm|方案|12 n|状态数|12 full|原检查数|14|i checked|新检查数|14|i full_ms_p50|原中位|14|d bounded_ms_p50|新中位|14|d full_ms_p95|原 P95|14|d bounded_ms_p95|新 P95|14|d");
detail("power","未来计划  /  成对成功率差的理论检验能力","metrics/power.json","双侧显著性水平 0.05。假设独立同分布。不一致指一胜一负。空白为 1200 题以内未达 80%。",
 "discordance|不一致率|15|p effect|假设真实差|17|p conditional_win|条件胜率|16|p power_51|51 题检出率|18|p power_102|102 题检出率|18|p power_204|204 题检出率|18|p first80|首达 80% 题数|18");
const s=summary;
heading(s,5,"I","01   第一轮实测   /   三类样本分开看");
headers(s,6,["样本","回合数","成功","成功率","曾到达","动作或观测","平台","分组"]);
const binary=(ref,n)=>'IF(AND(COUNT('+ref+')='+n+',COUNTIF('+ref+',0)+COUNTIF('+ref+',1)='+n+'),SUM('+ref+'),"待核")';
for(const [i,label,ref,n] of [[7,"A4 历史","'历史A4'!D7:D57",51],[8,"B0 主试验","'机载配对'!D7:D22",16],[9,"B8 主试验","'机载配对'!D23:D38",16]]){
 put(s,"B"+i,label);formula(s,"C"+i,"=COUNT("+ref+")");formula(s,"D"+i,"="+binary(ref,n));
 formula(s,"E"+i,'=IF(ISNUMBER(D'+i+'),D'+i+'/C'+i+',"待核")',pct);
 put(s,"G"+i,i===7?"离散":"连续");put(s,"H"+i,i===7?"UAV-ON":"Gazebo");put(s,"I"+i,i===7?"CabinLake":"16 组配对");
}
formula(s,"F7","="+binary("'历史A4'!E7:E57",51));
heading(s,11,"I","02   第二轮几何迁移   /   只比较四图可以平移的机位，每个任务等权");
headers(s,12,["方案","机位","任务","重档通过","相对 B9","下界","上界","未知比例"]);
for(let i=0;i<4;i++){
 put(s,"B"+(13+i),data.results[i].arm);
 for(const [c,k,plus] of [["C","E",0],["D","F",0],["E","G",0],["F","H",0],["G","I",0],["H","J",0],["I","G",8]]){
   const ref="'迁移统计'!"+k+(7+i+plus);
   formula(s,c+(13+i),'=IF(ISNUMBER('+ref+'),'+ref+',"待核")',c<"E"?"0":pct);
 }
}
heading(s,18,"I","03   录像末端与第五视角   /   不推算新增成功数");
headers(s,19,["真实中断","允许平移","建议补看","换路","扫描数","四图平移","五图平移","实际停止"]);
for(const [c,f] of [["B","COUNT('真实中断'!B7:B28)"],["C",'COUNTIF(\'真实中断\'!G7:G28,"平移")'],["D",'COUNTIF(\'真实中断\'!G7:G28,"补看")'],
 ["E",binary("'真实中断'!L7:L28",10)],["F","COUNT('扫描明细'!B7:B475)"],["G",binary("'扫描明细'!I7:I475",469)],
 ["H",binary("'扫描明细'!L7:L475",469)],["I","COUNT('历史停止'!B7:B40)"]])formula(s,c+"20","="+f);
heading(s,22,"I","04   下一步   /   保留 B0、B9、B8 正式对照，暂无新增在线成绩");
for(const [i,line] of [[23,"B10 在扰动下更稳定，代价是缩短路线并降低未知区域比例。B11 的动作和收益约束限制了换路次数。"],
 [24,"优先验证 B9 是否能把录像末端的恢复机会转化为任务成功。机载平面几何试验只验证探索行为。"],
 [26,"重档模拟 32 个方向与偏航组合。区间基于 10,000 次按任务重抽。保留组已知历史成绩。"],
 [27,"机载配对为第一轮真实 Gazebo 闭环。几何闭环使用合成深度和连续拒选，不计模型调用。"],
 [28,"阈值判断只在历史停止点比较。6 次误停都在开发组，不能从内部保留组估计拦截率。"],
 [30,"各表第 5 行给出原始文件。空白表示不适用或缺少有效观测。筛选不会改变总表统计。"]])put(s,"B"+i,line);
R(s,"B26:I28").format.fill="#FFF3E0";
s.freezePanes.freezeRows(3);
wb.recalculate();
const file=join(previews,"two-rounds.xlsx");
await (await SpreadsheetFile.exportXlsx(wb)).save(file);
const saved=await SpreadsheetFile.importXlsx(await FileBlob.load(file));
const lookup=(name,range)=>saved.worksheets.getItem(name).getRange(range);
const get=key=>lookup("两轮导览",key).values[0][0];
const expected={C7:51,D7:11,F7:22,D8:14,D9:12,E7:11/51,E8:14/16,E9:12/16,C13:288,D13:44,
 E13:data.results[0].mean,F15:data.results[2].estimate,I16:data.results[11].mean,B20:22,C20:10,D20:12,E20:3,F20:469,G20:288,H20:287,I20:34};
function verify(){
 for(const [key,val] of Object.entries(expected)){
   assert(lookup("两轮导览",key).formulas[0][0]&&Math.abs(get(key)-val)<1e-8,key+" got "+get(key));
 }
}
verify();
for(const [i,t] of tabs.entries()){
 assert.equal(saved.worksheets.getItemAt(i).name,t.name);
 const cells=lookup(t.name,"A1:"+t.end+t.rows).values.flat();
 assert(!cells.some(v=>typeof v==="string"&&/^(#REF!|#NULL!|#VALUE!|#N\/A|#DIV\/0!|#NAME\?|#NUM!|待核$)/.test(v)),t.name);
 const blob=await saved.render({sheetName:t.name,range:"A1:"+t.end+Math.min(t.rows,i===0?32:10),scale:1,format:"png"});
 await fs.writeFile(join(previews,String(i).padStart(2,"0")+".png"),new Uint8Array(await blob.arrayBuffer()));
}
const test=lookup("扫描明细","I7"), orig=test.values[0][0];
for(const x of [null,2,1,0]){
 test.values=[[x]];saved.recalculate();
 if(x===null||x>1)assert.equal(get("G20"),"待核");else assert.equal(get("G20"),288-orig+x);
}
test.values=[[orig]];saved.recalculate();verify();
await fs.copyFile(file,join(folder,"两轮研究对照.xlsx"));
console.log("Reopened and verified",tabs.length,"tabs",Object.keys(expected).length,"formula checks and edit probes");
