"""Package a private local evidence viewer and a compact public chart-only version."""
import argparse
import base64
from collections import defaultdict
import json
from pathlib import Path
import re

from navigation_core.perception.prompt_decision import prompt, REPAIR
from adapters.airsim.preview import preview
from .common import ARMS, csv_rows, read, paths, folder, save
from .metrics import LABELS

UI = Path(__file__).with_name("viewer.html")
ACTIONS = {"SELECT": "选点", "CHECK": "复核", "LOOK": "补看", "HALT": "中断", "AUTO": "程序补选"}


def data_uri(p):
    mime = "png" if p.suffix == ".png" else "jpeg"
    return "data:image/"+mime+";base64,"+base64.b64encode(p.read_bytes()).decode("ascii")


def featured(rows, order):
    a = order[0]
    cases = {"26-004":"编号有效，路径仍缺证据", "03-010":"从空选转为复核", "47-002":"首步有支持，整段仍要检查"}
    def pick(text, pred):
        for key,record in sorted(rows.items()):
            if key not in cases and record[a]["group"]=="main" and pred(record):
                cases[key] = text
                return
    pick("新提议通过首步检查", lambda x:x[a]["supported_move"] and not x["A4"]["evidence5"])
    pick("原本有依据的选择被改变", lambda x:x["A4"]["evidence5"] and not x[a]["evidence5"])
    pick("偏好与补看出现分歧", lambda x:x["P3"]["look"] and x["P3"]["nsites"] and x["P1"]["select"])
    pick("目标框需要二次核验", lambda x:x[a]["severe"] and x[a]["error_m"] is not None)
    pick("没有候选时如何决策", lambda x:not x[a]["nsites"])
    return cases


def sample(f, key, heading, records, details, options, images):
    v = read(f/"views.json")
    x, y, z, yaw = v["origin"]
    point = lambda p: [round(400+(p[0]-x)*8,2), round(400-(p[1]-y)*8,2)]
    out = dict(title=heading,subject=v["task"]["subject"].split(". Size")[0][:80],
               group=records["P1"]["group"], options={}, decisions={})
    if images:
        out["map"] = data_uri(f/"map.png")
        out["photos"] = [data_uri(f/("view%d.jpg" % j)) for j in range(4)]
    for site in read(f/"choices.json"):
        label = site["id"]
        path = site["route"] or [[site["x"],site["y"]]]
        actions, poses = preview(v["origin"],path)
        first = next((i+1 for i,a in enumerate(actions) if a == "forward"),0)
        props = options[key,label]
        out["options"][label] = dict(fr=props["first_reason"],full=props["full_reason"], length=props["length"],
             gain=props["gain"], path=[point([x,y])]+[point(q) for q in path],
             pos=point([site["x"],site["y"]]),step=point(poses[first]))
    for arm, r in records.items():
        d = details[arm]
        out["decisions"][arm] = dict(intent=r["intent"],chosen=r["selected"],site=r["last_site_raw"],
            verdict=r["diagnosis"],calls=r["calls"],box=d["target"],scores=d["scores"],
            error=r["error_m"], first_fault=r["first_fault"],source=r["source"],
            reason=d["reason"] if images else "")
    return out


def templates(version):
    ctx = dict(subject="<task description>",location=["<x>","<y>"],candidates=[
        dict(id=k,x="<x>", y="<y>",bearing="<bearing>",path_m="<path_m>",gain="<gain>") for k in "ABC"])
    return {arm:prompt(ctx,arm,version) for arm in ARMS}


def build(root, old, out, images):
    stats = read(root/"audit/metrics.json")
    dataset = read(root/"audit/paired.json")
    details = read(root/"audit/paired-detail.json")
    options = {(r["state"],r["site"]):r for r in read(root/"audit/routes.json")}
    index = paths(old)
    bykey = defaultdict(dict)
    for r in dataset:
        bykey[r["key"]][r["arm"]] = r
    cases = featured(bykey,stats["order"])
    examples = {k:sample(folder(index,k),k,v,bykey[k],details[k],options,images) for k,v in cases.items()}
    readout = [[k, batch["A4"]["group"],batch["A4"]["nsites"],batch["A4"]["hist_success"],
                *[[r["intent"], r["selected"] or "",r["diagnosis"],r["evidence5"],r["calls"]] for r in
                  (batch[a] for a in LABELS)]] for k,batch in sorted(bykey.items())]
    freeze = read(root/"protocol/freeze.json")
    sensitivity = {t:csv_rows(root/("tables/"+t+".csv")) for t in
                   ("format-sensitivity", "shared-sites", "ranking-check", "score-audit","visibility")}
    packet = dict(stats=stats, examples=examples, ledger=readout, sensitivity=sensitivity,
                  development=csv_rows(root/"tables/development.csv"),
                  prompts=templates(freeze["version"]), repairs=REPAIR, private=images, version=freeze["version"],
                  code=freeze["git"][:8], source=read(root/"audit/check.json"))
    block = json.dumps(packet, ensure_ascii=False, allow_nan=False, separators=(",",":")).replace("<",r"\u003c")
    page = UI.read_text(encoding="utf8").replace("@@EMBED@@", block)
    if not images and re.search(r"data:image/(?:png|jpeg);base64,",page):
        raise ValueError("public version must omit scene files")
    out.parent.mkdir(parents=True,exist_ok=True)
    out.write_bytes(page.encode())
    print(out.name, out.stat().st_size, len(readout), len(examples), "local" if images else "public")
    if images:
        save(root/"audit/featured.json",cases)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for key in ("root","old","out"):
        p.add_argument(key,type=Path)
    p.add_argument("--private-images",action="store_true")
    args=p.parse_args()
    build(args.root,args.old,args.out,args.private_images)
