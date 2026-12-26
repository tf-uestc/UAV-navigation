"""Publish a fixed allowlist of aggregate tables and two plates, plus local Markdown."""
import argparse
from pathlib import Path
import re
import shutil

from analysis_utils import ROOT

DOCS = Path("docs/adaptive")
SOURCES = {
    "history.csv": "baseline/historical.csv",
    **{name+".csv": "metrics/anchor/"+name+".csv" for name in
       ("variants","paired","intervals","latency","prefix","gap_summary")},
    **{name+".csv": "ablations/anchor/"+name+".csv" for name in
       ("pose_stress","robust_summary","support_check","sensitivity_deltas")},
    **{name+".csv": "jetson/summary/"+name+".csv" for name in
       ("totals","deltas","triple_totals","bill")},
    "23-ablation.png":"figures/23-ablation.png",
    "33-prefixes.png":"figures/33-prefixes.png",
}
LOCAL = {"report.md":"综合研究报告.md","design.md":"算法设计.md",
         "next.md":"下一阶段.md","reproduce.md":"复现教程.md"}


def local_link(match):
    ref = match[1]
    if ref.startswith(("https://","http://","#")):
        return match[0]
    if ref in LOCAL:
        dest = LOCAL[ref]
    elif ref.startswith("evidence/"):
        dest = "../"+SOURCES[ref.split("/")[1]]
    elif ref.startswith("next/") and ref.endswith(".csv"):
        dest = "../configs/"+ref
    elif ref in ("source-index.md","literature.md"):
        dest = "../literature/"+ref
    else:
        dest = "../../adaptive/docs/adaptive/"+ref
    return "]("+dest+")"


def publish(local_only):
    reports = ROOT/"reports"
    reports.mkdir(exist_ok=True)
    if not local_only:
        public = DOCS/"evidence"
        public.mkdir(exist_ok=True)
        for name,src in SOURCES.items():
            if name.endswith(".png"):
                shutil.copyfile(ROOT/src,public/name)
            else:
                clean_table(ROOT/src,public/name)
        for name in ("queue.csv","forecast.csv"):
            clean_table(ROOT/"configs/next"/name,DOCS/"next"/name)
    for name,out in LOCAL.items():
        body=(DOCS/name).read_text(encoding="utf8")
        body=re.sub(r"\]\(([^)]+)\)",local_link,body)
        if name=="report.md":
            body=body.replace("\n\n", "\n\n[交互报告](index.html) · [Excel 汇总](实验汇总.xlsx) · "
                              "[图表索引](../figures/index.csv) · [视频索引](../videos/index.csv)\n\n",1)
        (reports/out).write_text(body,encoding="utf8")
    print("local reports",len(LOCAL),"public files",0 if local_only else len(SOURCES)+2)


def clean_table(source,out):
    text=source.read_text(encoding="utf-8-sig")
    with out.open("w",encoding="utf8",newline="\n") as f:
        f.write(text)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--local",action="store_true",help="do not touch Git evidence")
    publish(p.parse_args().local)
