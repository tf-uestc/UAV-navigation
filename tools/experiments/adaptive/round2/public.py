"""Compact public tables and a vector plot. Do not publish the archives or the trace bundle."""
from html import escape
from pathlib import Path

from benchmarks.replay.dataset import read,table
from .summarize import METRICS

DEST = Path("docs/adaptive/round2")


def get(name):
    return read(METRICS/(name+".json"))


def chart(rows):
    s = ['<svg xmlns="http://www.w3.org/2000/svg" width="960" height="380" viewBox="0 0 960 380" '
         'role="img" aria-labelledby="title desc">',
         '<title id="title">重档通过率与预计未知空间比例的相对变化</title>',
         '<desc id="desc">相对 B9 的差，单位为百分点。误差线为按任务配对重抽的百分位区间。</desc>',
         '<rect width="960" height="380" fill="#f8fafb" rx="12"/>',
         '<g font-family="system-ui, Microsoft YaHei, sans-serif">']
    ink,gray = "#18364c","#546879"
    def label(x,y,text,size=15,c=ink,weight=400,align="start"):
        s.append(f'<text x="{x:.1f}" y="{y}" font-size="{size}" fill="{c}" font-weight="{weight}" '
                 f'text-anchor="{align}">{escape(text)}</text>')
    def line(x,y,u,v,c,w=1):
        s.append(f'<path d="M{x:.1f} {y}L{u:.1f} {v}" stroke="{c}" stroke-linecap="round" stroke-width="{w}"/>')
    label(32,43,"同一四图输入下的配对差值",24,ink,700)
    label(928,42,"288 个位置，44 题等权",15,gray,400,"end")
    line(32,65,928,65,"#dce6e9")
    for j,(metric,title,lo,hi,ticks) in enumerate([
            ("heavy","重档通过率",-1,14,[0,4,8,12]),("gain","预计未知空间比例",-5,1.4,[-4,-2,0,1])]):
        x0 = 154+404*j
        def sx(z):
            return x0+335*(z-lo)/(hi-lo)
        label(x0,103,title,18,ink,700)
        for t in ticks:
            line(sx(t),120,sx(t),292,"#8ca1ac" if t==0 else "#dde5e9")
            label(sx(t),316,str(t),13,gray,400,"middle")
        for i,(arm,name,c) in enumerate([("rank","仅重排","#835075"),("B10","B10","#3060a8"),("B11","B11","#087c73")]):
            a = next(r for r in rows if r["arm"]==arm and r["metric"]==metric and r["stratum"]=="all")
            m,l,h = [a[k]*100 for k in ("estimate","low","high")]
            y = 156+i*59
            if j==0:
                label(36,y+5,name,16,c,600)
            line(sx(l),y,sx(h),y,c,4)
            s.append(f'<circle cx="{sx(m):.1f}" cy="{y}" r="6" fill="{c}" stroke="white" stroke-width="1.5"/>')
            label(sx(m),y-13,f"{m:+.2f}",14,c,700,"middle")
    label(32,356,"相对 B9 的变化，单位为百分点。线段表示 10,000 次按题配对重抽的 95% 区间。",14,gray)
    s.append("</g></svg>")
    (DEST/"transfer.svg").write_text("\n".join(s)+"\n",encoding="utf8")


def main():
    methods = get("routes")+ [dict(r,arm="B11") for r in get("guard-stats") if r["stratum"]!="terminal"]
    selected = [r for r in methods if r["metric"] in ("heavy","light","gain","cost","distance")
                and r["stratum"] in ("all","development","reserved","A4-90","D4-90")]
    chart(selected)
    table(DEST/"transfer.csv",selected)
    for name in ("verification","transitions","timing","closed-stats","power","sensitivity","edge-stats"):
        rows=get(name)
        if name=="closed-stats":
            rows=[r for r in rows if r["metric"]=="fraction" or r["family"]=="all"]
        if name=="transitions":
            rows=[r for r in rows if "." not in r["stratum"]]
        if name=="edge-stats":
            rows=[r for r in rows if r["family"]=="all"]
        table(DEST/(name+".csv"),rows)
    for path in DEST.glob("*.csv"):
        path.write_bytes(path.read_bytes().replace(b"\r\n",b"\n"))


if __name__=="__main__":
    main()
