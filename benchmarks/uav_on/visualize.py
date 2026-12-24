"""Render completed UAV-ON trials as a static UTF-8 HTML report (standard library)."""

import argparse
from html import escape
import json
from pathlib import Path

from .evaluator import summarize


def trajectory(trace):
    # NED north is screen up and east is screen right. One isotropic scale per tile.
    pts = [(step["ned"][1], -step["ned"][0]) for step in trace]
    xs, ys = zip(*pts)
    span = max(max(xs) - min(xs), max(ys) - min(ys), 1)
    scale = 124 / span
    points = [
        (80 + (x - (max(xs) + min(xs)) / 2) * scale, 80 + (y - (max(ys) + min(ys)) / 2) * scale)
        for x, y in pts
    ]
    line = " ".join("%.2f,%.2f" % p for p in points)
    return (
        '<svg viewBox="0 0 160 160" role="img" aria-label="水平航迹">'
        '<path d="M80 6V154M6 80H154" stroke="#e0e9ec"/>'
        f'<polyline points="{line}" stroke="#16495e" stroke-width="2" fill="none"/>'
        '<circle cx="%.2f" cy="%.2f" r="5" fill="#008475"/>'
        % points[0]
        + '<circle cx="%.2f" cy="%.2f" r="3" fill="#d05025"/>' % points[-1]
        + "</svg>"
    )


def render(root, output):
    cards, rows = [], []
    plan = json.loads((root / "manifest.json").read_bytes())
    title = escape(" / ".join(plan[k] for k in ("scene", "policy", "mode")))
    for key in plan["episodes"]:
        dest = root / "episodes" / key
        if not (dest / "result.json").exists():
            continue
        row = json.loads((dest / "result.json").read_bytes())
        trace = json.loads((dest / row["attempt"] / "actions.json").read_bytes())
        rows.append(row)
        status = "成功" if row["sr"] else "仅曾到达" if row["osr"] else "未到达"
        cards.append(
            f"<article><b>#{escape(key)} · {status}</b>{trajectory(trace)}"
            f"{escape(row['reason'])} · {row['steps']} 步<br>"
            f"终距 {row['dts']:.2f} m · 路程 {row['path_m']:.2f} m</article>"
        )
    if not rows:
        raise ValueError("no completed trials")
    s = summarize(rows)
    html = f"""<!doctype html><html lang="zh"><meta charset="utf-8"><title>{title}</title>
<style>body{{max-width:1100px;margin:3em auto;padding:1em;background:#f0f5f5;color:#163745;font:16px/1.6 sans-serif}}
section{{display:grid;grid-template-columns:repeat(auto-fit,minmax(180px,1fr));gap:12px}}
article{{background:white;padding:16px;border-radius:10px;font-size:14px}}svg{{width:100%}}</style>
<h1>{title}</h1><h2>完成 {len(rows)}/{len(plan["episodes"])} · SR {s["sr"]:.2%} · OSR {s["osr"]:.2%}
 · DTS {s["dts"]:.2f} m · SPL {s["spl"]:.2%}</h2>
<p>统计仅含已完成任务。航迹按水平面投影，上北右东，绿点为起点，橙点为终点。各图独立缩放，垂直运动和原地转向未展开。</p>
<section>{"".join(cards)}</section></html>"""
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(html, encoding="utf-8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()
    render(args.root, args.out)
