"""Aggregate the 112-trial paired matrix: success / time / API calls / path length,
per-family breakdown, McNemar + Holm against policy A, and figures."""
import argparse
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager

import scene_specs

POLICIES = list("ABCDEFG")
FONT = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"


def load(root):
    rows = []
    for g in sorted(root.glob("*-attempt*/grade.json")):
        d = json.loads(g.read_text())
        r = d["row"]
        r["_folder"] = str(g.parent)
        rows.append(r)
    return rows


def episode_key(r):
    return (r.get("scene", "two_room_backpacks"), r["condition"], r["layout"], r["seed"])


def binom_two_sided(b, c):
    n = b + c
    if n == 0:
        return 1.0
    k = min(b, c)
    tail = sum(math.comb(n, i) for i in range(0, k + 1)) / (2 ** n)
    return min(1.0, 2 * tail)


def holm(pvals):
    order = sorted(range(len(pvals)), key=lambda i: pvals[i])
    adj = [0.0] * len(pvals)
    running = 0.0
    m = len(pvals)
    for rank, i in enumerate(order):
        running = max(running, (m - rank) * pvals[i])
        adj[i] = min(1.0, running)
    return adj


def mean(vals):
    vals = [v for v in vals if v is not None]
    return round(sum(vals) / len(vals), 3) if vals else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("root", type=Path)
    ap.add_argument("--out", type=Path, default=None)
    a = ap.parse_args()
    out = a.out or a.root
    out.mkdir(parents=True, exist_ok=True)
    if Path(FONT).exists():
        prop = font_manager.FontProperties(fname=FONT)
        if hasattr(font_manager.fontManager, "addfont"):
            font_manager.fontManager.addfont(FONT)
        else:  # matplotlib < 3.2
            font_manager.fontManager.ttflist.append(
                font_manager.FontEntry(fname=FONT, name=prop.get_name()))
        plt.rcParams["font.family"] = prop.get_name()
    rows = load(a.root)
    scored = [r for r in rows if r.get("success") is not None]
    by_pol = {p: [r for r in scored if r["policy"] == p] for p in POLICIES}
    summary = {}
    for p in POLICIES:
        rs = by_pol[p]
        ok = [r for r in rs if r["success"]]
        summary[p] = dict(n=len(rs), success=len(ok),
                          rate=round(len(ok) / len(rs), 3) if rs else None,
                          elapsed_s=mean([r["elapsed_s"] for r in ok]),
                          vlm_calls=mean([r["vlm_calls"] for r in rs]),
                          path_length_m=mean([r["path_length_m"] for r in ok]))
    families = sorted({(r.get("scene"), r["condition"].split("-")[0]) for r in scored})
    fam_table = {}
    for scene, cond in families:
        fam_table["%s/%s" % (scene, cond)] = {
            p: sum(1 for r in by_pol[p] if r.get("scene") == scene and r["condition"].split("-")[0] == cond and r["success"])
            for p in POLICIES}
    # McNemar vs A over shared episodes
    eps = sorted({episode_key(r) for r in scored})
    idx = {(episode_key(r), r["policy"]): r for r in scored}
    comparisons = []
    for p in POLICIES[1:]:
        b = c = 0
        for e in eps:
            ra, rp = idx.get((e, "A")), idx.get((e, p))
            if not ra or not rp:
                continue
            if ra["success"] and not rp["success"]:
                b += 1
            elif rp["success"] and not ra["success"]:
                c += 1
        comparisons.append(dict(pair="A-vs-" + p, b=b, c=c, p=binom_two_sided(b, c)))
    adj = holm([x["p"] for x in comparisons])
    for x, q in zip(comparisons, adj):
        x["p_holm"] = round(q, 4)
    result = dict(n_trials=len(rows), n_scored=len(scored),
                  n_infra=len(rows) - len(scored), per_policy=summary,
                  per_family=fam_table, mcnemar_vs_A=comparisons)
    (out / "summary.json").write_text(json.dumps(result, ensure_ascii=False, indent=1))

    # figure 1: success heatmap policy x family
    fig, ax = plt.subplots(figsize=(10, 4.2))
    names = list(fam_table)
    mat = [[fam_table[f][p] for f in names] for p in POLICIES]
    im = ax.imshow(mat, cmap="YlGn", vmin=0, vmax=2, aspect="auto")
    ax.set_xticks(range(len(names)))
    ax.set_xticklabels([n.replace("_backpacks", "") for n in names], rotation=30, ha="right", fontsize=8)
    ax.set_yticks(range(7))
    ax.set_yticklabels(POLICIES)
    for i in range(7):
        for j in range(len(names)):
            ax.text(j, i, str(mat[i][j]), ha="center", va="center", fontsize=9)
    ax.set_title("Success count per policy per family (max 2)")
    fig.colorbar(im, ax=ax, shrink=.8)
    fig.tight_layout()
    fig.savefig(out / "success-heatmap.png", dpi=150)
    plt.close(fig)

    # figure 2: four metrics per policy
    fig, axes = plt.subplots(1, 4, figsize=(14, 3.4))
    metrics = [("rate", "Success rate"), ("elapsed_s", "Task time (s, success)"),
               ("vlm_calls", "API calls"), ("path_length_m", "Path length (m, success)")]
    for ax, (key, title) in zip(axes, metrics):
        vals = [summary[p][key] or 0 for p in POLICIES]
        ax.bar(POLICIES, vals, color="#4C78A8")
        ax.set_title(title, fontsize=10)
        for i, v in enumerate(vals):
            ax.text(i, v, str(v), ha="center", va="bottom", fontsize=8)
    fig.tight_layout()
    fig.savefig(out / "metrics-per-policy.png", dpi=150)
    plt.close(fig)

    # figure 3: top-down trajectories per family (mirror left), all policies
    fig, axes = plt.subplots(2, 4, figsize=(16, 8))
    for ax, (scene, cond) in zip(axes.ravel(), families):
        g = scene_specs.geometry(scene, 20261210, False, cond)
        for p in POLICIES:
            r = idx.get(((scene, cond + "-left", "left", 20261210), p))
            if not r:
                continue
            tj = Path(r["_folder"]) / "flight" / "truth-trajectory.json"
            if not tj.exists():
                continue
            pts = json.loads(tj.read_text()).get("rows", [])
            if pts:
                ax.plot([q[1] for q in pts], [q[2] for q in pts], label=p, lw=1.2)
        ax.plot([g["red"][0]], [g["red"][1]], "r*", ms=12)
        ax.set_title("%s / %s" % (scene.replace("_backpacks", ""), cond), fontsize=9)
        ax.set_aspect("equal")
        ax.grid(alpha=.3)
    axes[0][0].legend(fontsize=7, ncol=7, loc="upper left")
    fig.tight_layout()
    fig.savefig(out / "trajectories-per-family.png", dpi=150)
    plt.close(fig)
    print(json.dumps(result["per_policy"], ensure_ascii=False))
    print("figures + summary.json written to", out)


if __name__ == "__main__":
    main()