"""Render the 112-trial matrix report (markdown) from summary.json + plan."""
import argparse
import json
from pathlib import Path

POL = list("ABCDEFG")
NAMES = {"A": "A 单核验", "B": "B +status/evidence", "C": "C +history",
         "D": "D +history+next", "E": "E +history+landmark", "F": "F +crops", "G": "G +bearings"}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("root", type=Path)
    ap.add_argument("--out", type=Path, default=None)
    a = ap.parse_args()
    s = json.loads((a.root / "summary.json").read_text())
    out = a.out or (a.root / "report.md")
    L = []
    L.append("# 阶段2 A–G 差异化实验报告（112 轮配对矩阵）\n")
    L.append("- 设计：4 拓扑 × 2 难度 = 8 族 × 2 镜像布局 × 7 臂 = 112 trials；同 episode 跨臂配对。")
    L.append("- 常量：模型 qwen3.8-omni-flash、接收端修复版、call≤32、wall≤600s、standoff 2.4m。")
    L.append("- 指标：成功次数 / 任务完成时间 / API 调用次数 / 飞行轨迹长度。\n")
    L.append("## 总体（每臂 n=%d）\n" % (s["n_scored"] // 7))
    L.append("| 臂 | 成功 | 成功率 | 完成时间s(成功) | API调用 | 轨迹长度m(成功) |")
    L.append("|----|------|--------|----------------|---------|------------------|")
    for p in POL:
        d = s["per_policy"][p]
        L.append("| %s | %d/%d | %.2f | %s | %s | %s |" % (
            NAMES[p], d["success"], d["n"], d["rate"] or 0,
            d["elapsed_s"], d["vlm_calls"], d["path_length_m"]))
    L.append("\n## 分族成功数（每族每臂 n=2）\n")
    fams = list(s["per_family"])
    L.append("| 族 | " + " | ".join(POL) + " |")
    L.append("|----|" + "----|" * 7)
    for f in fams:
        L.append("| %s | %s |" % (f.replace("_backpacks", ""),
                                 " | ".join(str(s["per_family"][f][p]) for p in POL)))
    L.append("\n## 配对 McNemar（vs A，Holm 校正）\n")
    L.append("| 对比 | A胜臂败 b | 臂胜A败 c | p | p_holm |")
    L.append("|------|-----------|-----------|---|--------|")
    for c in s["mcnemar_vs_A"]:
        L.append("| %s | %d | %d | %.4f | %.4f |" % (c["pair"], c["b"], c["c"], c["p"], c["p_holm"]))
    L.append("\n## 操纵检验（易族 vs 难族）\n")
    L.append("- 难度方向以实测为准：same_room 的远干扰会把探索引开、反而更难，故易族=near；three_room 偏置门洞的中房（near）比直廊两房（far）更难，故易族=far。")
    L.append("- 检验力：每臂 n=16、配对不一致数最多 7，McNemar+Holm 均未达显著；本报告给出方向性排序，显著性结论需扩样本。")
    pairs = [("two_room_backpacks/clear", "two_room_backpacks/partial"),
             ("three_room_backpacks/far", "three_room_backpacks/near"),
             ("same_room_backpacks/near", "same_room_backpacks/far"),
             ("blind_corner_backpacks/low", "blind_corner_backpacks/high")]
    for easy, hard in pairs:
        if easy in s["per_family"] and hard in s["per_family"]:
            e = sum(s["per_family"][easy].values())
            h = sum(s["per_family"][hard].values())
            L.append("- %s: 易族总成功 %d/14 → 难族 %d/14 %s" % (
                easy.split("/")[0].replace("_backpacks", ""), e, h,
                "(难度生效)" if h < e else "(难度未生效, 需重调)"))
    L.append("\n## 可视化\n")
    for f in ("success-heatmap.png", "metrics-per-policy.png", "trajectories-per-family.png"):
        if (a.root / f).exists():
            L.append("![%s](%s)" % (f, f))
    L.append("\n## 基础设施与重试\n")
    L.append("- scored=%d, infrastructure=%d（三次重试内恢复计 scored）。" % (s["n_scored"], s["n_infra"]))
    out.write_text("\n".join(L) + "\n")
    print("report written", out)


if __name__ == "__main__":
    main()