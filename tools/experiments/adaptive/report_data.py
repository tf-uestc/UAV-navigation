"""Build sanitized offline browser inputs and type-stable tables for workbook.mjs."""
import json
from pathlib import Path

from analysis_utils import ROOT, by, mean, q, read, rows, save

HERE = Path(__file__).resolve().parent
OUT = ROOT / "reports"


def keep(seq, keys):
    return [{k:row[k] for k in keys.split()} for row in seq]


def main():
    OUT.mkdir(exist_ok=True)
    hist = [r for f in sorted((ROOT/"diagnostics/records").glob("*.json")) for r in read(f)["episodes"]]
    hist.sort(key=lambda r:(int(r["episode"]), r["group"]))
    assert len(hist) == 204
    jet = ROOT / "jetson/summary"
    anchor = ROOT / "metrics/anchor"
    pre = list(rows(ROOT/"replay/anchor-prefix/summary.csv"))
    for r in pre:
        for k in ("exact","steps","calls","matched","success","observations"):
            r[k] = int(r[k])
    tasks = read(anchor/"task_variants.json")
    variants = [r for r in read(anchor/"variants.json") if r["split"] == "all"]
    trials = read(jet/"graded.json")
    extra = read(jet/"extra_attempts.json")
    overview = read(jet/"preflight.json")
    devices = read(jet/"resources.json") + read(jet/"extra_resources.json")
    per_trial = []
    for tr, samples in sorted(by(devices,"trial").items()):
        item = dict(trial=tr, samples=len(samples))
        for k in ("cpu_pct","gpu_pct","ram_mib","cpu_c","gpu_c"):
            values = [r[k] for r in samples if r[k] is not None]
            item.update({k:mean(values), k+"_p95":q(values,.95), k+"_max":max(values,default=None)})
        per_trial.append(item)
    assert len(per_trial)==40
    queue = read(ROOT/"configs/next/queue.json")
    films = [r for r in read(ROOT/"videos/index.json") if r["copy"]]
    tables = dict(history=hist, variants=variants, tasks=tasks, prefix=pre, trials=trials,
                  extra=extra, pilots=overview, resources=per_trial, queue=queue, costs=read(jet/"costs.json"),
                  timing=read(anchor/"latency.json"), forecast=read(ROOT/"configs/next/forecast.json"),
                  sweep=read(ROOT/"ablations/anchor/sweep.json"), paired=read(jet/"deltas.json"))
    save(OUT / "tables.json", tables)
    packets = dict(history=keep(hist,"episode group split size name cause sr osr start_m steps turns calls missed"),
                   tasks=keep(tasks,"episode variant states executable move_ok moves looks first_change stop_ok stop_bad"),
                   prefix=keep(pre,"episode variant exact matched steps calls issue last_step"),
                   variants=keep(variants,"variant executable states move_ok moves looks repair escape stop_ok stop_bad"),
                   jet=keep(trials+extra,"variant pair condition layout success reason elapsed_s vlm_calls target_error_m"),
                   films=keep(films,"trial n sim0 sim1"), figures=read(ROOT/"figures/index.json"))
    template = (HERE / "report.html").read_text(encoding="utf-8")
    payload = json.dumps(packets, ensure_ascii=False, separators=(",",":"), allow_nan=False)
    (OUT/"index.html").write_text(template.replace("__REPORT_DATA__",payload.replace("<",r"\u003c")),encoding="utf8")
    print({k:len(v) for k,v in packets.items()})


if __name__=="__main__":
    main()
