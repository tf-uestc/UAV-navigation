"""Recover the candidate sets actually available at recording end, without new imagery."""
from pathlib import Path
from time import perf_counter

from benchmarks.replay.dataset import catalog, read, rows, save, table
from benchmarks.replay.episode import states
from navigation_core.exploration.robust import RobustRecovery
from navigation_core.exploration.scoring import supported_grid
from adapters.airsim.preview import preview
from .rear import ROOT, ARMS, diagnostics, measure, require

OUT = ROOT/"round2"


def compare():
    b9 = {r["episode"]: r for r in rows(ROOT/"replay/anchor-prefix/summary.csv") if r["variant"] == "B9"}
    b10 = {r["episode"]: r for r in rows(OUT/"prefix/summary.csv")}
    require(len(b9) == len(b10) == 51 and set(b9) == set(b10), "pairing")
    for k, r in b10.items():
        require(all(v == b9[k][c] for c,v in r.items() if c not in ("variant","git","events")), "prefix")
        require(r["exact"] == "1" or (r["issue"] == "new action beyond end of recording"
                and not int(r["success"])), "unexpected divergence")
    return b10


def evaluate(ep, matching):
    record = read(ROOT/"experiments/anchor/episodes"/(ep.slug+".json"))
    snap = record["snapshots"][-1]
    base = snap["plans"]["B9"]
    observed = list(states(ep))
    require(snap["step"] == matching["last_step"] == observed[-1]["folder"].name, "last step")
    origin = base["origin"]
    folder = observed[-1]["folder"]
    prior = [s["folder"] for s in observed[:-1]]
    history = [s["origin"] for s in observed]
    grid = supported_grid(folder, origin, prior, True)
    cfg = RobustRecovery(preview).cfg
    require(base["action"]["kind"] == matching["proposed"], "action kind")
    valid = [c for c in base["candidates"] if c["feasible"]]
    res = {}
    for arm in ARMS:
        action = base["action"]
        extra = {}
        if action["kind"] == "visit" and arm != "B9":
            obj = RobustRecovery(preview, allow_short=arm == "B10")
            obj.history = history
            log = dict(events=[], budget=base["budget"])
            start = perf_counter()
            best = obj.choose(valid, grid, origin, log)
            extra["rank_ms"] = (perf_counter()-start)*1000
            choices = log["robust"]
            extra["selected"] = choices["candidates"][choices["selected"]]
            extra["options"] = len(choices["candidates"])
            action = dict(kind="visit", reason=best["reason"], site=best["site"], route=best["route"])
        extra["action"] = action
        extra["audit"] = measure(grid, origin, action, cfg)
        if extra["audit"]:
            require(extra["audit"]["valid"] and extra["audit"]["cost"] < base["budget"], "invalid")
        res[arm] = extra
    require(("robust_reselection" in matching["events"]) == (res["B10"]["action"] != res["B9"]["action"]),
            "online and snapshot differ")
    return dict(key=ep.key, split=ep.split, step=snap["step"], origin=origin, causes=matching["original"],
                budget=base["budget"], valid=len(valid), loop=base["loop"], decisions=res,
                directions=diagnostics(grid, origin, history[:-1], base["budget"], cfg))


def main():
    b10 = compare()
    data = [evaluate(ep, b10[ep.key]) for ep in catalog(Path(".."), Path("outside/UAV-ON-data"))
            if ep.group == "A4" and b10[ep.key]["exact"] == "0"]
    require(len(data) == 22, "incomplete terminals")
    save(OUT/"metrics/terminals.json", data)
    table(OUT/"metrics/terminal-routes.csv",
          [dict(key=row["key"], split=row["split"], cause=row["causes"], arm=arm, **r["audit"])
           for row in data for arm, r in row["decisions"].items() if r["audit"]])
    print("confirmed", len(b10), "extensions", len(data))


if __name__ == "__main__":
    main()
