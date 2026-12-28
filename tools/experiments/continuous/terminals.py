"""Read-only paired decision replay at the previously frozen terminal failures."""
import argparse
import csv
import json
from pathlib import Path
from types import SimpleNamespace

from navigation_core.continuous import Decisions, stage
from navigation_core.exploration.adaptive import abstention, allow_recovery
from navigation_core.exploration.scoring import supported_grid


def read(path):
    return json.loads(path.read_bytes())


def replay(base):
    with (base/"baseline/index.csv").open(encoding="utf-8-sig") as f:
        paths = {r["episode"]: base/r["folder"] for r in csv.DictReader(f) if r["group"] == "A4"}
    with (base/"metrics/anchor/final_recovery.csv").open(encoding="utf-8-sig") as f:
        frozen = [r for r in csv.DictReader(f) if r["group"] == "A4" and r["variant"] == "B0"]
    assert len(paths) == 51 and len(frozen) == 22
    for row in frozen:
        root = paths[row["episode"]]
        folder = root/row["step"]
        history = sorted(p for p in root.glob("step-???") if p.name < folder.name)
        origin = read(folder/"views.json")["origin"]
        sites = read(folder/"choices.json")
        prior = [read(p/"views.json")["origin"] for p in history]
        memory = read(history[-1]/"memory.json") if history else []
        if (folder/"decision.json").exists():
            reply = read(folder/"decision.json")
            decision = reply["decision"]
            assert not sites and not reply["target"]
            case = "empty"
        else:
            assert allow_recovery(folder, RuntimeError("bounded cloud retries exhausted; see receipts"))
            decision = abstention()[0]
            case = "abstention"
        grid = supported_grid(folder, origin, history, True)
        for variant in ("B0", "B1", "B9"):
            calls = SimpleNamespace(used=int(row["calls"]), limit=32)
            client = Decisions(variant, "legacy", None, "offline proposal replay", calls)
            client.agent.history = list(prior)
            client.policy.history = list(history)
            client.policy.memory = list(memory)
            result = client.resolve(origin, grid, sites, decision, None)
            action = result["action"]
            leg = None
            if action["kind"] == "visit":
                for xy in action["route"]:
                    leg = stage(origin[:3], [*xy[:2], origin[2]], 200.)
                    if leg:
                        break
            yield dict(episode=row["episode"], step=row["step"], case=case, variant=variant,
                       intent=action["kind"], reason=action["reason"], segment=leg)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("base", type=Path)
    for item in replay(p.parse_args().base):
        print(json.dumps(item), flush=True)
