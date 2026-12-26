"""One-step counterfactuals conditional on B0 observations. No rollout after divergence."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from copy import deepcopy
from functools import partial
import math
from pathlib import Path
import subprocess
import time

import cv2
import numpy as np

from adapters.airsim.adaptive import can_approach, commands
from adapters.airsim.preview import preview
from benchmarks.provenance import code_hash
from navigation_core.exploration.adaptive import Adaptive, SPEC, VARIANTS, abstention
from navigation_core.exploration.scoring import check_segments, gain, supported_grid
from navigation_core.memory.target_belief import point
from .dataset import arguments, digest, read, save, selected, table
from .diagnostics import error
from .episode import states
from .replay import fingerprint_of


def experiments(variants, sensitivity=False):
    settings = {k: dict(variant=k) for k in variants}
    if sensitivity:
        for weight, values in (("semantic",[0,.12,.45]), ("memory",[0,.25]), ("gain",[0,.5]),
                               ("turn",[0,.20]), ("risk",[0,.20])):
            for val in values:
                settings["%s-%g"%(weight,val)] = dict(variant="B8", weights={weight: val})
        for key, values in (("min_departure",[2.5,3.5]),("parallax",[.5,3.0]),("look_limit",[0,1]),
                            ("prefix_steps",[0,1,3])):
            for val in values:
                settings["%s-%g"%(key,val)] = dict(variant="B8", overrides={key:val})
        for limit in (75,100,125):
            for variant in ("B0","B8"):
                settings["%s-cap%d"%(variant,limit)] = dict(variant=variant, limit=limit)
    return settings


def assess(action, origin, grid, cfg, remaining, eligible):
    kind = action["kind"]
    acts, poses = commands(origin, action)
    if kind=="check" and not acts:
        acts = ["rotl","rotr"]  # original camera freshness guard on the next survey
    move = [j for j, name in enumerate(acts) if name in ("forward","ascend","descend")]
    viable = False
    first = False
    charge = len(acts)
    potential = None
    why = kind
    if move:
        if kind in ("ascend", "descend"):
            viable = first = eligible(action,grid)
        else:
            outward = action.get("reason") == "outward"
            viable, why, _ = check_segments(grid, poses, cfg, departing=outward)
            first = check_segments(grid, poses[:move[0]+2], cfg, departing=outward)[0]
            if viable:
                potential = gain(grid, poses[-1][:2], cfg["gain_range"])
        first = first and move[0]+1<remaining
    within = charge<remaining or (kind=="stop" and remaining>=1)
    executable = within and (viable if move else kind in ("stop","check","look"))
    return dict(kind=kind,reason=action.get("reason"),site=action.get("site"),
                actions=" ".join(acts),n=charge,turns=sum(a in ("rotl","rotr") for a in acts),
                move=int(bool(move)), first_ok=int(first), path_status=why, supported=int(viable),
                within=int(within), executable=int(executable), move_ok=int(viable and within),
                gain=potential, efficiency=potential/charge if potential is not None and charge else None)


def same(a,b):
    return a["actions"]==b["actions"] and a["kind"]==b["kind"] and a["site"]==b["site"]


def _historical(row):
    if row["decision"]:
        return row["decision"]["decision"], row["decision"].get("target")
    props = row["proposals"]
    if len(props)==2 and all(r.get("http")==200 and r.get("invalid") for r in props):
        return abstention()[:2]
    if row["used"]>=32:
        return None, None
    raise ValueError("missing decision cannot be imputed")


def _branches(state, conf, origin, grid, row, dec, target, memory, calls):
    remaining = conf.get("limit",150) - row["offset"]
    if remaining<=0:
        return None
    agent = Adaptive(conf["variant"],"discrete",preview,conf.get("weights"),conf.get("overrides"))
    # Reconstruct only factual past observations. Never carry a proposed detour,
    # recovery counter or stop veto forward into a different recorded observation.
    agent.history = list(state.history)
    agent.prior = state.prior
    agent.belief = deepcopy(state.belief)
    agent.belief.parallax = agent.cfg["parallax"]
    check = can_approach(row["folder"], origin, agent.cfg, remaining)
    if dec is None:
        plan = dict(action=dict(kind="halt",reason="call_limit"),events=[],candidates=[],
                    belief=None,ms=0.,budget=remaining)
    else:
        plan = agent.plan(origin,grid,row["choices"],dec,target,memory,remaining,32-calls,
                          motion_check=check)
    stats = assess(plan["action"],origin,grid,agent.cfg,remaining,check)
    return plan,stats


def profile(ep, strict, settings):
    if ep.group!="A4":
        raise ValueError("navigation ablation uses matched A4 snapshots only")
    receipt = read(strict/"episodes"/(ep.slug+".json"))
    if receipt["status"]!="strict":
        raise ValueError("strict input verification required")
    if receipt["fingerprint"] != fingerprint_of(ep, receipt["revision"]):
        raise ValueError("recording or runtime changed, repeat strict verification")
    tape = []
    contexts = {parallax: Adaptive("B0", "discrete", preview, overrides={"parallax":parallax})
                for parallax in {conf.get("overrides", {}).get("parallax", SPEC["discrete"]["parallax"])
                                 for conf in settings.values()}}
    history, memory = [], []
    rows, snapshots = [], []
    first_diff = set()
    for row in states(ep):
        folder, origin = row["folder"], row["origin"]
        key = folder.name
        tape.extend(r.get("input_sha256",r.get("hash")) for r in row["proposals"]+row["checks"])
        if row["review"]:
            raise ValueError("unexpected additional survey")
        dec, target = _historical(row)
        if row["decision"]:
            memory = read(folder/"memory.json")
        start = time.perf_counter()
        grid = supported_grid(folder, origin, history, True)
        build = (time.perf_counter()-start)*1000
        # All branches below receive the same immutable measurements and current perception.
        results = {}
        for k,conf in settings.items():
            state = contexts[conf.get("overrides",{}).get("parallax",SPEC["discrete"]["parallax"])]
            results[k] = _branches(state,conf,origin,grid,row,dec,target,memory,row["used"])
        reference = results["B0"][1]
        details = {}
        for name, result in results.items():
            if result is None:
                continue
            plan, stats = result
            if name in VARIANTS:
                details[name] = plan
            changed = not same(stats,reference)
            first = changed and name not in first_diff
            if changed:
                first_diff.add(name)
            ev = plan["events"]
            est = plan.get("belief")
            prediction = (est["fused"] if "fuse" in SPEC["variants"][settings[name]["variant"]]
                          else est["raw"]) if est else None
            # Labels are joined only here, outside planning.
            rows.append(dict(group=ep.group,episode=ep.key,split=ep.split,step=key,offset=row["offset"],
                             calls=row["used"],variant=name,base_kind=reference["kind"],
                             original_ok=reference["move_ok"],changed=int(changed),first_diff=int(first),
                             events=" ".join(ev), veto=int("veto_stop" in ev),
                             rejected=int(reference["reason"]=="schema_failure"),
                             empty=int(reference["reason"]=="no_site"),
                             stop_correct=int(error(origin[:3],ep.task)<=20) if stats["kind"]=="stop" else None,
                             target_error=error(prediction,ep.task) if prediction else None,
                             predicted=prediction, support_ms=build, decision_ms=plan["ms"],
                             budget=plan["budget"], history_success=int(ep.metrics["sr"]),
                             nsites=len(row["choices"]), **stats))
        snapshots.append(dict(step=key, origin=origin, plans=details))
        for state in contexts.values():
            state.history.append(origin)
            state.belief.update(target,origin,len(history))
            state.prior = (point(target),origin[:3]) if target else None
        history.append(folder)
    if digest(tape) != receipt["request_chain"]:
        raise ValueError("input receipts changed since strict audit")
    # Ensure B0 really predicts the logged actions for all decision states.
    trace = read(ep.folder/"actions.json")
    reference = [r for r in rows if r["variant"]=="B0"]
    for i, item in enumerate(reference):
        end = reference[i+1]["offset"] if i+1<len(reference) else len(trace)-1
        old = [a["action"] for a in trace[item["offset"]+1:end+1]]
        if item["actions"].split()[:150-item["offset"]] != old:
            raise ValueError("unmatched factual action %s %s %s %s" % (ep.slug,i,old,item["actions"]))
    return dict(decisions=rows, snapshots=snapshots)


def execute(ep, out, strict, settings, resume):
    cv2.setNumThreads(1)
    path = out/"episodes"/(ep.slug+".json")
    if path.exists():
        if not resume:
            raise FileExistsError(path)
        data = read(path)
    else:
        data = profile(ep, strict, settings)
        save(path,data)
    print(ep.slug,len(data["decisions"]),flush=True)
    return data["decisions"]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    arguments(p)
    p.set_defaults(groups=["A4"],split="development")
    p.add_argument("--strict",required=True,type=Path)
    p.add_argument("--variants",nargs="+",choices=VARIANTS,default=list(VARIANTS))
    p.add_argument("--sensitivity",action="store_true")
    a = p.parse_args()
    if a.sensitivity and a.split!="development":
        p.error("sensitivity sweeps belong to development only")
    settings = experiments(list(dict.fromkeys(["B0"]+a.variants)),a.sensitivity)
    episodes = selected(a)
    manifest = dict(seed=20261226,git=subprocess.check_output(["git","rev-parse","HEAD"],text=True).strip(),
                    code=code_hash(),spec=SPEC,settings=settings,cv2=cv2.__version__,numpy=np.__version__,
                    tasks={e.slug:read(a.strict/"episodes"/(e.slug+".json"))["fingerprint"] for e in episodes})
    f = a.out/"manifest.json"
    if f.exists() and (not a.resume or read(f)!=manifest):
        raise ValueError("existing output or changed manifest")
    save(f,manifest)
    with ProcessPoolExecutor(max_workers=a.workers) as pool:
        result = list(pool.map(partial(execute,out=a.out,strict=a.strict,settings=settings,
                                       resume=a.resume),episodes))
    table(a.out/"decisions.csv",[r for rows in result for r in rows])


if __name__=="__main__":
    main()
