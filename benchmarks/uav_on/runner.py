"""Fixed-action migration of phase-2 search. No target pose or oracle in navigate()."""

import hashlib
import json
import os
import time

import requests
from adapters.airsim.sim import Flight, Survey, MAX_ACTIONS
from navigation_core.exploration.approach import navigate
from navigation_core.exploration.search import SearchPolicy
from navigation_core.interfaces import EndEpisode, Task
from navigation_core.storage import write_json
from benchmarks.provenance import code_hash as code_hash
from .dataset import REV, instruction, selection as selection
from .evaluator import evaluate, export, report


class Calls:
    def __init__(self, limit, send):
        self.limit, self.send, self.used = limit, send, 0
        self.tokens, self.metered = 0, 0

    def __call__(self, *a, **kw):
        if self.used >= self.limit:
            raise EndEpisode("call_limit")
        self.used += 1
        response = self.send(*a, **kw)
        if response.ok:
            usage = response.json().get("usage") or {}
            if isinstance(usage.get("total_tokens"), int):
                self.tokens += usage["total_tokens"]
                self.metered += 1
        return response


def run_one(client, start, goal, policy_name, mode, root, calls, max_actions=MAX_ACTIONS, variant=None):
    goal = Task(goal).instruction
    if variant and (policy_name != "A" or mode != "official4"):
        raise ValueError("navigation variants require A and official4")
    flight = Flight(client, start, max_actions)
    camera = Survey(flight, mode, goal)
    policy = SearchPolicy(policy_name, camera, goal, post=calls)
    try:
        if variant and variant != "B0":
            from adapters.airsim.adaptive import navigate_adaptive
            navigate_adaptive(flight, camera, policy, root, calls, variant)
        else:
            navigate(flight, camera, policy, root)
    except EndEpisode as e:
        return flight.trace, str(e)
    except RuntimeError as exc:
        # Invalid model answers count as failures. Transport errors remain pending.
        if str(exc) in ("room verification unavailable", "bounded cloud retries exhausted; see receipts"):
            receipts = [*camera.out.glob("cloud-*.json"), *camera.out.glob("verify-*.json"),
                        *camera.out.with_name(camera.out.name+"-review").glob("verify-*.json")]
            if receipts and all("reply" in json.loads(p.read_bytes()) for p in receipts):
                return flight.trace, "schema_failure"
        raise
    finally:
        write_json(root / "actions.json", flight.trace)


def manifest(args, tasks):
    data = dict(
        revision=REV,
        source_sha256=code_hash(),
        scene=args.scene,
        mode=args.mode,
        policy=args.policy,
        seed=args.seed,
        max_actions=getattr(args, "max_actions", MAX_ACTIONS),
        call_limit=args.call_limit,
        model=os.environ.get("VLM_MODEL"),
        episodes=[str(t["episode_id"]) for t in tasks],
        tasks_sha256=hashlib.sha256(json.dumps(tasks, sort_keys=True).encode()).hexdigest(),
    )
    variants = getattr(args, "variants", None) or ([args.variant] if getattr(args, "variant", None) else [])
    if variants:
        from navigation_core.exploration.adaptive import SPEC
        data.update(variants=variants, adaptive=SPEC)
        if "B10" in variants:
            from navigation_core.exploration.robust import ROBUST
            data["robust_recovery"] = ROBUST
        if "B11" in variants:
            from navigation_core.exploration.robust import GUARDED
            data["guarded_recovery"] = GUARDED
    return data


def batch(args, tasks, client_factory, send=requests.post):
    # Separate roots prevent mixing variants and metrics. Resume only exact manifests.
    variant = getattr(args, "variant", None)
    root = args.out / args.scene / (variant or args.policy) / args.mode
    root.mkdir(parents=True, exist_ok=True)
    frozen = manifest(args, tasks)
    lock = root / "manifest.json"
    if lock.exists():
        if json.loads(lock.read_bytes()) != frozen:
            raise ValueError("changed experiment, select another output directory")
    else:
        write_json(lock, frozen)
    client = None
    for task in tasks:
        key = str(task["episode_id"])
        dest = root / "episodes" / key
        if (dest / "result.json").exists():
            continue
        dest.mkdir(parents=True, exist_ok=True)
        attempt = dest / ("attempt-%d" % time.time_ns())
        attempt.mkdir()
        calls = Calls(args.call_limit, send)
        start = time.monotonic()
        try:
            if client is None:
                client = client_factory(args.port)
            trace, reason = run_one(
                client,
                task["start_pose"],
                instruction(task),
                args.policy,
                args.mode,
                attempt,
                calls,
                frozen["max_actions"],
                variant,
            )
            row, logs = evaluate(task, trace, reason, frozen["max_actions"])
            row.update(
                elapsed_s=round(time.monotonic() - start, 3),
                vlm_calls=calls.used,
                tokens_reported=calls.tokens if calls.metered else None,
                metered_calls=calls.metered,
                attempt=attempt.name,
            )
            export(root / "official", args.scene, task, row, logs)
            write_json(dest / "result.json", row)
            print(key, reason, "actions", row["steps"], "calls", calls.used, flush=True)
        except Exception as exc:
            # No automatic paid retries for outages or broken simulator sessions.
            write_json(attempt / "interruption.json", dict(error=type(exc).__name__, vlm_calls=calls.used))
            raise
        finally:
            report(root, frozen)
    return report(root, frozen)
