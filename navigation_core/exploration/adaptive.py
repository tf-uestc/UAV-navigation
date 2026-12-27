"""Selectable navigation refinements. Inputs end at the current observation."""
import json
import math
import time

from navigation_core.exploration.scoring import check_segments, components, utility
from navigation_core.memory.target_belief import TargetBelief, point, valid
from navigation_core.settings import load


SPEC = load("adaptive")
VARIANTS = tuple(SPEC["variants"])


def allow_recovery(folder, exc):
    """Recover only exhausted response validation, never transport/auth failures."""
    if str(exc) != "bounded cloud retries exhausted; see receipts":
        return False
    rows = [json.loads(f.read_bytes()) for f in sorted(folder.glob("cloud-*.json"))]
    return len(rows) == 2 and all(r.get("http")==200 and "reply" in r and r.get("invalid") for r in rows)


def abstention():
    return dict(site=None, target=None, landmarks=[], reason="rejected_response", rejected=True), None, []


def walking(origin, route):
    return ["visit"]*len(route), [origin]+[list(xy[:2])+[origin[2],origin[3]] for xy in route]


def sites_around(origin, cfg, excluded):
    """One-step egress and then longer observations. No route is implicitly valid."""
    for scale in (1, 2):
        for i in range(cfg["heading_count"]):
            a = origin[3]+i*2*math.pi/cfg["heading_count"]
            xy = [v+cfg["step"]*scale*r for v, r in zip(origin, (math.cos(a), math.sin(a)))]
            if any(math.dist(xy, p[:2]) <= cfg["visit_radius"] for p in excluded):
                continue
            yield dict(id="R%d-%02d" % (scale, i), x=xy[0], y=xy[1], route=[xy])


class Adaptive:
    """One instance per episode. A verified current target always precedes exploration."""
    def __init__(self, variant, profile, preview=walking, weights=None, overrides=None):
        if variant not in VARIANTS or profile not in ("continuous", "discrete"):
            raise ValueError("unknown experiment or controller")
        self.name = variant
        self.features = set(SPEC["variants"][variant])
        self.cfg = dict(SPEC[profile], **(overrides or {}))
        self.weights = dict(SPEC["weights"], **(weights or {}))
        self.discrete = profile=="discrete"
        if self.discrete and preview is walking:
            raise ValueError("a discrete action preview is required")
        self.preview = preview
        self.belief = TargetBelief(SPEC["belief"], self.cfg)
        self.history = []
        self.prior = None
        self.looks = 0
        self.recoveries = 0
        self.last_look = -2
        self.vetoed = False

    def evaluate(self, grid, origin, options, memory, preference, remaining, index, recovery):
        rows = []
        for site in options:
            route = site.get("route") or [[site["x"],site["y"]]]
            actions, points = self.preview(origin, route)
            end = points[-1][:2]
            outward = recovery and self.discrete and actions.count("forward")==1
            ok, why, margin = check_segments(grid, points, self.cfg, departing=outward)
            if ok and self.discrete and len(actions) >= remaining:
                ok, why = False, "budget"
            initial = why
            # Do not jump to an unsupported endpoint. Keep at most the first two already
            # observed forward strides on the initial heading, then request a new survey.
            if (not ok and self.discrete and not recovery and self.cfg["prefix_steps"]
                    and ("rank" in self.features or preference is None and "repair" in self.features)):
                start = next((i for i,a in enumerate(actions) if a=="forward"), len(actions))
                for n in range(min(self.cfg["prefix_steps"],len(actions)-start),0,-1):
                    if actions[start:start+n] != ["forward"]*n or start+n >= remaining:
                        continue
                    pt = points[start+n][:2]
                    short, poses = self.preview(origin, [pt])
                    if (short!=actions[:start+n] or
                            any(math.dist(pt,p[:2])<self.cfg["visit_radius"] for p in self.history)):
                        continue
                    allowed, _, m = check_segments(grid, poses, self.cfg)
                    if allowed:
                        route, end, actions, points = [pt], pt, short, poses
                        ok, why, margin = True, "prefix", m
                        break
            if ok and recovery and any(math.dist(end, p[:2])<self.cfg["visit_radius"] for p in self.history):
                ok, why = False, "visited"
            parts = components(grid, end, origin, self.cfg, site, actions, points,
                               margin, self.history, memory, preference, self.belief, index,
                               remaining if self.discrete else self.cfg["cost_scale"]) if ok else {}
            rows.append(dict(site=site["id"], xy=[site["x"],site["y"]], route=route, endpoint=end,
                             full_path=initial,
                             actions=actions, margin=margin, feasible=bool(ok), reason=why, parts=parts,
                             score=utility(parts,self.weights) if ok else None, recovery=recovery))
        return rows

    def target_plan(self, target, origin, belief, log):
        # For continuous control, terminal verification and standoff still belong to the
        # simulator's independent mission controller, with no relaxation of any safety checks.
        cfg = self.cfg
        prior = self.prior
        if not valid(target):
            self.prior = None
            self.vetoed = False
            return None
        raw = point(target)
        anchor = list(origin[:3])
        self.prior = (raw, anchor)
        if not self.discrete:
            return dict(kind="confirm", reason="terminal_controller", target=raw)
        p = belief["fused"] if "fuse" in self.features and belief else raw
        raw_d = math.dist(raw, anchor)
        close = raw_d <= cfg["stop_range"]
        pair = bool(prior and math.dist(prior[0], raw) <= cfg["belief_gate"])
        separation = math.dist(prior[1], anchor) if prior else 0.
        log["stop_test"] = dict(raw_distance=raw_d, pair=pair, parallax=separation, close=close)
        if close and pair:
            if ("guard" not in self.features or
                    (belief and belief["views"] >= 2
                     and belief["innovation"] <= cfg["belief_gate"]*.75 and
                     math.dist(belief["fused"],anchor) <= cfg["stop_range"])):
                return dict(kind="stop", reason="current_consistent_pair", target=p)
            log["events"].append("veto_stop")
            if self.vetoed:
                self.prior = None
                self.vetoed = False
                return None
            self.vetoed = True
        else:
            self.vetoed = False
        # Never promote a previously invisible or distant target to Stop by smoothing.
        if not close and math.dist(p, anchor) <= cfg["stop_range"]:
            p = raw
        horizontal = math.dist(anchor[:2], p[:2])
        if not close and abs(anchor[2]-p[2])>horizontal:
            return dict(kind="ascend" if p[2] > anchor[2] else "descend", reason="vertical", target=p)
        return dict(kind="check" if close else "approach", reason="current_target", target=p)

    def plan(self, origin, grid, sites, decision, target, memory, remaining, calls_left,
             excluded=(), motion_check=None):
        start = time.perf_counter()
        cfg, features = self.cfg, self.features
        index = len(self.history)
        repeats = sum(math.dist(origin[:2],p[:2]) <= cfg["visit_radius"] for p in self.history[-6:])
        loop = repeats >= cfg["repeat_limit"] or (
            repeats and self.history and math.dist(origin[:2],self.history[-1][:2]) > cfg["visit_radius"])
        self.history.append(list(origin))
        rejected = bool(decision.get("rejected"))
        # An exhausted proposal must not smuggle a raw detection or a preference into memory.
        if rejected:
            target = None
        belief = self.belief.update(target, origin, index)
        pref = None if rejected else decision.get("site")
        selected = next((s for s in sites if s["id"]==pref), None)
        log = dict(variant=self.name, index=index, origin=list(origin), budget=remaining, calls_left=calls_left,
                   events=[], candidates=[], preferred=pref, belief=belief, loop=bool(loop))
        def done(action):
            log["action"] = action
            log["ms"] = (time.perf_counter()-start)*1000
            return log
        if rejected and "repair" not in features:
            return done(dict(kind="halt", reason="schema_failure"))
        if rejected:
            log["events"].append("model_abstention")
        target_action = self.target_plan(target, origin, belief, log)
        if target_action:
            if (motion_check and "escape" in features and "halt_only" not in features and target_action["kind"] in
                    ("ascend","descend","approach") and not motion_check(target_action,grid)):
                log["events"].append("blocked_approach")
            else:
                return done(target_action)
        def original():
            if not selected:
                return dict(kind="halt", reason="no_site")
            return dict(kind="visit", reason="original", site=selected["id"],
                        route=selected.get("route") or [[selected["x"],selected["y"]]])
        if ("halt_only" in features and selected and not rejected) or not (
                rejected or features & {"rank","escape","look"}):
            return done(original())
        if self.discrete and calls_left < 2 and (rejected or not selected):
            log["events"].append("no_recheck_budget")
            return done(dict(kind="halt", reason="call_limit"))
        rows = self.evaluate(grid, origin, sites, memory, pref, remaining, index, False)
        log["candidates"] = rows
        valid_rows = [r for r in rows if r["feasible"]]
        chosen = next((r for r in valid_rows if r["site"]==pref), None)
        if not chosen and pref and not rejected:
            log["events"].append("unsafe_or_unaffordable")
        if "escape" in features and (not valid_rows or loop) and self.recoveries < cfg["max_recoveries"]:
            extra = self.evaluate(grid, origin, sites_around(origin,cfg,excluded), memory,
                                  None, remaining, index, True)
            rows.extend(extra)
            valid_rows.extend(r for r in extra if r["feasible"])
        if "look" in features and self.discrete and (not valid_rows or loop):
            if (self.looks < cfg["look_limit"] and remaining >= cfg["look_steps"]+2
                    and calls_left >= 2 and self.last_look+1 < index):
                self.last_look = index
                self.looks += 1
                log["events"].append("active_look")
                return done(dict(kind="look", count=cfg["look_steps"], reason="loop" if loop else "no_route"))
        if features == {"look"}:
            # This control changes only active observation. Ranking and the
            # fallback safety gates are evaluated separately in B2/B3/B7.
            return done(original())
        if not valid_rows:
            return done(dict(kind="halt",reason="no_site"))
        if chosen and "rank" not in features and not loop:
            return done(original())
        best = self.choose(valid_rows, grid, origin, log)
        if best["reason"] == "prefix":
            log["events"].append("verified_prefix")
        if best["recovery"]:
            self.recoveries += 1
            log["events"].append("local_escape")
        if rejected:
            log["events"].append("repaired")
        return done(dict(kind="visit", reason=best["reason"], site=best["site"], route=best["route"]))

    def choose(self, rows, grid, origin, log):
        """Select only after the admission, original-preference and look gates."""
        return max(rows, key=lambda r: r["score"])
