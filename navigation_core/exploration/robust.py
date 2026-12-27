"""Optional B10/B11. Rank admissible B9 recoveries under fixed map-relative pose errors."""
import math

import numpy as np

from navigation_core.exploration.adaptive import Adaptive
from navigation_core.exploration.scoring import check_segments, gain
from navigation_core.settings import load

ROBUST = load("robust_recovery")
GUARDED = dict(ROBUST, name="B11", require_nonincreasing_cost=True, require_nondecreasing_gain=True)


def planar(poses):
    xy = np.asarray(poses, dtype=float)[:, :2]
    return xy[np.r_[True, np.any(np.diff(xy, axis=0) != 0, axis=1)]]


def perturbations(xy, radius, yaw_deg, directions, phase=0.0):
    """Rotate the full path around the measured pose, then translate it, map fixed."""
    for sign in (-1, 1):
        theta = math.radians(sign*yaw_deg)
        c, s = math.cos(theta), math.sin(theta)
        path = xy[0] + (xy-xy[0]) @ np.array([[c, s], [-s, c]])
        for i in range(directions):
            angle = (i+phase)*2*math.pi/directions
            yield path + radius*np.array([math.cos(angle), math.sin(angle)])


def support_count(grid, xy, cfg, departing, *, radius, yaw_deg, directions, phase=0.0):
    return sum(bool(check_segments(grid, p.tolist(), cfg, departing=departing)[0])
               for p in perturbations(xy, radius, yaw_deg, directions, phase))


class RobustRecovery(Adaptive):
    """Same B9 trigger and limits. No target or label is consulted in the tiebreak."""
    def __init__(self, preview, *, allow_short=None, guarded=False):
        super().__init__(ROBUST["base"], "discrete", preview)
        self.settings = GUARDED if guarded else ROBUST
        self.guarded = guarded
        self.name = self.settings["name"]
        self.allow_short = ROBUST["allow_short"] if allow_short is None else allow_short

    def options(self, grid, origin, row, budget):
        commands, poses = self.preview(origin, row["route"])
        if commands != row["actions"] or len(commands) >= budget or not row["feasible"]:
            raise ValueError("inconsistent admitted command")
        outward = row["reason"] == "outward"
        if not check_segments(grid, poses, self.cfg, departing=outward)[0]:
            raise ValueError("admitted route cannot be reproduced")
        yield row, planar(poses), False
        if not self.allow_short or commands.count("forward") <= 1 or outward:
            return
        first = commands.index("forward")+1
        waypoint = list(poses[first][:2])
        # Adaptive.plan already appended the current pose. Only earlier visits matter.
        if any(math.dist(waypoint, p[:2]) < self.cfg["visit_radius"] for p in self.history[:-1]):
            return
        short, segment = self.preview(origin, [waypoint])
        if short != commands[:first] or len(short) >= budget:
            return
        ok, _, margin = check_segments(grid, segment, self.cfg)
        if not ok:
            return
        yield dict(row, route=[waypoint], actions=short, reason="prefix",
                   endpoint=waypoint, margin=margin), planar(segment), True

    def choose(self, rows, grid, origin, log):
        original = super().choose(rows, grid, origin, log)
        record = []
        plans = []
        for row in rows:
            for candidate, xy, shortened in self.options(grid, origin, row, log["budget"]):
                count = support_count(grid, xy, self.cfg, candidate["reason"]=="outward",
                                      radius=ROBUST["radius_m"], yaw_deg=ROBUST["yaw_deg"],
                                      directions=ROBUST["directions"])
                unchanged = row is original and not shortened
                # Short alternatives inherit the parent's preference only as a late tie break.
                plans.append(((count, unchanged, row["score"], not shortened), candidate))
                record.append(dict(site=row["site"], original=unchanged, shortened=shortened,
                                   passing=count, parent_score=row["score"], commands=candidate["actions"]))
                if self.guarded:
                    record[-1]["gain"] = gain(grid, xy[-1], self.cfg["gain_range"])
                    record[-1]["cost"] = len(candidate["actions"])
        indices = range(len(plans))
        if self.guarded:
            baseline = next(r for r in record if r["original"])
            for r in record:
                r["eligible"] = r["cost"] <= baseline["cost"] and r["gain"] >= baseline["gain"]
            indices = [k for k in indices if record[k]["eligible"]]
        index = max(indices, key=lambda k: plans[k][0])
        selected = record[index]
        log["robust"] = dict(settings=dict(self.settings, allow_short=self.allow_short),
                             candidates=record, selected=index)
        if not selected["original"]:
            log["events"].append("robust_reselection")
        if selected["shortened"]:
            log["events"].append("short_recovery")
        return plans[index][1]
