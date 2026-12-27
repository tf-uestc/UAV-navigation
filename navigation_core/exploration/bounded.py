"""Optional exact early termination of B10/B11's secondary recovery ranking."""
from navigation_core.exploration.adaptive import Adaptive
from navigation_core.exploration.robust import RobustRecovery, perturbations
from navigation_core.exploration.scoring import check_segments, gain


class BoundedRecovery(RobustRecovery):
    """Keep prototype ranking unchanged. Bounds in the log are not observed pass counts."""
    def choose(self, rows, grid, origin, log):
        original = Adaptive.choose(self, rows, grid, origin, log)
        settings = dict(self.settings, allow_short=self.allow_short)
        total = 2*settings["directions"]
        options = []
        records = []
        for parent in rows:
            for plan, path, short in self.options(grid, origin, parent, log["budget"]):
                default = parent is original and not short
                priority = (default, parent["score"], not short)
                item = dict(site=plan["site"], original=default, shortened=short, parent_score=parent["score"],
                            commands=plan["actions"], checked=0, upper=total, passing=None)
                if self.guarded:
                    item.update(gain=gain(grid,path[-1],self.cfg["gain_range"]), cost=len(plan["actions"]))
                records.append(item)
                options.append((priority, plan, path))

        # Stable ordering makes every exact tie favor an earlier candidate.
        order = sorted(range(len(options)), key=lambda i: options[i][0], reverse=True)
        ref = records[order[0]]
        if not ref["original"]:
            raise ValueError("missing B9 reference")
        best, index = -1, None
        for i in order:
            _, plan, path = options[i]
            item = records[i]
            if self.guarded:
                item["eligible"] = item["cost"] <= ref["cost"] and item["gain"] >= ref["gain"]
                if not item["eligible"]:
                    continue
            if best == total:
                continue
            count = 0
            for pose in perturbations(path,settings["radius_m"],settings["yaw_deg"],settings["directions"]):
                count += int(check_segments(grid,pose.tolist(),self.cfg,departing=plan["reason"]=="outward")[0])
                item["checked"] += 1
                item["upper"] = count+total-item["checked"]
                if item["upper"] <= best:
                    break
            if item["checked"] == total:
                item["passing"] = count
                if count > best:
                    best, index = count, i
        if index is None:
            raise ValueError("no complete evaluation")
        selected = records[index]
        log["robust"] = dict(settings=settings,candidates=records,selected=index,bounded=True)
        if not selected["original"]:
            log["events"].append("robust_reselection")
        if selected["shortened"]:
            log["events"].append("short_recovery")
        return options[index][1]
