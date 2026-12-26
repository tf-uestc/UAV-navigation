"""Closed-loop site selection, branch recovery and observation memory."""

import math

import cv2

from navigation_core.interfaces import Observation
from navigation_core.storage import write_json
from navigation_core.exploration.grid import SCALE, scaled_candidates
from navigation_core.exploration.routes import KnownRoutes
from navigation_core.memory.semantic import merge
from navigation_core.perception.proposal import observe
from navigation_core.policies.verification import ObservationPolicy


class SearchPolicy:
    """Use the original proposal, independent verifier, A–G state and site selection."""

    def __init__(self, arm, camera, instruction, post=None):
        self.verifier = ObservationPolicy(arm, camera, post=post)
        self.instruction = instruction
        self.history, self.memory, self.visited, self.branches = [], [], [], []

    def prepare(self, folder):
        origin = Observation.load(folder).origin.values()
        self.visited.append(origin[:2])
        sites, canvas = scaled_candidates(folder, self.history, self.visited)
        if not sites and self.branches:
            routes = KnownRoutes(folder, origin)
            for old in self.branches:
                xy = [old["x"], old["y"]]
                if any(math.dist(xy, p) < SCALE for p in self.visited):
                    continue
                path = routes.route(xy)
                if not path or any(math.dist(xy, [s["x"], s["y"]]) < 0.9 * SCALE for s in sites):
                    continue
                bearing = math.degrees(math.atan2(xy[1] - origin[1], xy[0] - origin[0]))
                label = chr(65 + len(sites))
                sites.append(
                    dict(
                        old,
                        id=label,
                        bearing=bearing,
                        route=path,
                        path_m=round(routes.lengths[routes.cell(xy)], 2),
                    )
                )
                u, v = routes.cell(xy)
                cv2.putText(canvas, label, (4 * u, 4 * v), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 180), 2)
                if len(sites) == 4:
                    break
        cv2.imwrite(str(folder / "map.png"), canvas)
        write_json(folder / "choices.json", sites)
        return sites

    def decide(self, folder):
        sites = self.prepare(folder)
        decision, target, marks = observe(folder, self.instruction, sites, self.memory, "A", self.verifier)
        merge(self.memory, marks, len(self.history))
        self.history.append(folder)
        write_json(folder / "memory.json", self.memory)
        write_json(folder / "decision.json", dict(decision=decision, target=target, landmarks=marks))
        selected = next((s for s in sites if s["id"] == decision.get("site")), None)
        self.branches.extend(s for s in sites if s is not selected)
        return target, selected
