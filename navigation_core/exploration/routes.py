"""Routes to remembered branches and alternate observation positions on measured Gazebo RGB-D space."""

import heapq
import math

import numpy as np


class KnownRoutes:
    def __init__(self, folder, position, expand=True):
        with np.load(str(folder / "navigation-grid.npz")) as saved:
            self.origin = saved["origin"]
            self.free = saved["known"].astype(bool)
            self.clear = saved["clear"]
            self.seen = saved["seen"].astype(bool)
            self.wall = saved["wall"].astype(bool)
            self.res = float(saved["resolution"])
        self.mid = self.free.shape[0] // 2
        start = self.cell(position)
        self.start = start
        self.parents = {}
        self.lengths = {}
        if not expand or not self.inside(start) or not self.free[start[1], start[0]]:
            return
        costs = {start: 0.0}
        self.lengths[start] = 0.0
        queue = [(0.0, start)]
        while queue:
            cost, (u, v) = heapq.heappop(queue)
            if cost > costs[u, v]:
                continue
            for du, dv in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (-1, 1), (1, -1), (-1, -1)):
                a, b = u + du, v + dv
                if not self.inside((a, b)) or not self.free[b, a]:
                    continue
                if du and dv and (not self.free[v, a] or not self.free[b, u]):
                    continue
                length = self.res * math.hypot(du, dv)
                c = cost + length * (1 + 0.2 / max(0.1, self.clear[b, a] - 0.45))
                if c < costs.get((a, b), float("inf")):
                    costs[a, b] = c
                    self.parents[a, b] = (u, v)
                    self.lengths[a, b] = self.lengths[u, v] + length
                    heapq.heappush(queue, (c, (a, b)))

    def inside(self, p):
        return 0 <= p[0] < self.free.shape[1] and 0 <= p[1] < self.free.shape[0]

    def cell(self, xy):
        return (
            int(round(self.mid + (xy[0] - self.origin[0]) / self.res)),
            int(round(self.mid - (xy[1] - self.origin[1]) / self.res)),
        )

    def xy(self, p):
        return [
            float(self.origin[0] + (p[0] - self.mid) * self.res),
            float(self.origin[1] - (p[1] - self.mid) * self.res),
        ]

    def segment_ok(self, p, q):
        samples = np.linspace(p, q, max(abs(a - b) for a, b in zip(p, q)) * 2 + 1).round().astype(int)
        return np.all(self.free[samples[:, 1], samples[:, 0]])

    def route(self, target):
        end = self.cell(target)
        if end not in self.lengths:
            return []
        path = [end]
        while path[-1] != self.start:
            path.append(self.parents[path[-1]])
        path.reverse()
        result = []
        a = 0
        while a < len(path) - 1:
            b = a + 1
            while (
                b + 1 < len(path)
                and math.dist(path[a], path[b + 1]) * self.res <= 2.0
                and self.segment_ok(path[a], path[b + 1])
            ):
                b += 1
            result.append(self.xy(path[b]))
            a = b
        return result

    def standoffs(self, target):
        """Measured candidate poses on the same visible side of an object."""
        current = self.xy(self.start)
        options = []
        bearing = math.atan2(current[1] - target[1], current[0] - target[0])
        for cell, travel in self.lengths.items():
            if not 0.30 <= travel <= 3.5 or self.clear[cell[1], cell[0]] < 0.75:
                continue
            xy = self.xy(cell)
            dist = math.dist(xy, target[:2])
            if not 2.46 <= dist <= 2.83:
                continue
            angle = abs(
                math.atan2(
                    math.sin(math.atan2(xy[1] - target[1], xy[0] - target[0]) - bearing),
                    math.cos(math.atan2(xy[1] - target[1], xy[0] - target[0]) - bearing),
                )
            )
            if angle > math.radians(85):
                continue
            # Exclude endpoints on occupied surfaces. Unknown pixels on the
            # sightline are tolerated only at the target; the flight path must be known.
            t = self.cell(target)
            u = np.linspace(cell, t, 24).round().astype(int)[1:-3]
            if (
                not self.inside(t)
                or np.any(self.wall[u[:, 1], u[:, 0]])
                or np.mean(self.seen[u[:, 1], u[:, 0]]) < 0.85
            ):
                continue
            score = (
                travel + 0.14 * angle + 0.5 * abs(dist - 2.62) - 0.3 * min(1.3, self.clear[cell[1], cell[0]])
            )
            options.append((score, xy, dist))
        result = []
        for _, xy, dist in sorted(options):
            if any(math.dist(xy, item["xy"]) < 0.48 for item in result):
                continue
            result.append(dict(xy=xy, range=dist, route=self.route(xy)))
            if len(result) == 3:
                break
        return result
