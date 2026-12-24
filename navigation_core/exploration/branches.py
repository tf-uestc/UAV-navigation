"""Recover an unvisited, still reachable branch in the local metric map."""

import math

import cv2

from navigation_core.exploration.routes import KnownRoutes


def restore_branches(folder, canvas, position, branches, visited, excluded):
    routes = KnownRoutes(folder, position())
    options = []
    for saved in branches:
        xy = [saved["x"], saved["y"]]
        if any(math.dist(xy, p[:2]) < 1.0 for p in visited + excluded):
            continue
        path = routes.route(xy)
        if not path or any(math.dist(xy, [o["x"], o["y"]]) < 0.9 for o in options):
            continue
        cell = routes.cell(xy)
        dx, dy = xy[0] - position()[0], xy[1] - position()[1]
        opt = dict(
            saved,
            id=chr(65 + len(options)),
            bearing=round(math.degrees(math.atan2(dy, dx)), 1),
            path_m=round(routes.lengths[cell], 2),
            route=path,
        )
        options.append(opt)
        cv2.putText(
            canvas, opt["id"], (4 * cell[0], 4 * cell[1]), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 180), 2
        )
        if len(options) == 4:
            break
    return options
