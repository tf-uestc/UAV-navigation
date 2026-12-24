"""Merge observations of the same semantic landmark without reading evaluation labels."""

import math


def merge(memory, current, step):
    for label, point in current:
        xy = (point["x"], point["y"])
        known = next(
            (m for m in memory if m["label"] == label and math.dist(xy, [m["x"], m["y"]]) < 0.9), None
        )
        if known is None:
            known = dict(label=label, x=xy[0], y=xy[1], observations=[])
            memory.append(known)
        count = len(known["observations"])
        known["x"] = round((known["x"] * count + xy[0]) / (count + 1), 3)
        known["y"] = round((known["y"] * count + xy[1]) / (count + 1), 3)
        known["observations"].append(dict(step=step, **point))
