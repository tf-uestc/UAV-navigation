"""Gazebo-only room fixture and independent optical survey. Never imported by the search policy."""

import argparse
import json
import math
import random
from pathlib import Path
from xml.etree import ElementTree as ET

from adapters.gazebo.make_world import ASSETS, board, create, furniture


def dimensions(seed):
    rng = random.Random(seed)
    return dict(
        entry=3.13 + rng.uniform(-0.13, 0.13),
        baffle=4.99 + rng.uniform(-0.12, 0.12),
        edge=1.94 + rng.uniform(-0.10, 0.10),
        gap=1.85 + rng.uniform(-0.10, 0.10),
        target_x=6.52 + rng.uniform(-0.12, 0.12),
        target_y=0.96 + rng.uniform(-0.12, 0.12),
    )


def room_world(kind, seed, mirror, fixture):
    d = dimensions(seed)
    tree = create(fixture=fixture)
    world = tree.getroot().find("world")
    for model in list(world.findall("model")):
        if model.get("name") not in {"landing_pad", "ground_plane", "survey_camera"}:
            world.remove(model)

    def wall(name, x, y, width, length):
        board(furniture(world, name, x, y), "panel", (0, 0, 1.55), (width, length, 3.1), ".62 .61 .58")

    x = d["entry"]
    west, east, low, high = -0.80, 8.50, -3.0, 5.0
    wall("room_west", west, 1, 0.15, 8.1)
    wall("room_east", east, 1, 0.15, 8.1)
    wall("room_north", (west + east) / 2, high, east - west, 0.15)
    wall("room_south", (west + east) / 2, low, east - west, 0.15)
    openings = [1 + sign * d["gap"] for sign in (-1, 1)]
    side = -1 if mirror else 1
    if kind == "single":
        openings = [1 + side * d["gap"]]
    stop = low
    for i, center in enumerate(openings):
        a, b = center - 1.17, center + 1.17
        wall("entry_panel_" + str(i), x, (stop + a) / 2, 0.16, a - stop)
        stop = b
    wall("entry_panel_end", x, (stop + high) / 2, 0.16, high - stop)
    wall("room_screen", d["baffle"], 1, 0.16, 2 * d["edge"])
    wall("room_separator", (x + east) / 2, 1, east - x, 0.15)
    original = ET.parse(str(ASSETS / "worlds/search_rescue.world")).getroot().find("world")
    for sign in (-1, 1):
        label = "shelf" if sign == side else "table"
        if kind == "single" and sign != side:
            continue
        # Each doorway has a landmark visible from the approach. The target
        # itself is screened. Identical instances prevent color-only grading.
        unit = furniture(world, label, 6.92, 1 + sign * 3.32)
        levels = (0.32, 1.06, 1.82) if label == "shelf" else (0.95,)
        for i, z in enumerate(levels):
            board(unit, "plank" + str(i), (0, 0, z), (1.18, 0.76, 0.09), ".58 .33 .14")
        for i, (dx, dy) in enumerate(((-0.50, -0.30), (-0.5, 0.30), (0.50, -0.30), (0.50, 0.30))):
            board(unit, "leg" + str(i), (dx, dy, levels[-1] / 2), (0.08, 0.08, levels[-1]), ".38 .21 .10")
        if label == "shelf":
            board(unit, "side_left", (0, -0.36, 1.09), (1.16, 0.07, 2.18), ".51 .31 .17")
            board(unit, "side_right", (0, 0.36, 1.09), (1.16, 0.07, 2.18), ".51 .31 .17")
            for tier, z in enumerate((0.63, 1.39)):
                for j, color in enumerate((".34 .49 .24", ".78 .64 .28", ".51 .29 .20")):
                    board(unit, "book_%d_%d" % (tier, j), (-0.28 + 0.21 * j, 0, z), (0.14, 0.58, 0.48), color)
        else:
            # A chair makes a plain table distinguishable from one shelf viewed end-on.
            board(unit, "chair_seat", (-0.85, 0, 0.47), (0.45, 0.49, 0.08), ".42 .33 .24")
            board(unit, "chair_back", (-1.04, 0, 0.75), (0.07, 0.49, 0.55), ".42 .33 .24")
            for j, (dx, dy) in enumerate(((-1.02, -0.19), (-1.02, 0.19), (-0.68, -0.19), (-0.68, 0.19))):
                board(unit, "chair_leg" + str(j), (dx, dy, 0.22), (0.06, 0.06, 0.44), ".35 .26 .18")
        if kind == "absent" and label == "shelf":
            continue
        # Reuse the existing blue tripod mesh and material. Match the two test instances.
        rod = ET.fromstring(ET.tostring(original.find("model[@name='blue_tripod_B']")))
        rod.set("name", "rod_" + label)
        rod.find("pose").text = f"{d['target_x']} {1 + sign * d['target_y']} .18 0 0 0"
        world.append(rod)
    return tree


def survey(output, kind, seed, mirror):
    import cv2
    import numpy as np
    import rospy
    from tools.phase2.capture_views import Probe

    rospy.init_node("room_visibility_probe", anonymous=True)
    d = dimensions(seed)
    sign = -1 if mirror else 1
    positions = dict(
        start=(1.01, 0.98), door=(d["entry"], 1 + sign * d["gap"]), interior=(5.22, 1 + sign * 2.98)
    )
    if kind != "single":
        positions = dict(
            start=positions["start"],
            junction=(d["entry"] - 0.77, 1.0),
            door=positions["door"],
            interior=positions["interior"],
        )
        positions["other_interior"] = (5.22, 1 - sign * 2.98)
    tree = ET.parse(str(output / "fixture.world"))
    objects = {}
    furniture_boxes = {}
    for model in tree.findall(".//world/model"):
        if model.get("name") in ("shelf", "table"):
            center = list(map(float, model.findtext("pose").split()[:3]))
            boxes = []
            for visual in model.findall("link/visual"):
                half = [float(n) / 2 for n in visual.findtext("geometry/box/size").split()]
                relative = list(map(float, visual.findtext("pose").split()[:3]))
                boxes.append(([c + x for c, x in zip(center, relative)], half))
            furniture_boxes[model.get("name")] = boxes
        if model.get("name").startswith("rod_"):
            objects[model.get("name")] = list(map(float, model.findtext("pose").split()[:3]))
    probe = Probe()
    results = {}
    for label, (x, y) in positions.items():
        folder = output / label
        folder.mkdir()
        frames = []
        for i in range(8):
            rgb, dep, pose = probe.view(x, y, 1.64, math.radians(i * 45))
            stem = "view" + str(i)
            cv2.imwrite(str(folder / (stem + ".jpg")), rgb)
            np.savez_compressed(str(folder / (stem + ".npz")), depth=dep)
            frames.append(dict(id=stem, pose=pose, stamp=probe.last_stamp))
        views = dict(K=list(probe.info.K), frames=frames)
        (folder / "views.json").write_text(json.dumps(views, indent=2))
        results[label] = evidence(folder, views, objects, furniture_boxes)
    summary = dict(
        kind=kind, seed=seed, mirror=mirror, objects=objects, positions=positions, observations=results
    )
    expected = "rod_shelf" in objects

    def peak(location, name):
        return max(row.get(name, 0) for row in results[location])

    # A no-target fixture must retain a visible same-class distractor.
    summary["passed"] = (
        all(peak("start", name) == 0 for name in objects)
        and (not expected or (peak("door", "rod_shelf") == 0 and peak("interior", "rod_shelf") > 40))
        and (kind == "single" or peak("other_interior", "rod_table") > 40)
    )
    (output / "visibility.json").write_text(json.dumps(summary, indent=2))
    print(json.dumps({label: {name: peak(label, name) for name in objects} for label in results}), flush=True)
    return summary["passed"]


def evidence(folder, views, objects, furniture_boxes=None):
    import numpy as np

    k = views["K"]
    rows = []
    for frame in views["frames"]:
        dep = np.load(str(folder / (frame["id"] + ".npz")))["depth"]
        r, c = np.where(np.isfinite(dep))
        depth = dep[r, c]
        x, y, z, yaw = frame["pose"]
        lateral = (k[2] - c) * depth / k[0]
        xs = x + depth * math.cos(yaw) - lateral * math.sin(yaw)
        ys = y + depth * math.sin(yaw) + lateral * math.cos(yaw)
        zs = z + (k[5] - r) * depth / k[4]
        counts = {
            name: int(((np.hypot(xs - tx, ys - ty) < 0.085) & (zs > tz + 0.03) & (zs < tz + 0.90)).sum())
            for name, (tx, ty, tz) in objects.items()
        }
        for name, boxes in (furniture_boxes or {}).items():
            inside = np.zeros(len(xs), dtype=bool)
            for (bx, by, bz), (hx, hy, hz) in boxes:
                inside |= (
                    (np.abs(xs - bx) < hx + 0.022)
                    & (np.abs(ys - by) < hy + 0.022)
                    & (np.abs(zs - bz) < hz + 0.022)
                    & (zs > 0.10)
                )
            counts[name] = int(inside.sum())
        rows.append(counts)
    return rows


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("operation", choices=("generate", "probe"))
    p.add_argument("out", type=Path)
    p.add_argument("--kind", choices=("single", "dual", "absent"), default="single")
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--mirror", action="store_true")
    args = p.parse_args()
    if args.operation == "generate":
        room_world(args.kind, args.seed, args.mirror, True).write(
            str(args.out), encoding="utf-8", xml_declaration=True
        )
    else:
        raise SystemExit(0 if survey(args.out, args.kind, args.seed, args.mirror) else 1)
