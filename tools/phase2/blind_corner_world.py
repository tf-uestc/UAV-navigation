"""Single-room topology with a central occluding shelf: the target chair+red bag
sits behind it. condition=low uses a 0.9 m shelf (target visible over it from the
launch height); condition=high uses a 2.2 m shelf that fully blocks line of sight,
so the drone must fly around the shelf ends to observe the target (viewpoint /
occlusion reasoning).
"""
import random

from backpack_fixture import bag, chair
from make_world import board, create, furniture

CONDITIONS = ("low", "high")


def geometry(seed, mirror, condition="high"):
    if condition not in CONDITIONS:
        raise ValueError("Unsupported blind-corner condition")
    randomizer = random.Random(seed)
    side = -1 if mirror else 1
    chair_x = 5.2 + randomizer.uniform(-.06, .06)
    chair_y = 1 + side * 1.4
    height = .9 if condition == "low" else 2.2
    return dict(side=side, chair=(chair_x, chair_y), shelf_height=height,
                red=(chair_x, chair_y, .56),
                blue=(0.6, 1 - .84 * side, .25),
                doors=[], entry_x=2.0)


def world(seed, mirror, condition="high"):
    g = geometry(seed, mirror, condition)
    tree = create()
    scene = tree.getroot().find("world")
    for model in list(scene.findall("model")):
        if model.get("name") not in ("ground_plane", "landing_pad"):
            scene.remove(model)

    def wall(name, x, y, dx, dy):
        board(furniture(scene, name, x, y), "panel", (0, 0, 1.55),
              (dx, dy, 3.1), ".65 .63 .60")

    west, east, south, north = -.92, 6.6, -2.45, 4.45
    wall("room_west", west, 1, .14, north - south)
    wall("room_east", east, 1, .14, north - south)
    wall("room_north", (west + east) / 2, north, east - west, .14)
    wall("room_south", (west + east) / 2, south, east - west, .14)
    h = g["shelf_height"]
    board(furniture(scene, "occluder_shelf", 3.6, 1.0), "panel", (0, 0, h / 2),
          (.3, 3.0, h), ".55 .40 .25")
    chair(scene, *g["chair"])
    bag(scene, "bag_chair", *g["chair"], .56, "red")
    bag(scene, "bag_floor", *g["blue"][:2], 0, "blue")
    return tree