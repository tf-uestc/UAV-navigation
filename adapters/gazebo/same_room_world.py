"""Single-room topology with TWO red backpacks: target on a chair seat, distractor
on the floor. condition=far puts the distractor 3 m away; condition=near puts it
0.8 m from the chair, so colour alone cannot disambiguate and the instruction
("on the chair seat") must be grounded. No room/door cue exists.
"""

import random

from adapters.gazebo.backpack_fixture import bag, chair
from adapters.gazebo.make_world import board, create, furniture

CONDITIONS = ("far", "near")


def geometry(seed, mirror, condition="near"):
    if condition not in CONDITIONS:
        raise ValueError("Unsupported same-room condition")
    randomizer = random.Random(seed)
    side = -1 if mirror else 1
    chair_x = 4.8 + randomizer.uniform(-0.06, 0.06)
    chair_y = 1 + side * 0.9
    gap = 3.0 if condition == "far" else 0.8
    decoy_y = max(-2.0, min(4.0, chair_y - side * gap))
    return dict(
        side=side,
        chair=(chair_x, chair_y),
        gap=gap,
        red=(chair_x, chair_y, 0.56),
        decoy=(chair_x, decoy_y, 0.0),
        blue=(chair_x, decoy_y, 0.0),
        doors=[],
        entry_x=2.0,
    )


def world(seed, mirror, condition="near"):
    g = geometry(seed, mirror, condition)
    tree = create()
    scene = tree.getroot().find("world")
    for model in list(scene.findall("model")):
        if model.get("name") not in ("ground_plane", "landing_pad"):
            scene.remove(model)

    def wall(name, x, y, dx, dy):
        board(furniture(scene, name, x, y), "panel", (0, 0, 1.55), (dx, dy, 3.1), ".65 .63 .60")

    west, east, south, north = -0.92, 6.6, -2.45, 4.45
    wall("room_west", west, 1, 0.14, north - south)
    wall("room_east", east, 1, 0.14, north - south)
    wall("room_north", (west + east) / 2, north, east - west, 0.14)
    wall("room_south", (west + east) / 2, south, east - west, 0.14)
    chair(scene, *g["chair"])
    bag(scene, "bag_chair", *g["chair"], 0.56, "red")
    bag(scene, "bag_decoy", *g["decoy"][:2], 0, "red")
    return tree
