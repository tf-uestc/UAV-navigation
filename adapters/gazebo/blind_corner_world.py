"""T4 replacement topology (alcove): one outer room split by a partition whose
doorway is offset toward one corner. condition=low opens a 2.3 m doorway aligned
with the target chair (target visible from the launch pad); condition=high narrows
the doorway to 1.0 m and puts the target in the opposite corner behind the
partition, so it is NOT visible from launch and the drone must enter the doorway
and search the blind corner (spatial reasoning / viewpoint selection).

Replaces the earlier central-shelf design whose smoke flights crashed the
simulator; this reuses the proven two-room partition construction.
"""

import random

from adapters.gazebo.backpack_fixture import bag, chair
from adapters.gazebo.make_world import board, create, furniture

CONDITIONS = ("low", "high")


def geometry(seed, mirror, condition="high"):
    if condition not in CONDITIONS:
        raise ValueError("Unsupported alcove condition")
    randomizer = random.Random(seed)
    side = -1 if mirror else 1
    wall_x = 3.6
    door_width = 2.3 if condition == "low" else 1.6
    door_y = 1 + side * (0.2 if condition == "low" else 1.4)
    chair_x = 5.2 + randomizer.uniform(-0.06, 0.06)
    chair_y = door_y if condition == "low" else 1 - side * 1.6
    return dict(
        side=side,
        wall_x=wall_x,
        door_y=door_y,
        door_width=door_width,
        chair=(chair_x, chair_y),
        red=(chair_x, chair_y, 0.56),
        blue=(0.6, 1 - 0.84 * side, 0.25),
        doors=[("x", wall_x, door_y, door_width)],
        entry_x=None,
    )


def world(seed, mirror, condition="high"):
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
    for name, low, high in (
        ("partition_south", south, g["door_y"] - g["door_width"] / 2),
        ("partition_north", g["door_y"] + g["door_width"] / 2, north),
    ):
        wall(name, g["wall_x"], (low + high) / 2, 0.16, high - low)
    chair(scene, *g["chair"])
    bag(scene, "bag_chair", *g["chair"], 0.56, "red")
    bag(scene, "bag_floor", *g["blue"][:2], 0, "blue")
    return tree
