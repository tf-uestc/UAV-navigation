"""Three-room corridor topology: start / middle / far rooms in a row, two doorways.

Target desk+red backpack sits in the middle room (condition=near) or the far room
(condition=far). The far room is not visible from the launch pad, forcing search
and memory of which rooms were already inspected.
"""

import random

from adapters.gazebo.backpack_fixture import bag
from adapters.gazebo.make_world import board, create, furniture

CONDITIONS = ("near", "far")


def geometry(seed, mirror, condition="far"):
    if condition not in CONDITIONS:
        raise ValueError("Unsupported three-room condition")
    randomizer = random.Random(seed)
    side = -1 if mirror else 1
    door_y = 1 + 0.19 * side
    # near: offset the FIRST doorway so the middle-room target is NOT visible from
    # the launch pad (drone must enter); far: both doors aligned (straight run).
    door1_y = door_y if condition == "far" else 1 - side * 1.2
    target_x = (3.3 if condition == "near" else 5.5) + randomizer.uniform(-0.06, 0.06)
    table_y = 1 + side * (0.64 + randomizer.uniform(-0.05, 0.05))
    return dict(
        side=side,
        door1_x=2.2,
        door2_x=4.4,
        door_y=door_y,
        door1_y=door1_y,
        door2_y=door_y,
        door_width=2.0,
        table=(target_x, table_y),
        top=0.86,
        red=(target_x + 0.24, table_y, 1.11),
        blue=(0.6, 1 - 0.84 * side, 0.25),
        doors=[("x", 2.2, door1_y, 2.0), ("x", 4.4, door_y, 2.0)],
        entry_x=None,
    )


def world(seed, mirror, condition="far"):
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
    for tag, dx, dy in (("one", g["door1_x"], g["door1_y"]), ("two", g["door2_x"], g["door2_y"])):
        for name, low, high in (
            ("partition_%s_south" % tag, south, dy - g["door_width"] / 2),
            ("partition_%s_north" % tag, dy + g["door_width"] / 2, north),
        ):
            wall(name, dx, (low + high) / 2, 0.16, high - low)
    table = furniture(scene, "desk", *g["table"])
    board(table, "top", (0, 0, g["top"] - 0.045), (1.42, 2.16, 0.09), ".53 .37 .22")
    for i, (x, y) in enumerate(((-0.61, -0.98), (0.61, -0.98), (-0.61, 0.98), (0.61, 0.98))):
        board(table, "leg%d" % i, (x, y, 0.39), (0.08, 0.08, 0.78), ".36 .24 .16")
    bag(scene, "bag_desk", *g["red"][:2], g["top"], "red")
    bag(scene, "bag_floor", *g["blue"][:2], 0, "blue")
    return tree
