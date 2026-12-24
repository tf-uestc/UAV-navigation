"""Gazebo staging and scoring geometry for the two-room backpack experiment."""

import random

from adapters.gazebo.backpack_fixture import bag
from adapters.gazebo.make_world import board, create, furniture


CONDITIONS = ("clear", "partial", "change")


def geometry(seed, mirror):
    randomizer = random.Random(seed)
    side = -1 if mirror else 1
    table_x = 6.51 + randomizer.uniform(-0.08, 0.08)
    table_y = 1 + side * (0.64 + randomizer.uniform(-0.06, 0.06))
    return dict(
        side=side,
        door_x=3.12,
        door_y=1 + 0.19 * side,
        door_width=2.32,
        table=(table_x, table_y),
        top=0.86,
        red=(table_x + 0.24, table_y, 1.11),
        blue=(table_x - 0.48, 1 - 0.84 * side, 0.25),
        box_front=(table_x - 0.42, table_y - 0.21 * side),
        box_aside=(table_x - 0.42, table_y + 0.79 * side),
    )


def world(seed, mirror, condition):
    if condition not in CONDITIONS:
        raise ValueError("Unsupported observation condition")
    g = geometry(seed, mirror)
    tree = create()
    scene = tree.getroot().find("world")
    for model in list(scene.findall("model")):
        if model.get("name") not in ("ground_plane", "landing_pad"):
            scene.remove(model)

    def wall(name, x, y, dx, dy):
        board(furniture(scene, name, x, y), "panel", (0, 0, 1.55), (dx, dy, 3.1), ".65 .63 .60")

    west, east, south, north = -0.92, 8.65, -2.45, 4.45
    wall("room_west", west, 1, 0.14, north - south)
    wall("room_east", east, 1, 0.14, north - south)
    wall("room_north", (west + east) / 2, north, east - west, 0.14)
    wall("room_south", (west + east) / 2, south, east - west, 0.14)
    for name, low, high in (
        ("partition_south", south, g["door_y"] - g["door_width"] / 2),
        ("partition_north", g["door_y"] + g["door_width"] / 2, north),
    ):
        wall(name, g["door_x"], (low + high) / 2, 0.16, high - low)
    table = furniture(scene, "desk", *g["table"])
    board(table, "top", (0, 0, g["top"] - 0.045), (1.42, 2.16, 0.09), ".53 .37 .22")
    for i, (x, y) in enumerate(((-0.61, -0.98), (0.61, -0.98), (-0.61, 0.98), (0.61, 0.98))):
        board(table, "leg%d" % i, (x, y, 0.39), (0.08, 0.08, 0.78), ".36 .24 .16")
    board(table, "book", (0.4, -0.78 * g["side"], 0.895), (0.34, 0.27, 0.07), ".22 .41 .27")
    board(table, "pages", (0.4, -0.78 * g["side"], 0.938), (0.32, 0.25, 0.016), ".77 .76 .66")
    bag(scene, "bag_desk", *g["red"][:2], g["top"], "red")
    bag(scene, "bag_floor", *g["blue"][:2], 0, "blue")
    where = g["box_aside"] if condition == "clear" else g["box_front"]
    carton = furniture(scene, "desk_carton", *where)
    board(carton, "carton", (0, 0, g["top"] + 0.28), (0.43, 0.48, 0.56), ".64 .52 .36")
    board(carton, "tape", (0, 0, g["top"] + 0.562), (0.43, 0.055, 0.005), ".77 .70 .53")
    return tree
