"""Gazebo staging and scoring geometry for the two-room backpack experiment."""
import random

from backpack_fixture import bag
from make_world import board, create, furniture


CONDITIONS = ("clear", "partial", "change")


def geometry(seed, mirror):
    randomizer = random.Random(seed)
    side = -1 if mirror else 1
    table_x = 6.51 + randomizer.uniform(-.08, .08)
    table_y = 1 + side * (.64 + randomizer.uniform(-.06, .06))
    return dict(side=side, door_x=3.12, door_y=1 + .19 * side, door_width=2.32,
                table=(table_x, table_y), top=.86,
                red=(table_x + .24, table_y, 1.11),
                blue=(table_x - .48, 1 - .84 * side, .25),
                box_front=(table_x - .42, table_y - .21 * side),
                box_aside=(table_x - .42, table_y + .79 * side))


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
        board(furniture(scene, name, x, y), "panel", (0, 0, 1.55),
              (dx, dy, 3.1), ".65 .63 .60")

    west, east, south, north = -.92, 8.65, -2.45, 4.45
    wall("room_west", west, 1, .14, north-south)
    wall("room_east", east, 1, .14, north-south)
    wall("room_north", (west+east)/2, north, east-west, .14)
    wall("room_south", (west+east)/2, south, east-west, .14)
    for name, low, high in (("partition_south", south, g["door_y"]-g["door_width"]/2),
                            ("partition_north", g["door_y"]+g["door_width"]/2, north)):
        wall(name, g["door_x"], (low+high)/2, .16, high-low)
    table = furniture(scene, "desk", *g["table"])
    board(table, "top", (0, 0, g["top"]-.045), (1.42, 2.16, .09), ".53 .37 .22")
    for i, (x, y) in enumerate(((-.61, -.98), (.61, -.98), (-.61, .98), (.61, .98))):
        board(table, "leg%d" % i, (x, y, .39), (.08, .08, .78), ".36 .24 .16")
    board(table, "book", (.4, -.78*g["side"], .895), (.34, .27, .07), ".22 .41 .27")
    board(table, "pages", (.4, -.78*g["side"], .938), (.32, .25, .016), ".77 .76 .66")
    bag(scene, "bag_desk", *g["red"][:2], g["top"], "red")
    bag(scene, "bag_floor", *g["blue"][:2], 0, "blue")
    where = g["box_aside"] if condition == "clear" else g["box_front"]
    carton = furniture(scene, "desk_carton", *where)
    board(carton, "carton", (0, 0, g["top"]+.28), (.43, .48, .56), ".64 .52 .36")
    board(carton, "tape", (0, 0, g["top"]+.562), (.43, .055, .005), ".77 .70 .53")
    return tree
