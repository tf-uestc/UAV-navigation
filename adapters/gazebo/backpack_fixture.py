"""Procedural static Gazebo backpack with rounded body, pocket, zips, straps and carry handle."""

from xml.etree import ElementTree as ET
from adapters.gazebo.make_world import board, furniture


def oval(link, name, xyz, radii, color):
    # A single low-poly mesh can be scaled to ellipsoids in Gazebo Classic.
    from pathlib import Path

    mesh = (Path(__file__).resolve().parents[2] / "tools/phase2/backpack-unit.dae").resolve().as_uri()
    part = ET.SubElement(link, "visual", name=name)
    ET.SubElement(part, "pose").text = " ".join(map(str, xyz)) + " 0 0 0"
    shape = ET.SubElement(ET.SubElement(part, "geometry"), "mesh")
    ET.SubElement(shape, "uri").text = mesh
    ET.SubElement(shape, "scale").text = " ".join(map(str, radii))
    material = ET.SubElement(part, "material")
    ET.SubElement(material, "ambient").text = color + " 1"
    ET.SubElement(material, "diffuse").text = color + " 1"


def chair(world, x, y):
    link = furniture(world, "target_chair", x, y)
    board(link, "seat", (0, 0, 0.52), (0.60, 0.61, 0.08), ".48 .30 .17")
    board(link, "back", (0.26, 0, 0.87), (0.075, 0.58, 0.65), ".48 .30 .17")
    for i, (dx, dy) in enumerate([(-0.23, -0.23), (-0.23, 0.23), (0.23, -0.23), (0.23, 0.23)]):
        board(link, "leg%d" % i, (dx, dy, 0.25), (0.065, 0.065, 0.50), ".34 .24 .16")


def bag(world, name, x, y, base, color="red"):
    link = furniture(world, name, x, y)
    shell, pocket = {"red": (".75 .035 .045", ".62 .025 .030"), "blue": (".025 .14 .76", ".02 .09 .56")}[
        color
    ]
    # Backpack front faces the doorway at negative X. Z origin is support top.
    oval(link, "shell", (0, 0, base + 0.25), (0.16, 0.225, 0.25), shell)
    oval(link, "front_pocket", (-0.135, 0, base + 0.17), (0.078, 0.17, 0.12), pocket)
    board(link, "pocket_zip", (-0.185, 0, base + 0.22), (0.02, 0.24, 0.012), ".12 .13 .14")
    board(link, "zip_pull", (-0.194, -0.085, base + 0.197), (0.018, 0.013, 0.042), ".65 .63 .58")
    for i, y0 in enumerate((-0.12, 0.12)):
        oval(link, "strap%d" % i, (0.135, y0, base + 0.255), (0.048, 0.031, 0.165), ".16 .12 .13")
    for i, y0 in enumerate((-0.053, 0.053)):
        board(link, "handle%d" % i, (0, y0, base + 0.49), (0.028, 0.026, 0.08), ".12 .12 .12")
    board(link, "handle_top", (0, 0, base + 0.525), (0.028, 0.12, 0.022), ".12 .12 .12")
    collision = ET.SubElement(link, "collision", name="body_collision")
    ET.SubElement(collision, "pose").text = "0 0 %s 0 0 0" % (base + 0.24)
    geom = ET.SubElement(ET.SubElement(collision, "geometry"), "box")
    ET.SubElement(geom, "size").text = ".30 .40 .48"


def replace_rods(world, layout, mirror):
    side = -1 if mirror else 1
    for name in ("rod_shelf", "rod_table"):
        model = world.find("model[@name='%s']" % name)
        if model is not None:
            world.remove(model)
    x, y = layout["target_x"], 1 + side * layout["target_y"]
    chair(world, x, y)
    bag(world, "red_backpack_chair", x, y, 0.56)
    bag(world, "red_backpack_floor", x, 1 - side * layout["target_y"], 0.0)
