from pathlib import Path
import argparse
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
ASSETS = ROOT / "simulation" / "px4_gazebo_classic"


def field(parent, tag, value):
    ET.SubElement(parent, tag).text = str(value)


def furniture(world, name, x, y):
    model = ET.SubElement(world, "model", name=name)
    field(model, "static", "true")
    field(model, "pose", f"{x} {y} 0 0 0 0")
    return ET.SubElement(model, "link", name="body")


def board(link, name, xyz, size, color):
    for tag in ("collision", "visual"):
        part = ET.SubElement(link, tag, name=name + "_" + tag)
        field(part, "pose", " ".join(map(str, xyz)) + " 0 0 0")
        box = ET.SubElement(ET.SubElement(part, "geometry"), "box")
        field(box, "size", " ".join(map(str, size)))
        if tag == "visual":
            mat = ET.SubElement(part, "material")
            field(mat, "ambient", color + " 1")
            field(mat, "diffuse", color + " 1")


def create(mirror=False, absent=False, fixture=False, held_out=False):
    root = ET.parse(str(ASSETS / "worlds/search_rescue.world"))
    world = root.getroot().find("world")
    for model in world.findall("model"):
        if model.get("name") not in ("landing_pad", "ground_plane"):
            world.remove(model)
    side = -1 if mirror else 1
    shift = 0.35 if held_out else 0.0
    grey = ".55 .57 .60"
    wood = ".48 .27 .11"
    cream = ".88 .73 .48"
    for name, x, y, dx, dy in [
        ("divider", 3.25 + shift, 1, 0.22, 3.25),
        ("back_wall", 7.6, 1, 0.2, 9.6),
        ("entry_wall", -2.7, 1, 0.2, 9.6),
        ("north_wall", 2.45, 5.8, 10.5, 0.2),
        ("south_wall", 2.45, -3.8, 10.5, 0.2),
    ]:
        board(furniture(world, name, x, y), "panel", (0, 0, 1.65), (dx, dy, 3.3), grey)
    for label, sign, levels in [("shelf", side, (0.18, 0.94, 1.70, 2.45)), ("table", -side, (1.05,))]:
        frame = furniture(world, label, 4.35 + shift, 1 + sign * 2.85)
        for i, z in enumerate(levels):
            board(frame, f"plank{i}", (0, 0, z), (1.35, 1.4, 0.08), wood)
        for i, (x, y) in enumerate([(-0.59, -0.62), (-0.59, 0.62), (0.59, -0.62), (0.59, 0.62)]):
            board(frame, f"leg{i}", (x, y, levels[-1] / 2), (0.08, 0.08, levels[-1]), wood)
        if absent and label == "shelf":
            continue
        carton = furniture(world, "carton_" + label, 5.05 + shift, 1 + sign * 1.3)
        board(carton, "cardboard", (0, 0, 0.48), (0.78, 0.72, 0.96), cream)
        board(carton, "tape", (0, 0, 0.963), (0.12, 0.72, 0.006), wood)
    if fixture:
        # An evaluation-only optical probe. Its poses and ground truth never enter the policy.
        camera = ET.parse(str(ASSETS / "models/depth_camera/depth_camera.sdf")).getroot().find("model")
        camera.set("name", "survey_camera")
        camera.find("pose").text = "1.01 .98 1.65 0 0 0"
        link = camera.find("link")
        link.remove(link.find("visual"))
        field(link, "gravity", "false")
        field(link, "kinematic", "true")
        world.append(camera)
    return root


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Generate a Gazebo Classic occluded storage-room fixture")
    parser.add_argument("output", type=Path)
    for name in ("mirror", "absent", "fixture", "held-out"):
        parser.add_argument("--" + name, action="store_true")
    args = parser.parse_args()
    create(args.mirror, args.absent, args.fixture, args.held_out).write(
        str(args.output), encoding="utf-8", xml_declaration=True
    )
