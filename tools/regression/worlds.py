"""Fingerprint static SDF fixtures without launching Gazebo. Only the checkout URI is normalized."""

from hashlib import sha256
import json
import os
from pathlib import Path
import sys
from xml.etree.ElementTree import tostring

checkout = Path(os.environ.get("REPLAY_CHECKOUT", ".")).resolve()
sys.path.insert(0, str(checkout / "tools/phase2"))


def fingerprint():
    from backpack_fixture import replace_rods
    from make_world import create
    from room_world import dimensions, room_world
    from scene_specs import SCENES, conditions

    result = {}
    seed = 241

    def add(key, tree):
        xml = tostring(tree.getroot(), encoding="utf-8")
        xml = xml.replace(checkout.as_uri().encode(), b"file:///checkout")
        result[key] = sha256(xml).hexdigest()

    for mirror in (False, True):
        prefix = "right/" if mirror else "left/"
        add(prefix + "warehouse", create(mirror, False, False, True))
        for kind in ("dual", "single", "absent"):
            add(prefix + kind, room_world(kind, seed, mirror, False))
        tree = room_world("dual", seed, mirror, False)
        replace_rods(tree.getroot().find("world"), dimensions(seed), mirror)
        add(prefix + "adjacent_room_backpack", tree)
        for scene, module in SCENES.items():
            variants = list(conditions(scene))
            if scene == "two_room_backpacks":
                variants.append("change")
            for variant in variants:
                add(prefix + scene + "/" + variant, module.world(seed, mirror, variant))
    return result


if __name__ == "__main__":
    print(json.dumps(fingerprint(), indent=2, sort_keys=True))
