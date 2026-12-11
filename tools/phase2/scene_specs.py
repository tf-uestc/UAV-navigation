"""Scene registry: normalised geometry, instruction, step budget and condition
tokens for every topology used by the A-G matrix. Keeps grading and the runner
scene-agnostic instead of hard-coding the two-room world.
"""
import blind_corner_world
import same_room_world
import three_room_world
import two_room_world

SCENES = {
    "two_room_backpacks": two_room_world,
    "three_room_backpacks": three_room_world,
    "same_room_backpacks": same_room_world,
    "blind_corner_backpacks": blind_corner_world,
}

INSTRUCTIONS = {
    "two_room_backpacks": "请找到房间里的红色背包。",
    "three_room_backpacks": "请找到房间里的红色背包。",
    "same_room_backpacks": "请找到椅面上的红色背包。",
    "blind_corner_backpacks": "请找到房间里的红色背包。",
}

CONDITIONS = {
    "two_room_backpacks": ("clear", "partial"),
    "three_room_backpacks": ("near", "far"),
    "same_room_backpacks": ("far", "near"),
    "blind_corner_backpacks": ("low", "high"),
}

STEPS = {
    ("two_room_backpacks", "clear"): 5,
    ("two_room_backpacks", "partial"): 5,
    ("three_room_backpacks", "near"): 6,
    ("three_room_backpacks", "far"): 8,
    ("same_room_backpacks", "far"): 5,
    ("same_room_backpacks", "near"): 5,
    ("blind_corner_backpacks", "low"): 6,
    ("blind_corner_backpacks", "high"): 6,
}


def conditions(scene):
    return CONDITIONS[scene]


def instruction(scene, condition):
    return INSTRUCTIONS[scene]


def steps(scene, condition):
    return STEPS[(scene, condition)]


def geometry(scene, seed, mirror, condition):
    mod = SCENES[scene]
    if scene == "two_room_backpacks":
        g = mod.geometry(seed, mirror)
    else:
        g = mod.geometry(seed, mirror, condition)
    g = dict(g)
    if "doors" not in g:
        g["doors"] = [("x", g["door_x"], g["door_y"], g["door_width"])]
        g["entry_x"] = None
    return g