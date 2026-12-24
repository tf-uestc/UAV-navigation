"""Scene registry: normalised geometry, instruction, step budget and condition
tokens for every topology used by the A-G matrix. Keeps grading and the runner
scene-agnostic instead of hard-coding the two-room world.
"""
from pathlib import Path
import sys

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

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from navigation_core.settings import load

_specs = load('gazebo')['scenes']
INSTRUCTIONS = {s: _specs[s]['matrix_instruction'] for s in SCENES}
CONDITIONS = {s: tuple(c for c in _specs[s]['conditions'] if c != 'change') for s in SCENES}
STEPS = {(s, c): _specs[s]['conditions'][c] for s in SCENES for c in CONDITIONS[s]}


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
