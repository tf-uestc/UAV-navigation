"""Reproject sealed, static H measurements at a second physical height.

Use the identical camera matrices, initial sensor positions, LiDAR returns and
depth observations.  No new measurements, estimates or additional independent
samples are implied.  Existing surveys are strictly read-only.  Hard links are
used only for immutable input files so that a second raw replay is possible.
"""
import argparse
import json
import os
from pathlib import Path
import re
import stat

from . import corridors, terrain


ALTITUDES = (2.2, 2.7, 1.9)
BASE = ("plan.json", "capture.jsonl", "atlas.npz", "atlas.png", "summary.json")


def link_checked(root, target, relative, expected):
    """Only a regular file below the source can be a shared measurement."""
    src, dest = root/relative, target/relative
    if (relative.is_absolute() or ".." in relative.parts or root not in src.resolve().parents
            or not stat.S_ISREG(src.lstat().st_mode) or terrain.digest(src) != expected):
        raise ValueError("missing, redirected or changed input")
    dest.parent.mkdir(parents=True, exist_ok=True)
    if target not in dest.resolve().parents:
        raise ValueError("redirected destination")
    os.link(src, dest, follow_symlinks=False)


def inputs(root):
    original = corridors.Patch.read(root, .39)
    if original.z != 3.2 or original.proof["planned"] != original.proof["stations"]:
        raise ValueError("needs a complete original survey at 3.2 m")
    plan = corridors.read_record(root/"plan.json")
    accepted, _ = terrain.verified(root, plan)
    if len(accepted) != original.proof["planned"]:
        raise ValueError("required raw stations are missing")
    summary = corridors.read_record(root/"summary.json")
    files = {Path(key): summary["hashes"][key] for key in BASE[:-1]}
    files[Path(BASE[-1])] = original.proof["hashes"][BASE[-1]]
    for line in (root/"capture.jsonl").read_bytes().splitlines():
        row = json.loads(line)
        if row["stored"] is not True:
            continue
        for folder, field in (("engine", "engine_files"), ("path", "files")):
            for key, digest in row[field].items():
                relative = Path(row[folder])/key
                if files.setdefault(relative, digest) != digest:
                    raise ValueError("conflicting capture manifest")
    return files, original.proof


def reproject(source, z, *, verify=False):
    if source.is_symlink() or not re.fullmatch(r"hs[1-9]", source.name) or z not in ALTITUDES:
        raise ValueError("unregistered H area or height")
    root = source.resolve(strict=True)
    target = root.with_name(root.name+"z"+str(round(z*10)))
    if target.is_symlink() or (not verify and target.exists()):
        raise ValueError("new survey output required")
    files, original = inputs(root)
    if not verify:
        target.mkdir()
        for relative, expected in sorted(files.items()):
            link_checked(root, target, relative, expected)
        corridors.fuse(target, z)
    patch = corridors.Patch.read(target, .39, raw=True)
    for relative, expected in files.items():
        left, right = root/relative, target/relative
        if (right.is_symlink() or target not in right.resolve().parents or
                not left.samefile(right) or terrain.digest(right) != expected):
            raise ValueError("measurement substitution")
    if (patch.z != z or original["bounds"] != patch.proof["bounds"]
            or original["stations"] != patch.proof["stations"]
            or original != corridors.read_record(root/"slice.json")):
        raise ValueError("source or projection changed")
    proof = dict(version="registered-static-reslice-v1", survey=source.name,
                 source_slice=corridors.identity(original), altitude=z, reused_files=len(files),
                 reused_stations=original["stations"], new_exposures=0,
                 slice_sha=corridors.identity(patch.proof), stems=len(patch.stems))
    note = target/"reslice.json"
    if verify:
        if proof != corridors.read_record(note):
            raise ValueError("projection receipt changed")
    else:
        with note.open("xb") as handle:
            handle.write(terrain.canonical(proof))
    return proof


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("--altitude", type=float, choices=ALTITUDES, required=True)
    parser.add_argument("--verify", action="store_true")
    args = parser.parse_args()
    print(json.dumps(reproject(args.source, args.altitude, verify=args.verify), sort_keys=True))
