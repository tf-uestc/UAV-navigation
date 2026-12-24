"""Freeze experiment code and configuration across platforms."""

import hashlib
from navigation_core.settings import ROOT


def sources():
    files = [ROOT / "run.py"]
    for name in ("adapters", "navigation_core", "benchmarks", "configs"):
        files.extend(f for f in (ROOT / name).rglob("*") if f.suffix in (".py", ".yaml"))
    return sorted(files, key=lambda p: p.relative_to(ROOT).as_posix())


def code_hash():
    """Include adapter, benchmark, core and configuration. Never resume across revisions."""
    digest = hashlib.sha256()
    for path in sources():
        digest.update(path.relative_to(ROOT).as_posix().encode())
        digest.update(path.read_bytes().replace(b"\r\n", b"\n"))
    return digest.hexdigest()
