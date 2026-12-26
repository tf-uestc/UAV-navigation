"""Build an allowlisted, self-contained replay sample without client credentials."""
import argparse
from dataclasses import asdict
import hashlib
import io
import json
from pathlib import Path
import re
import tarfile

from .dataset import arguments, selected

INPUT = re.compile(r"(?:view[0-9]+\.(?:jpg|npz|png)|navigation-grid\.npz|map\.png|"
                   r"(?:views|scan|choices|memory|decision|recognition|identity|cloud-\d+|verify-\d+)\.json)")
SENSITIVE = re.compile(rb"(?:bearer\s+\S{12,}|sk-[\w.-]{18,}|authorization\"\s*:|PRIVATE KEY-----)", re.I)


def package(episodes, path):
    path.parent.mkdir(parents=True,exist_ok=True)
    index, hashes = [], []
    def put(name, blob):
        if SENSITIVE.search(blob) and name.endswith(".json"):
            raise ValueError("review source before transfer: "+name)
        if not re.fullmatch("[a-zA-Z0-9._/-]+",name) or ".." in name or name.startswith("/"):
            raise ValueError("unsafe relative path")
        item=tarfile.TarInfo(name)
        item.size=len(blob)
        item.mode=0o600
        archive.addfile(item,io.BytesIO(blob))
        hashes.append(hashlib.sha256(blob).hexdigest()+"  "+name)

    with tarfile.open(path, "x:gz", compresslevel=1) as archive:
        for ep in episodes:
            index.append(dict(asdict(ep),folder=ep.slug))
            put(ep.slug+"/actions.json",(ep.folder/"actions.json").read_bytes())
            for step in ep.observations(True):
                for src in sorted(step.iterdir()):
                    if INPUT.fullmatch(src.name):
                        put("/".join([ep.slug,step.name,src.name]),src.read_bytes())
        put("index.json",json.dumps(index).encode())
        put("inputs.sha256",("\n".join(hashes)+"\n").encode())
    print(len(index),len(hashes)-1,hashlib.sha256(path.read_bytes()).hexdigest(),path)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    arguments(parser)
    parser.set_defaults(groups=["A4"])
    args=parser.parse_args()
    if not args.tasks:
        parser.error("list the individual tasks to be shared with the local device")
    package(selected(args),args.out)
