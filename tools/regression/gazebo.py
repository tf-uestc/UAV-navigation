"""Recompute the post-recognition Gazebo identity gate from recorded evidence, offline."""

import argparse
from collections import Counter
import json
import os
from pathlib import Path, PurePosixPath
import tempfile
from types import SimpleNamespace
from unittest.mock import patch
from zipfile import ZipFile

from navigation_core.perception.verifier import check


def replay(path):
    checked, differences = Counter(), []
    with ZipFile(path) as z, tempfile.TemporaryDirectory() as tmp:
        names = set(z.namelist())
        for idx, name in enumerate(sorted(n for n in names if n.endswith("/identity.json"))):
            parent = PurePosixPath(name).parent
            run = parent.parent
            view = json.loads(z.read(str(parent / "views.json")))
            original = json.loads(z.read(name))
            response = json.loads(z.read(str(parent / "recognition.json")))["response"]
            folder = Path(tmp) / str(idx)
            folder.mkdir()
            for i, frame in enumerate(view["frames"]):
                if frame["id"] != "view%d" % i:
                    raise ValueError("unexpected frame id")
                for ext in (".jpg", ".npz"):
                    file = frame["id"] + ext
                    (folder / file).write_bytes(z.read(str(parent / file)))
            proposal_path = str(parent / "decision.json")
            proposal = (
                json.loads(z.read(proposal_path))["decision"].get("target")
                if proposal_path in names
                else None
            )
            taskfile = next(s for s in names if s.startswith(str(run / "task-")) and s.endswith(".json"))
            task = json.loads(z.read(taskfile))["parsed"]
            answer = dict(choices=[dict(message=dict(content=json.dumps(response)))])

            def recorded(*a, **kw):
                return SimpleNamespace(
                    ok=True, status_code=200, json=lambda: answer, raise_for_status=lambda: None
                )

            with patch.dict(
                os.environ, dict(PHASE2_POLICY="A", VLM_MODEL="recorded", VLM_API_KEY="unused")
            ), patch("navigation_core.perception.instruction.describe", return_value=task):
                check(folder, view, task["subject"], proposal=proposal, post=recorded)
            got = json.loads((folder / "identity.json").read_bytes())
            checked[got["verdict"]] += 1
            if any(got[k] != original[k] for k in ("subject", "verdict", "projection_source")):
                differences.append(name)
    return dict(records=sum(checked.values()), verdicts=checked, differences=differences)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path)
    result = replay(parser.parse_args().archive)
    print(json.dumps(result, indent=2))
    if result["differences"] or not result["records"]:
        raise SystemExit(1)
