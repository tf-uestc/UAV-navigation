"""Replay archived P1/P3 messages through the online entry; no writes to historical archives."""
import argparse
import json
import os
from collections import Counter
from pathlib import Path
from unittest.mock import patch

import cv2
import numpy as np

from navigation_core.perception.proposal import observe
from tools.experiments.prompt_decision.common import MODEL, paths, folder, read, digest


class Replay:
    def __init__(self, receipts, counts):
        self.source = receipts
        self.next = 0
        self.counts = counts

    def post(self, url, **kwargs):
        self.next += 1
        rec = read(self.source/(str(self.next)+".json"))
        if digest(kwargs["json"]) != rec["input_sha256"]:
            raise AssertionError(str(self.source)+" message differs from frozen study")
        self.counts[rec["arm"]+"_requests"] += 1
        self.reply = rec["reply"]
        self.status_code = 200
        return self

    def json(self):
        return {"choices": [{"message": {"content": self.reply}}], "usage": {}}

    def raise_for_status(self):
        pass

    def verify(self, *args, **kwargs):
        # No paid calls. Exercise the unverified backup path only.
        return None


def verify(old, study):
    import tempfile
    index = paths(old)
    counts = Counter()
    cv2.setNumThreads(1)
    with tempfile.TemporaryDirectory() as tmp, patch.dict(os.environ, VLM_MODEL=MODEL, VLM_API_KEY="offline"), \
            patch("navigation_core.perception.proposal.project", return_value=None), \
            patch("requests.post", side_effect=AssertionError("network prohibited")):
        for phase in ("refine", "test"):
            for state in sorted((study/"receipts"/phase).iterdir()):
                if not state.is_dir():
                    continue
                f = folder(index, state.name)
                v = read(f/"views.json")
                sites = read(f/"choices.json")
                images = {p.name: cv2.imdecode(np.frombuffer(p.read_bytes(), np.uint8), cv2.IMREAD_COLOR)
                          for p in [f/"map.png", *(f/(a["id"]+".jpg") for a in v["frames"])]}
                for name in ("P1", "P3"):
                    dst = Path(tmp)/phase/state.name/name
                    dst.mkdir(parents=True)
                    (dst/"views.json").write_bytes((f/"views.json").read_bytes())
                    replay = Replay(state/name, counts)
                    with patch("cv2.imread", new=lambda p: images[Path(p).name]):
                        try:
                            d, _, _ = observe(dst, v["task"]["subject"], sites, [], "A", replay, name+"-v3")
                        except RuntimeError as err:
                            if str(err) != "bounded cloud retries exhausted; see receipts":
                                raise
                            counts[name+"_invalid"] += 1
                        else:
                            counts[name+"_"+d["proposal"]["intent"]] += 1
                    assert replay.next == len(list((state/name).glob("*.json")))
                    counts[name+"_states"] += 1
    if counts["P1_states"] != 230 or counts["P3_states"] != 230:
        raise ValueError("incomplete frozen archive")
    return dict(counts)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--old", type=Path, required=True)
    p.add_argument("--study", type=Path, required=True)
    a = p.parse_args()
    print(json.dumps(verify(a.old, a.study), sort_keys=True))
