"""Object-level memory from RGB-D observations; no simulator object names or poses."""

import argparse
import json
import math
import os
import time
from pathlib import Path

import cv2
import numpy as np
import requests

from navigation_core.perception.ranking import INSTRUCTION
from navigation_core.perception.vlm import API, image


def extract(folder, instruction):
    survey = json.loads((folder / "views.json").read_text())
    query = (
        "Given this task: "
        + instruction
        + " . Inspect eight indexed views. List clearly visible relevant landmarks, "
        "objects and distractors. Give up to one best view per physical instance. "
        "Use the narrowest box enclosing the visible object, coordinates normalized 0..1000. "
        'Reply with JSON only: {"observations":[{"label":"shelf","view":0,"box":[x1,y1,x2,y2]}]}. '
        "Use short object nouns as labels. No guesses about things hidden by the divider."
    )
    content = [dict(type="text", text=query)]
    for i, v in enumerate(survey["frames"]):
        content.extend(
            [dict(type="text", text=f"View {i}"), image(cv2.imread(str(folder / (v["id"] + ".jpg"))))]
        )
    cached = folder / "observations.json"
    if cached.exists():
        data = json.loads(cached.read_text())
    else:
        t = time.monotonic()
        r = requests.post(
            API,
            headers={"Authorization": "Bearer " + os.environ["VLM_API_KEY"]},
            json=dict(
                model=os.environ["VLM_MODEL"],
                messages=[dict(role="user", content=content)],
                modalities=["text"],
                reasoning_effort="none",
                response_format=dict(type="json_object"),
                max_tokens=650,
                stream=False,
            ),
            timeout=(6, 65),
        )
        if not r.ok:
            error = r.json().get("error", {})
            (folder / "observations-api-failure.json").write_text(
                json.dumps(dict(http=r.status_code, code=error.get("code"), seconds=time.monotonic() - t))
            )
        r.raise_for_status()
        body = r.json()
        data = dict(
            prompt=query,
            reply=body["choices"][0]["message"]["content"],
            usage=body.get("usage"),
            request_id=body.get("id"),
            seconds=round(time.monotonic() - t, 3),
        )
        cached.write_text(json.dumps(data, indent=2))
    landmarks = []
    k = survey["K"]
    decoded = json.loads(data["reply"])
    entries = decoded if isinstance(decoded, list) else decoded["observations"]
    for ob in entries:
        if not isinstance(ob, dict) or not isinstance(ob.get("label"), str) or not ob["label"].strip():
            continue
        idx = ob.get("view")
        box = ob.get("box")
        if (
            type(idx) is not int
            or not 0 <= idx < len(survey["frames"])
            or not isinstance(box, list)
            or len(box) != 4
        ):
            continue
        f = survey["frames"][idx]
        dep = np.load(str(folder / (f["id"] + ".npz")))["depth"]
        h, w = dep.shape
        a, b, c, d = np.rint(np.array(box) * [w, h, w, h] / 1000.0).astype(int)
        if not (0 <= a < c <= w and 0 <= b < d <= h):
            continue
        rr, cc = np.where(np.isfinite(dep[b:d, a:c]))
        depths = dep[b + rr, a + cc]
        valid = (depths > 0.3) & (depths < 10.0)
        depths, rr, cc = depths[valid], rr[valid], cc[valid]
        if len(depths) < 12:
            continue
        # Favor a supported near surface within the semantic box. These are
        # approximate landmark positions for ranking, never flight destinations.
        q = float(np.percentile(depths, 25))
        keep = np.abs(depths - q) < 0.25
        if keep.sum() < 10:
            continue
        u = a + float(np.median(cc[keep]))
        depth = float(np.median(depths[keep]))
        x, y, z, yaw = f["pose"]
        left = (k[2] - u) * depth / k[0]
        landmarks.append(
            dict(
                label=ob["label"],
                view=idx,
                box=box,
                x=round(x + depth * math.cos(yaw) - left * math.sin(yaw), 2),
                y=round(y + depth * math.sin(yaw) + left * math.cos(yaw), 2),
                support=int(keep.sum()),
            )
        )
    (folder / "landmarks.json").write_text(json.dumps(landmarks, indent=2))
    return landmarks


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("folder", type=Path)
    parser.add_argument("--instruction", default=INSTRUCTION)
    args = parser.parse_args()
    print(extract(args.folder, args.instruction))
