"""Shared observation policies for Gazebo experiments. All coordinates come from sensors."""

import json
import math

import cv2
import numpy as np

from navigation_core.perception.vlm import image
from navigation_core.geometry.projection import project


from navigation_core.policies import STRATEGIES


def read(path):
    return json.loads(path.read_text())


def dump(path, obj):
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(obj, ensure_ascii=False, indent=2))
    tmp.replace(path)


def prediction(folder):
    normalized = folder / "recognition.json"
    if normalized.is_file():
        return read(normalized)["response"]
    for path in sorted(folder.glob("verify-*.json"), reverse=True):
        try:
            value = json.loads(read(path)["reply"])
            if isinstance(value, list) and len(value) == 1:
                value = value[0]
            if isinstance(value, dict) and "target" in value:
                return value
        except (ValueError, KeyError):
            continue
    return {}


def prior_state(record):
    return {key: record.get(key) for key in ("target", "reference", "relation", "evidence", "status")}


def bearings(folder, current, prior, record):
    now = current.get("origin", current["frames"][0]["pose"])
    nodes = []
    for mark in read(folder / "policy-landmarks.json"):
        nodes.append(dict(label=mark["label"], x=mark["x"], y=mark["y"], source=mark["source"]))
    if prior is not None:
        previous = read(prior / "views.json")
        for key in ("target", "reference"):
            point = project(prior, previous, record.get(key))
            if point:
                nodes.append(
                    dict(label=key, x=point["x"], y=point["y"], source="previous/view%d" % point["view"])
                )
    for node in nodes:
        dx, dy = node["x"] - now[0], node["y"] - now[1]
        azimuth = math.degrees(math.atan2(dy, dx) - now[3])
        node.update(
            bearing_from_view0=round((azimuth + 180) % 360 - 180, 1), range_m=round(math.hypot(dx, dy), 2)
        )
    edges = []
    for i, a in enumerate(nodes):
        for j, b in enumerate(nodes[:i]):
            dx, dy = a["x"] - b["x"], a["y"] - b["y"]
            edges.append(
                dict(
                    a=i,
                    b=j,
                    separation_m=round(math.hypot(dx, dy), 2),
                    bearing_b_to_a_deg=round(math.degrees(math.atan2(dy, dx)), 1),
                )
            )
    return dict(nodes=nodes, edges=edges)


def crop_observations(folder, views, prior, record):
    previous = read(prior / "views.json")
    result, metadata = [], []
    for role in ("target", "reference"):
        box = record.get(role)
        if not isinstance(box, dict):
            continue
        j = box.get("view")
        if type(j) is not int or not 0 <= j < len(previous["frames"]):
            continue
        heading = previous["frames"][j]["pose"][3]
        if "optical_to_world" in previous["frames"][j]:
            axis = np.array(previous["frames"][j]["optical_to_world"])[:, 2]
            closest = max(views["frames"], key=lambda f: float(axis @ np.array(f["optical_to_world"])[:, 2]))
        else:
            closest = min(
                views["frames"],
                key=lambda f: abs(
                    math.atan2(math.sin(f["pose"][3] - heading), math.cos(f["pose"][3] - heading))
                ),
            )
        rgb = cv2.imread(str(folder / (closest["id"] + ".jpg")))
        if rgb is None or not isinstance(box.get("box"), list) or len(box["box"]) != 4:
            continue
        h, w = rgb.shape[:2]
        try:
            a, b, c, d = np.rint(np.array(box["box"], dtype=float) * [w, h, w, h] / 1000).astype(int)
        except (ValueError, TypeError):
            continue
        dx, dy = max(12, int(0.22 * (c - a))), max(12, int(0.22 * (d - b)))
        a, b, c, d = max(0, a - dx), max(0, b - dy), min(w, c + dx), min(h, d + dy)
        if c - a < 4 or d - b < 4:
            continue
        crop = rgb[b:d, a:c]
        name = "detail-" + role + ".jpg"
        cv2.imwrite(str(folder / name), crop)
        metadata.append(dict(role=role, view=closest["id"], roi=[int(a), int(b), int(c), int(d)], file=name))
        result.extend(
            [
                dict(
                    type="text",
                    text="Current detail for proposed "
                    + role
                    + " in "
                    + closest["id"]
                    + ". Judge this with the full views; return coordinates only in full views.",
                ),
                image(crop),
            ]
        )
    return result, metadata


def context(arm, folder, views, prior):
    record = prediction(prior) if prior else {}
    prompt = (
        " Return status (confirmed, uncertain or withdrawn) and short evidence. "
        "Preserve the original request and use latest images to check the requested object."
    )
    meta = dict(arm=arm, previous=prior.name if prior else None)
    extra = []
    strategy = STRATEGIES[arm]
    if strategy["prior"] and prior:
        state = prior_state(record)
        prompt += (
            " Previous observation only (may now be wrong): " + json.dumps(state, ensure_ascii=False) + "."
        )
        meta["history"] = state
    if strategy["feedback"] == "next_prompt":
        prompt += " Return next_prompt, one specific visual check for a subsequent observation, without altering the requested target."
        if prior:
            update = record.get("next_prompt")
            if not isinstance(update, str) or not update.strip():
                raise ValueError("missing model-generated next_prompt")
            prompt += " Previous model's check for this observation: " + update
            meta["received_next_prompt"] = update
    if strategy["feedback"] == "predicted_landmark":
        prompt += " Return predicted_landmark, one concrete landmark cue expected in the next panorama."
        if prior:
            pred = record.get("predicted_landmark")
            if not isinstance(pred, str) or not pred.strip():
                raise ValueError("missing predicted landmark")
            prompt += (
                " Compare this prior prediction against current observations: "
                + pred
                + ". Return prediction_review and revise identification if needed."
            )
            meta["expected"] = pred
    if strategy["feedback"] == "crop":
        prompt += " Locate the requested object and any reference explicitly named in the request; use the full panorama for context."
        if prior:
            extra, meta["crops"] = crop_observations(folder, views, prior, record)
    if strategy["feedback"] == "bearings":
        graph = bearings(folder, views, prior, record)
        prompt += (
            " Prior egocentric landmark-direction graph (estimates only). Check retrieved relations against current images: "
            + json.dumps(graph)
        )
        meta["graph"] = graph
    dump(folder / "context.json", meta)
    return prompt, extra
