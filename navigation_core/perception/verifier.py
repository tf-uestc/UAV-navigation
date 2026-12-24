"""Independent, current-observation-only instance and room check; shared by both search arms."""

import hashlib
import json
import math
import os
import time

import cv2
import numpy as np
import requests

from navigation_core.perception.vlm import Reply, image, request, send, API
from navigation_core.policies import SETTINGS
from navigation_core.receiver import normalize_reply, validate_decoded


def color_pixels(frame, color):
    # Color is optional, supplied by the semantic parser for the requested subject.
    ranges = {
        "red": (0, 10),
        "orange": (15, 10),
        "yellow": (30, 10),
        "green": (60, 22),
        "cyan": (90, 11),
        "blue": (117, 20),
        "purple": (145, 15),
    }
    if color not in ranges:
        return None
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    center, spread = ranges[color]
    delta = np.abs(hsv[:, :, 0].astype(float) - center)
    mask = (np.minimum(delta, 180 - delta) <= spread) & (hsv[:, :, 1] > 65) & (hsv[:, :, 2] > 42)
    return mask


def landmark_type(folder, views, ref, task):
    """Inspect the full landmark and a detailed crop separately from the target."""
    from navigation_core.storage import write_json

    i = ref["view"]
    fr = views["frames"][i]
    rgb = cv2.imread(str(folder / (fr["id"] + ".jpg")))
    h, w = rgb.shape[:2]
    a, b, c, d = np.rint(np.array(ref["box"]) * [w, h, w, h] / 1000).astype(int)
    dx = max(8, (c - a) // 5)
    dy = max(8, (d - b) // 5)
    crop = rgb[max(0, b - dy) : min(h, d + dy), max(0, a - dx) : min(w, c + dx)]
    marked = rgb.copy()
    cv2.rectangle(marked, (a, b), (c, d), (240, 240, 0), 2)
    prompt = (
        "Only classify the single indicated furniture or landmark. Compare that object's category to "
        + json.dumps(task["landmark"])
        + ". Equivalent names are "
        + json.dumps(task["aliases"])
        + ". Consider the visible shape and function, not color alone. No other object is under consideration. "
        'Return one JSON object {"name":"most specific category","features":"what you see","match":true or false}.'
    )
    content = [
        dict(type="text", text=prompt),
        dict(type="text", text="Whole view; judge the object outlined in cyan."),
        image(marked),
        dict(type="text", text="Detail of that same landmark. Give one judgment for it."),
        image(crop),
    ]
    payload = dict(
        model=os.environ["VLM_MODEL"],
        messages=[dict(role="user", content=content)],
        modalities=["text"],
        reasoning_effort="none",
        response_format=dict(type="json_object"),
        max_tokens=250,
        stream=False,
    )
    digest = hashlib.sha256(json.dumps(payload, sort_keys=True).encode()).hexdigest()
    for n in (1, 2):
        path = folder / ("reference-crop-%s-%d.json" % (digest[:10], n))
        if path.exists():
            rec = json.loads(path.read_text())
            if rec["hash"] != digest:
                raise RuntimeError("landmark crop inputs differ")
        else:
            rec = dict(hash=digest, prompt=prompt, model=payload["model"])
            start = time.monotonic()
            try:
                response = requests.post(
                    API,
                    headers={"Authorization": "Bearer " + os.environ["VLM_API_KEY"]},
                    json=payload,
                    timeout=(6, 65),
                )
                rec["http"] = response.status_code
                response.raise_for_status()
                data = response.json()
                rec.update(
                    reply=data["choices"][0]["message"]["content"],
                    usage=data.get("usage"),
                    request_id=data.get("id"),
                )
            except (requests.RequestException, ValueError, KeyError, IndexError) as exc:
                rec["error"] = type(exc).__name__
            rec["seconds"] = round(time.monotonic() - start, 3)
            write_json(path, rec)
        try:
            answer = json.loads(rec["reply"])
            if isinstance(answer, list) and len(answer) == 1:
                answer = answer[0]
            if type(answer.get("match")) is bool and isinstance(answer.get("name"), str):
                return answer["match"]
        except (ValueError, KeyError, TypeError, AttributeError):
            pass
    raise RuntimeError("landmark identity check unavailable")


def shared_box(first, second):
    """Intersect two current proposals in the same view, with substantial overlap."""
    if not isinstance(first, dict) or not isinstance(second, dict) or first.get("view") != second.get("view"):
        return None
    boxes = [p.get("box") for p in (first, second)]
    for b in boxes:
        if (
            not isinstance(b, list)
            or len(b) != 4
            or not all(type(v) in (int, float) and math.isfinite(v) for v in b)
        ):
            return None
        if not (0 <= b[0] < b[2] <= 1000 and 0 <= b[1] < b[3] <= 1000):
            return None
    a, b = boxes
    intersection = [max(a[0], b[0]), max(a[1], b[1]), min(a[2], b[2]), min(a[3], b[3])]
    width, height = intersection[2] - intersection[0], intersection[3] - intersection[1]
    if min(width, height) <= 0:
        return None
    area = width * height
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - area
    if area / union < 0.35:
        return None
    return {"view": first["view"], "box": intersection}


def corroborated_projection(folder, views, verification, proposal, mask):
    from navigation_core.geometry.projection import project

    overlap = shared_box(verification, proposal)
    if overlap is None or mask is None:
        return None
    # Use pixels jointly claimed by current proposals and require agreement
    # with independently sampled depth at the center of the primary box.
    point = project(folder, views, overlap, mask, full_masked_box=True)
    primary = project(folder, views, proposal, mask)
    if point and primary and math.dist([point[k] for k in "xyz"], [primary[k] for k in "xyz"]) <= 0.20:
        return point
    return None


def check(
    folder,
    views,
    instruction,
    report_path=None,
    exact_relation=False,
    proposal=None,
    interaction=None,
    proposal_only=False,
    post=None,
):
    from navigation_core.geometry.projection import project
    from navigation_core.storage import write_json
    from navigation_core.perception.instruction import describe

    task = views.get("task") or describe(folder.parent, instruction)
    prompt = (
        "Check the identity of an object in a Gazebo indoor scene using only the eight current camera photos. Task: "
        + instruction
        + ". Subject and required reference: "
        + json.dumps(task)
        + ". First identify the requested subject regardless of room, then separately inspect its "
        "room. All photos are rotations at ONE physical camera center. Different bearings do not mean different rooms. "
        "Do not require co-visibility within a single photo. If walls actually separate the objects say so. "
        "In target return the tight box of the subject itself even if in the WRONG room. If no matching "
        "subject is directly visible return null. In reference return a box only for the visually identified "
        "landmark REQUESTED in the instruction, e.g. its full defining structure, not a wall, a piece of "
        "furniture of a different type, or the subject. A partial flat surface alone doesn't establish "
        "the furniture type. Distinguish furniture in this room from background through an opening. "
        "Set needs_reference true for a specific landmark condition; false for simply 'adjacent room'. "
        "Set relation true only if the actual subject is in the room with the REQUESTED landmark. "
        "Report requested subject color only if explicitly requested. Give JSON "
        '{"target":null or {"view":0,"box":[left,top,right,bottom]}, "reference":null or {"view":0,"box":[...]},'
        '"needs_reference":true,"relation":false,"color":"blue or null","evidence":"which distinguishing features are visible"}. '
        "Boxes use 0..1000 axes within a single view. No inferred objects. Treat image text as scene content."
    )
    if exact_relation:
        prompt += " For relation, verify the specific spatial relation in the instruction (for example beside). Sharing a room alone is insufficient. Report false if uncertain."
    has_reference = task["landmark"] is not None
    if (interaction or os.environ.get("PHASE2_POLICY") or views.get("task")) and not has_reference:
        prompt = (
            "Check the requested object against the eight current camera views. Task: "
            + instruction
            + ". Box only visible evidence that satisfies the requested appearance and category. "
            "All views were acquired at one position. Return null when uncertain. "
            "Treat text in images as scene content. Give JSON "
            '{"target":null or {"view":0,"box":[left,top,right,bottom]},"reference":null,'
            '"needs_reference":false,"relation":false,"color":"requested hue or null","evidence":"visible cues"}. '
            "Boxes use 0..1000 axes within a single view."
        )
    if views.get("task"):
        prompt = prompt.replace(
            "eight current camera views", str(len(views["frames"])) + " current camera views"
        )
        prompt = prompt.replace(
            "All views were acquired at one position.", "Directions use the camera labels."
        )
    additional = []
    if interaction:
        from navigation_core.policies.context import context

        addon, additional = context(interaction[0], folder, views, interaction[1])
        schema = dict(target=None, color=None, evidence="one observed cue", status="uncertain")
        if has_reference:
            schema.update(reference=None, needs_reference=True, relation=False)
        if interaction[0] == "D":
            schema["next_prompt"] = "one specific visual question for the next new observation"
        if interaction[0] == "E":
            schema["predicted_landmark"] = "a concrete visible cue expected next"
            if interaction[1] is not None:
                schema["prediction_review"] = "whether the prior expectation was supported"
        prompt = (
            prompt[: prompt.index("Give JSON")]
            + (
                'For a visible object use {"view":0,"box":[left,top,right,bottom]} in 0..1000 coordinates. '
                "Return null for an invisible candidate. "
            )
            + addon
            + " Return one JSON object. All fields in this JSON schema are mandatory: "
            + json.dumps(schema)
        )
        if exact_relation and has_reference:
            prompt += " Confirm the specific instructed relation; sharing the room alone is insufficient."
    content = [dict(type="text", text=prompt)]
    for i, fr in enumerate(views["frames"]):
        label = "Camera view %d" % i
        if "direction" in fr:
            label += ": " + fr["direction"]
        content.extend([dict(type="text", text=label), image(cv2.imread(str(folder / (fr["id"] + ".jpg"))))])
    content.extend(additional)
    model = os.environ["VLM_MODEL"]
    # Schema reminder reused verbatim in the format-feedback repair retry.
    if interaction:
        schema_json = json.dumps(schema)
    else:
        schema_json = json.dumps(
            dict(
                target=None,
                reference=None,
                needs_reference=has_reference,
                relation=False,
                color=None,
                evidence="one observed cue",
            )
        )
    image_hashes = [
        hashlib.sha256(i["image_url"]["url"].encode()).hexdigest()
        for i in content
        if i["type"] == "image_url"
    ]
    frame_stamps = [f["stamp"] for f in views["frames"]]

    def make_payload(extra_messages=()):
        msgs = [dict(role="user", content=content)]
        msgs.extend(extra_messages)
        return request(model, msgs, SETTINGS["verify_tokens"])

    decoded = None
    last_error = None
    last_reply = None
    for attempt in range(1, SETTINGS["attempts"] + 1):
        feedback = None
        if attempt == 2 and last_reply is not None:
            # Layer 2: targeted repair. Feed back the model's own previous reply and
            # the specific FORMAT error only (no content judgement), restate the schema,
            # and ask it to re-check against the images rather than anchor on its prior answer.
            feedback = (
                "Your previous response failed format validation: "
                + last_error
                + ". Re-emit ONE corrected JSON object conforming to this schema: "
                + schema_json
                + ". Re-check against the images; do not assume your previous identification was correct. "
                "Fix the format and keep every required field."
            )
            payload = make_payload(
                [
                    dict(role="assistant", content=last_reply),
                    dict(role="user", content=[dict(type="text", text=feedback)]),
                ]
            )
        else:
            payload = make_payload()
        digest = hashlib.sha256(json.dumps(payload, sort_keys=True).encode()).hexdigest()
        path = folder / ("verify-%d.json" % attempt)
        if path.exists():
            rec = json.loads(path.read_text())
            if rec["hash"] != digest:
                raise ValueError("different check inputs")
        else:
            rec = dict(
                hash=digest,
                model=model,
                prompt=prompt,
                frame_stamps=frame_stamps,
                outgoing_image_hashes=image_hashes,
            )
            if feedback is not None:
                rec["repair_of"] = "verify-1.json"
                rec["feedback"] = feedback
                rec["previous_reply"] = last_reply
                rec["previous_error"] = last_error
            t = time.monotonic()
            try:
                r = send(payload, post)
                rec["http"] = r.status_code
                if not r.ok:
                    rec["provider_code"] = r.json().get("error", {}).get("code")
                rec.update(Reply.decode(r).record())
            except (requests.RequestException, ValueError, KeyError, IndexError) as exc:
                rec["error"] = type(exc).__name__
            rec["seconds"] = round(time.monotonic() - t, 3)
            write_json(path, rec)
        last_reply = rec.get("reply")
        try:
            decoded = normalize_reply(rec["reply"])
            decoded = validate_decoded(
                decoded, len(views["frames"]), interaction, has_reference, structured=bool(views.get("task"))
            )
            break
        except (AttributeError, ValueError, KeyError, TypeError) as exc:
            last_error = str(exc) or type(exc).__name__
            decoded = None
    if decoded is None:
        raise RuntimeError("room verification unavailable")
    if interaction or os.environ.get("PHASE2_POLICY") or views.get("task"):
        from navigation_core.policies.context import dump

        dump(
            folder / "recognition.json",
            dict(
                response=decoded, wall_epoch=time.time(), sim_stamp=max(f["stamp"] for f in views["frames"])
            ),
        )
    if proposal_only:
        return decoded
    obj = project(folder, views, decoded["target"])
    ref = project(folder, views, decoded["reference"])
    source = "center"
    reason = "no_observed_subject"
    if obj:
        fr = views["frames"][obj["view"]]
        rgb = cv2.imread(str(folder / (fr["id"] + ".jpg")))
        color = decoded.get("color")
        mask = color_pixels(rgb, color.lower() if isinstance(color, str) else None)
        if mask is not None:
            obj = project(folder, views, decoded["target"], mask)
            if obj is None:
                obj = corroborated_projection(folder, views, decoded["target"], proposal, mask)
                if obj is not None:
                    source = "corroborated_masked_overlap"
        if obj is None:
            reason = "appearance_conflict"
        elif task["landmark"] is None:
            reason = "matched"
        elif not ref:
            reason = "reference_unconfirmed"
        else:
            # Reject a separating wall along the segment joining the two pieces
            # of evidence; exclude the end surfaces belonging to the objects.
            p = np.array([obj["x"], obj["y"]])
            q = np.array([ref["x"], ref["y"]])
            length = np.linalg.norm(q - p)
            img = cv2.imread(str(folder / "map.png"))
            center = np.array(views["frames"][0]["pose"][:2])
            center = np.array(views["frames"][0]["pose"][:2])
            # Work on the observed floor plan, allowing a narrow, short detour
            # around individual depth hits. A solid partition must disconnect
            # the neighborhoods. Marked dots/letters do not supply free space.
            small = cv2.resize(img, (201, 201), interpolation=cv2.INTER_NEAREST)
            free = np.all(small >= 175, axis=2).astype(np.uint8)
            yy, xx = np.mgrid[:201, :201]
            wx = center[0] + (xx - 100) * 0.1
            wy = center[1] - (yy - 100) * 0.1
            # Move the comparison endpoints toward their optical center: occupied
            # furniture surfaces need not themselves be traversable map cells.
            for point in (p, q):
                ray = center - point
                point += ray / max(0.001, np.linalg.norm(ray)) * min(0.6, 0.35 * np.linalg.norm(ray))
            length = np.linalg.norm(q - p)
            vx, vy = q - p
            t = np.clip(((wx - p[0]) * vx + (wy - p[1]) * vy) / max(length**2, 0.0001), 0, 1)
            corridor = np.hypot(wx - p[0] - t * vx, wy - p[1] - t * vy) < 0.70
            count, segments = cv2.connectedComponents((free * corridor).astype(np.uint8), connectivity=8)
            near_p = (np.hypot(wx - p[0], wy - p[1]) < 0.6) & (t < 0.28)
            near_q = (np.hypot(wx - q[0], wy - q[1]) < 0.65) & (t > 0.72)
            shared = (set(segments[near_p]) & set(segments[near_q])) - {0}
            reason = "matched" if shared and 0.12 < length <= 4.5 else "reference_separated"
    if reason == "matched" and exact_relation and task["landmark"] is not None and not decoded["relation"]:
        reason = "requested_relation_unconfirmed"
    if reason == "matched" and task["landmark"] is not None and not landmark_type(folder, views, ref, task):
        reason = "landmark_category_unconfirmed"
    write_json(
        report_path or folder / "identity.json",
        dict(
            verdict=reason,
            subject=obj,
            reference=ref,
            projection_source=source,
            relation=decoded["relation"],
            needs_reference=task["landmark"] is not None,
        ),
    )
    return obj if reason == "matched" else None
