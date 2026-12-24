"""Dependency-free receiver helpers for the phase-two identity verifier.

Three-layer reception:
  layer 1  normalize_reply   - deterministic local salvage (no API cost)
  layer 3  validate_decoded  - strict, shape-level validation with specific errors

The format-feedback repair retry (layer 2) lives in room_reference.check(); it
feeds the validator's error string back to the model. Keeping these two helpers
free of cv2/numpy/requests lets the offline test suite exercise them directly.
"""

import json
import math
import os


def normalize_reply(raw):
    """Layer 1: deterministic local salvage of a model reply into a python object.

    Strips markdown fences and stray prose, then parses JSON. A single-element
    array wrapping one object is unwrapped. Ambiguous shapes (multi-element
    arrays, missing fields) are NOT guessed here; they are left for the strict
    validator to reject and for the feedback repair retry to fix.
    """
    if not isinstance(raw, str):
        raise ValueError("reply is not a string")
    text = raw.strip()
    if text.startswith("```"):
        nl = text.find("\n")
        if nl != -1:
            text = text[nl + 1 :]
        if text.rstrip().endswith("```"):
            text = text.rstrip()[:-3]
        text = text.strip()
    obj_start, obj_end = text.find("{"), text.rfind("}")
    arr_start, arr_end = text.find("["), text.rfind("]")
    if obj_start != -1 and obj_end > obj_start and (arr_start == -1 or obj_start < arr_start):
        text = text[obj_start : obj_end + 1]
    elif arr_start != -1 and arr_end > arr_start:
        text = text[arr_start : arr_end + 1]
    value = json.loads(text)
    if isinstance(value, list) and len(value) == 1:
        value = value[0]
    return value


def validate_decoded(decoded, n_views, interaction, has_reference, structured=False):
    """Layer 3: strict, shape-level validation. Raises ValueError with a specific
    format error (never a content judgement) so the repair retry can feed it back.
    Per-policy acceptance rules are unchanged from the original receiver.
    """
    if not isinstance(decoded, dict):
        if isinstance(decoded, list):
            raise ValueError("root must be a single JSON object, got array of length %d" % len(decoded))
        raise ValueError("root must be a single JSON object, got %s" % type(decoded).__name__)
    if (structured or os.environ.get("PHASE2_POLICY")) and not has_reference:
        decoded.update(reference=None, needs_reference=False, relation=False)
    if "target" not in decoded:
        raise ValueError("missing required key: target")
    if "reference" not in decoded:
        raise ValueError("missing required key: reference")
    if type(decoded.get("needs_reference")) is not bool or type(decoded.get("relation")) is not bool:
        raise ValueError("needs_reference and relation must be booleans")
    if interaction:
        for role in ("target", "reference"):
            item = decoded.get(role)
            if item is None:
                continue
            if not isinstance(item, dict):
                raise ValueError(
                    "%s must be an object {view,box} or null, got %s" % (role, type(item).__name__)
                )
            box = item.get("box", item.get("bbox_2d"))
            if not (
                isinstance(box, list)
                and len(box) == 4
                and all(type(n) in (float, int) and math.isfinite(n) for n in box)
                and 0 <= box[0] < box[2] <= 1000
                and 0 <= box[1] < box[3] <= 1000
            ):
                raise ValueError(
                    "%s.box must be [left,top,right,bottom] with 0<=left<right<=1000 and 0<=top<bottom<=1000"
                    % role
                )
            if not (type(item.get("view")) is int and 0 <= item["view"] < n_views):
                raise ValueError("%s.view must be an integer in [0,%d)" % (role, n_views))
            decoded[role] = {"view": item["view"], "box": box}
        fields = ["status", "evidence"]
        if interaction[0] == "D":
            fields.append("next_prompt")
        if interaction[0] == "E":
            fields.append("predicted_landmark")
            if interaction[1] is not None:
                fields.append("prediction_review")
        for k in fields:
            if not isinstance(decoded.get(k), str) or not decoded[k].strip():
                raise ValueError("%s must be a non-empty string" % k)
    return decoded
