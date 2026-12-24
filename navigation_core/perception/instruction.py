"""Parse the instruction once. Landmark verification receives only the landmark category."""

import hashlib
import json
import os
import time
import unicodedata

import requests
from navigation_core.perception.vlm import API
from navigation_core.storage import write_json


def noun(s):
    return " ".join(unicodedata.normalize("NFKC", s).lower().replace("_", " ").replace("-", " ").split())


def describe(directory, instruction):
    model = os.environ["VLM_MODEL"]
    key = hashlib.sha256((model + "\n" + instruction).encode()).hexdigest()[:16]
    path = directory / ("task-" + key + ".json")
    if path.exists():
        return json.loads(path.read_text())["parsed"]
    shared = os.environ.get("PHASE2_SHARED_TASK_DIR")
    if shared:
        from pathlib import Path

        source = Path(shared) / path.name
        rec = json.loads(source.read_text())
        write_json(path, dict(rec, shared_from=source.name))
        return rec["parsed"]
    prompt = (
        "Extract the requested subject and qualifying landmark from a navigation instruction. "
        "Use plain English object-category nouns; preserve required appearance in the subject description. "
        "Do not invent landmarks. "
        + (
            "Use null when the instruction specifies no landmark object. "
            if os.environ.get("PHASE2_POLICY")
            else "'Adjacent room' alone names no object category and takes null. "
        )
        + "For a specified landmark include up to six unambiguous synonymous category names. "
        'Return one JSON object {"subject":"description","landmark":null or "category","aliases":["synonym"]}. '
        "Instruction: " + instruction
    )
    for attempt in (1, 2):
        receipt = directory / ("parse-%s-%d.json" % (key, attempt))
        start = time.monotonic()
        rec = dict(model=model, prompt=prompt)
        try:
            response = requests.post(
                API,
                headers={"Authorization": "Bearer " + os.environ["VLM_API_KEY"]},
                json=dict(
                    model=model,
                    messages=[dict(role="user", content=prompt)],
                    modalities=["text"],
                    reasoning_effort="none",
                    response_format=dict(type="json_object"),
                    max_tokens=200,
                    stream=False,
                ),
                timeout=(6, 65),
            )
            rec["http"] = response.status_code
            response.raise_for_status()
            body = response.json()
            rec.update(
                reply=body["choices"][0]["message"]["content"],
                usage=body.get("usage"),
                request_id=body.get("id"),
            )
            val = json.loads(rec["reply"])
            if isinstance(val, list) and len(val) == 1:
                val = val[0]
            if (
                not isinstance(val["subject"], str)
                or not val["subject"].strip()
                or (val["landmark"] is not None and not isinstance(val["landmark"], str))
                or not isinstance(val["aliases"], list)
            ):
                raise ValueError("invalid task parse")
            val["aliases"] = [noun(x) for x in val["aliases"] if isinstance(x, str) and x.strip()]
            if val["landmark"]:
                val["aliases"].append(noun(val["landmark"]))
            rec["parsed"] = val
        except (requests.RequestException, ValueError, TypeError, IndexError, KeyError) as e:
            rec["failure"] = type(e).__name__
        rec["seconds"] = round(time.monotonic() - start, 3)
        write_json(receipt, rec)
        if "parsed" in rec:
            write_json(path, rec)
            return rec["parsed"]
    raise RuntimeError("task interpretation unavailable")


if __name__ == "__main__":
    import argparse
    from pathlib import Path

    p = argparse.ArgumentParser()
    p.add_argument("out", type=Path)
    p.add_argument("instruction")
    args = p.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    print(json.dumps(describe(args.out, args.instruction)))
