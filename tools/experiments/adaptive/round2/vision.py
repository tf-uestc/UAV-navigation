"""Paired retrospective visual test. Only 'run' can contact the configured provider."""
import argparse
import base64
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import random
import re
import sys
import time

import cv2
import numpy as np

SEED = 20261227
MODEL = "qwen3.8-omni-flash"
PROMPT = """Inspect the specified box in a simulated aerial image. The box is [left,top,right,bottom]
in 0 to 1000 normalized image coordinates. A second image, if present, is an enlarged crop
centered as closely as possible on this region in the same image. Use only visual evidence.
Does the box localize an instance of the requested object? Check identity, distinctive
appearance and localization. Objects elsewhere in the scene do not count. If resolution,
occlusion or ambiguity prevents identification, answer uncertain. Do not infer presence
from the question. Return only JSON with one key "answer", one of "yes", "no", "uncertain".
Requested object: {subject}
Box: {box}"""


def digest(obj):
    return sha256(json.dumps(obj, sort_keys=True).encode()).hexdigest()


def read(path):
    return json.loads(path.read_bytes())


def inputs(episodes):
    """Local archive selection. Return only image pointers and checksums to the device."""
    for ep in episodes:
        if ep.group != "A4" or ep.metrics["reason"] != "stop":
            continue
        folder = ep.observations()[-1]
        t = read(folder/"decision.json")["target"]
        v = read(folder/"views.json")
        frame = v["frames"][t["view"]]
        if frame["stamp"] != t["stamp"]:
            raise ValueError("mismatched timestamp")
        name = frame["id"] + ".jpg"
        yield dict(key=int(ep.key), folder=ep.slug, step=folder.name, file=name,
                   image=sha256((folder/name).read_bytes()).hexdigest(),
                   subject=digest(v["task"]["subject"]), box=t["box"])


def shifted(box):
    x, y, r, b = box
    w, h = r-x, b-y
    i, j = (1000-w if x+r <= 1000 else 0), (1000-h if y+b <= 1000 else 0)
    if i < r and i+w > x and j < b and j+h > y:
        raise ValueError("control overlaps target")
    return [i, j, i+w, j+h]


def schedule(items):
    rng = random.Random(SEED)
    for k in range(4):
        batch = sorted(items, key=lambda x: x["key"])
        rng.shuffle(batch)
        for i, item in enumerate(batch):
            for arm in ("FZ" if (i+k) % 2 == 0 else "ZF"):
                yield item, dict(key=item["key"], arm=arm, repeat=k+1,
                                 control=k == 3, box=shifted(item["box"]) if k == 3 else item["box"])


def crop(frame, box):
    x, y, r, b = [v*.512 for v in box]
    side = min(512, math.ceil(2*max(r-x, b-y)))
    i = min(512-side, max(0, round((x+r-side)/2)))
    j = min(512-side, max(0, round((y+b-side)/2)))
    return cv2.resize(frame[j:j+side, i:i+side], (512, 512), interpolation=cv2.INTER_LINEAR)


def stimulus(item, root):
    rel = "/".join(item[k] for k in ("folder", "step", "file"))
    if not re.fullmatch(r"CabinLake-A4-\d+/step-\d+/view[0-3]\.jpg", rel):
        raise ValueError("unexpected input path")
    path = root/rel
    blob = path.read_bytes()
    subject = read(path.parent/"views.json")["task"]["subject"]
    frame = cv2.imdecode(np.frombuffer(blob, np.uint8), cv2.IMREAD_COLOR)
    if (sha256(blob).hexdigest() != item["image"] or digest(subject) != item["subject"]
            or frame.shape != (512, 512, 3)):
        raise ValueError("stale visual stimulus")
    x, y, r, b = item["box"]
    if not (0 <= x < r <= 1000 and 0 <= y < b <= 1000):
        raise ValueError("invalid box")
    return subject, blob, frame


def payload(source, row):
    from navigation_core.perception import vlm
    subject, blob, frame = source
    query = PROMPT.format(subject=subject, box=row["box"])
    data = "data:image/jpeg;base64," + base64.b64encode(blob).decode()
    content = [dict(type="text", text=query), dict(type="image_url", image_url=dict(url=data))]
    if row["arm"] == "Z":
        content.append(vlm.image(crop(frame, row["box"])))
    return vlm.request(MODEL, [dict(role="user", content=content)], 96)


def parse(text):
    try:
        obj = json.loads(text)
        if (isinstance(obj, dict) and set(obj) == {"answer"}
                and obj["answer"] in ("yes", "no", "uncertain")):
            return obj["answer"]
    except (ValueError, TypeError):
        pass
    return "invalid"


def budget():
    import requests
    import spending_guard as guard
    meter = Path(os.environ["PHASE2_CALL_LEDGER"])
    ledger = Path(os.environ["UAV_SIM_BUDGET_FILE"])
    if (not getattr(requests.Session, "uav_trial_meter", False) or not ledger.is_absolute()
            or guard.MODEL != MODEL or guard.CAP != 30000000 or os.environ["VLM_MODEL"] != MODEL
            or not os.environ["VLM_API_KEY"] or int(os.environ["PHASE2_CALL_LIMIT"]) != 112):
        raise RuntimeError("meter unavailable")
    events = [json.loads(x) for x in ledger.read_bytes().splitlines()]
    paid = {e["tag"]: e["charge"] for e in events}
    spent = sum(paid.values())
    if (guard.RESERVE in paid.values() or spent != events[-1]["total"]
            or spent > 9288266 or spent + guard.RESERVE > guard.CAP):
        raise RuntimeError("unsettled or exceeded")
    return meter, spent


def run(plan, dest, sources, planned):
    from navigation_core.perception import vlm
    meter, initial = budget()
    if (meter.stat().st_size or initial != 6288266 or dest.exists()
            or vlm.API != "https://dashscope.aliyuncs.com/compatible-mode/v1/chat/completions"):
        raise RuntimeError("must begin from sealed ledger and empty run")
    with dest.open("x", encoding="ascii") as out:
        for index, (item, row) in enumerate(schedule(plan["items"])):
            if (dest.parent/"pause").exists() or (dest.parent.parent/"pause").exists():
                raise RuntimeError("paused")
            _, before = budget()
            body = payload(sources[item["key"]], row)
            if digest(body) != planned[index]:
                raise RuntimeError("request drift")
            start = time.monotonic()
            reply = vlm.Reply.decode(vlm.send(body))
            seconds = time.monotonic()-start
            _, after = budget()
            a, b = [json.loads(x) for x in meter.read_bytes().splitlines()[-2:]]
            if (a["ordinal"] != index+1 or a["tag"] != b["tag"] or b["http"] != 200
                    or b["usage"] != reply.usage or a["input_sha256"] != planned[index]):
                raise RuntimeError("wrong receipt")
            result = dict(row, ordinal=index+1, input_sha256=planned[index],
                          answer=parse(reply.content), output_sha256=digest(reply.content),
                          elapsed=seconds, prompt=reply.usage["prompt_tokens"],
                          completion=reply.usage["completion_tokens"], units=after-before, total=after)
            out.write(json.dumps(result)+"\n")
            out.flush()
            os.fsync(out.fileno())
    print("finished", index+1, after-initial, sha256(dest.read_bytes()).hexdigest())


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("mode", choices=["prepare", "probe", "run"])
    p.add_argument("plan", type=Path)
    p.add_argument("--root", type=Path)
    p.add_argument("--out", type=Path)
    p.add_argument("--seal")
    p.add_argument("--requests")
    args = p.parse_args()
    cv2.setNumThreads(1)
    if args.mode == "prepare":
        from benchmarks.replay.dataset import catalog
        items = sorted(inputs(catalog(Path(".."), Path("outside/UAV-ON-data"))), key=lambda x: x["key"])
        args.plan.parent.mkdir(exist_ok=True, parents=True)
        with args.plan.open("x", encoding="ascii") as f:
            json.dump(dict(items=items, schedule=digest(list(schedule(items)))), f, sort_keys=True)
        print(len(items), sha256(args.plan.read_bytes()).hexdigest())
        return
    if args.seal != sha256(args.plan.read_bytes()).hexdigest():
        raise ValueError("plan seal")
    plan = read(args.plan)
    jobs = list(schedule(plan["items"]))
    sources = {item["key"]: stimulus(item, args.root) for item in plan["items"]}
    if len(jobs) != 112 or len(sources) != 14 or digest(jobs) != plan["schedule"]:
        raise ValueError("schedule")
    planned = [digest(payload(sources[item["key"]], row)) for item, row in jobs]
    print("prepared", len(jobs), len(set(planned)), digest(planned), flush=True)
    if args.mode == "run":
        if args.requests != digest(planned):
            raise ValueError("request seal")
        try:
            run(plan, args.out, sources, planned)
        except Exception as exc:
            sys.exit("stopped: "+type(exc).__name__)


if __name__ == "__main__":
    main()
