"""Linux-only, cumulative cap for text + image simulations, in tenths of micro-yuan.

Use an absolute path to one pre-created ledger for every child of every trial.
An unacknowledged HTTP request retains the full reservation after a crash.
"""
import fcntl
import json
import os
import time
from pathlib import Path

CAP = 30_000_000
# At most 1M input tokens at 0.8 yuan/M and 2048 output at 2.7 yuan/M.
RESERVE = 8_100_000
MODEL = "qwen3.8-omni-flash"


def charge(usage):
    if not isinstance(usage, dict):
        return RESERVE
    p, c = (usage.get(k) for k in ("prompt_tokens", "completion_tokens"))
    if not (type(p) == type(c) == int and 0 < p <= 1_000_000 and 0 <= c <= 2048):
        return RESERVE
    return 8 * p + 27 * c  # ignore discounts, cached tokens and free quota


def update(path, tag, payload=None, usage=None):
    if not Path(path).is_absolute():
        raise ValueError("use one absolute budget path")
    if payload is not None:
        if (payload.get("model") != MODEL or payload.get("modalities") != ["text"]
                or not 0 < payload["max_tokens"] <= 2048 or payload.get("n", 1) != 1
                or payload.get("stream") or 'input_audio' in json.dumps(payload["messages"])):
            raise RuntimeError("Not covered by the simulation rate card")
    with open(path, "r+", encoding="ascii") as f:
        fcntl.flock(f, fcntl.LOCK_EX)
        paid = {}
        for line in f:
            item = json.loads(line)
            paid[item["tag"]] = item["charge"]
        if payload is not None:
            if tag in paid or sum(paid.values()) + RESERVE > CAP:
                raise RuntimeError("Cumulative simulation budget exhausted")
            amount = RESERVE
        else:
            if paid.get(tag) != RESERVE:
                raise RuntimeError("Missing cost reservation")
            amount = charge(usage)
        paid[tag] = amount
        f.seek(0, 2)
        f.write(json.dumps(dict(tag=tag, time=time.time(), charge=amount, total=sum(paid.values()),
                                event="reserve" if payload is not None else "settle")) + "\n")
        f.flush()
        os.fsync(f.fileno())
        return sum(paid.values()) / 10_000_000
