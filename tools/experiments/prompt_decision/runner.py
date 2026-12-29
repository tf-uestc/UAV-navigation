"""Resumable, paired DashScope trials. No cloud instance control. Preview unless --execute."""
import argparse
import concurrent.futures
import datetime
import json
import os
from pathlib import Path
import random
import subprocess
import threading
import time

import requests

from navigation_core.perception.prompt_decision import VERSIONS, prompt, unpack, validate
from navigation_core.perception.vlm import API, Reply, request
from .common import MODEL, ARMS, digest, read, save, paths, folder, units
from .prepare import public_input

CAP = 23700000                       # 2.37 CNY after prior spend, in 1e-7 CNY
RESERVE = 65000                      # per in-flight request, above 5k input + 650 output
LIMIT = 945
BUDGET = {"pilot": 2300000, "tune": 6200000, "refine": 7100000, "test": CAP}
ROOT = Path(__file__).resolve().parents[3]
ALLOWED = "https://dashscope.aliyuncs.com/compatible-mode/v1/chat/completions"


def utc():
    return datetime.datetime.now(datetime.timezone.utc).isoformat()


def git(*args):
    return subprocess.check_output(["git", "-C", str(ROOT), *args], text=True).strip()


def signature():
    src = ["navigation_core/perception/prompt_decision.py", "navigation_core/perception/vlm.py",
           "tools/experiments/prompt_decision/common.py", "tools/experiments/prompt_decision/prepare.py",
           "tools/experiments/prompt_decision/runner.py"]
    return digest({p: digest((ROOT/p).read_bytes().replace(b"\r\n", b"\n")) for p in src})


def bill(root):
    files = list((root/"receipts").glob("*/*/*/*.json"))
    rows = [read(p) for p in files]
    pending = [r for r in rows if r["status"] != "done"]
    return dict(calls=len(rows), pending=len(pending), cost_units=sum(r["charge"] for r in rows),
                bytes=sum(r.get("sent_bytes", 0) for r in rows),
                valid=sum(r["status"] == "done" and not r.get("fault") for r in rows))


class Wallet:
    def __init__(self, root, cap):
        b = bill(root)
        self.n, self.spent, self.bytes = b["calls"], b["cost_units"], b["bytes"]
        if b["pending"]:
            raise RuntimeError("unresolved receipt, manual billing audit required")
        self.cap, self.mutex, self.halt = min(CAP, cap), threading.Lock(), False

    def reserve(self, path, rec):
        with self.mutex:
            if (self.halt or self.n >= LIMIT or self.spent+RESERVE > self.cap
                    or self.bytes+rec["sent_bytes"] > 340_000_000):
                raise RuntimeError("call, transfer or cost guard")
            if path.exists():
                raise RuntimeError("duplicate reservation")
            save(path, dict(rec, status="pending", charge=RESERVE))
            self.spent += RESERVE
            self.n += 1
            self.bytes += rec["sent_bytes"]

    def settle(self, path, item):
        with self.mutex:
            save(path, item)
            self.spent += item["charge"]-RESERVE
            if item["status"] != "done" or item["charge"] > RESERVE:
                self.halt = True
                raise RuntimeError("request stopped: "+item["status"])


class Transport:
    def __init__(self, auth):
        self.auth = auth
        self.lock = threading.Lock()
        self.local = threading.local()
        self.secret = None

    def send(self, data):
        if API != ALLOWED:
            raise RuntimeError("unexpected provider")
        if not hasattr(self.local, "session"):
            s = requests.Session()
            s.trust_env = False
            s.mount("https://", requests.adapters.HTTPAdapter(max_retries=0))
            self.local.session = s
        return self.local.session.post(ALLOWED, data=data,
              headers={"Authorization": "Bearer "+self.secret, "Content-Type": "application/json"},
              timeout=(8, 75), allow_redirects=False)

    def ready(self):
        with self.lock:
            if not self.secret:
                self.secret = self.auth()
                if not self.secret:
                    raise RuntimeError("no credential")


def run_one(root, phase, version, key, arm, inputs, wallet, client):
    ctx, photos = inputs
    ids = {s["id"] for s in ctx["candidates"]}
    fault = None
    for turn in (1, 2):
        text = prompt(ctx, arm, version, fault)
        content = [dict(type="text", text=text), *photos]
        payload = request(MODEL, [dict(role="user", content=content)], 650)
        fingerprint = digest(payload)
        path = root/"receipts"/phase/key/arm/(str(turn)+".json")
        if path.is_file():
            rec = read(path)
            if rec["input_sha256"] != fingerprint or rec["status"] != "done":
                raise RuntimeError("cached input mismatch or incomplete receipt")
        else:
            data = json.dumps(payload, ensure_ascii=False, separators=(",", ":")).encode()
            if len(data) > 1_000_000 or len(text) > 5200:
                raise ValueError("payload outside audited domain")
            rec = dict(phase=phase, version=version, state=key, arm=arm, attempt=turn, model=MODEL,
                       require_landmarks=False,
                       prompt=text, input_sha256=fingerprint, sent_bytes=len(data), utc=utc())
            client.ready()
            wallet.reserve(path, rec)
            started = time.monotonic()
            try:
                response = client.send(data)
                rec.update(seconds=round(time.monotonic()-started, 4), http=response.status_code)
                if response.status_code != 200:
                    rec.update(status="http_%d" % response.status_code, charge=RESERVE)
                else:
                    answer = Reply.decode(response)
                    if not isinstance(answer.content, str):
                        raise ValueError("missing text")
                    # No provider request ID, request headers, credentials or source images in these files.
                    rec.update(reply=answer.content, usage=answer.usage,
                               charge=units(answer.usage), status="done",
                               fault=validate(unpack(answer.content), ids, arm))
            except Exception as exc:
                rec.update(status=type(exc).__name__, charge=RESERVE)
            wallet.settle(path, rec)
        fault = validate(unpack(rec["reply"]), ids, arm, require_landmarks=rec.get("require_landmarks", True))
        if fault != rec["fault"]:
            raise RuntimeError("validator changed")
        if fault is None:
            break
    return turn, fault


def lock_file(root):
    lock = (root/"run.lock").open("a+b")
    if os.name == "nt":
        import msvcrt
        lock.seek(0)
        msvcrt.locking(lock.fileno(), msvcrt.LK_NBLCK, 1)
    else:
        import fcntl
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    return lock


def run(args, auth):
    root, phase = args.root, args.phase
    manifest = read(root/"protocol/manifest.json")
    if digest(manifest) != read(root/"audit/source.json")["manifest_sha256"] or manifest["model"] != MODEL:
        raise RuntimeError("input set changed")
    groups = manifest["groups"]
    labels = groups["main"]+groups["extra"] if phase == "test" else groups["tune" if phase == "refine" else phase]
    labels = list(labels)
    random.Random(5109).shuffle(labels)
    scope = [(k, ARMS[i % 3:]+ARMS[:i % 3]) for i, k in enumerate(labels)]
    if args.take is not None:
        scope = scope[:args.take]
    print(json.dumps(dict(phase=phase, version=args.version, states=len(scope), previous=bill(root),
                          execute=args.execute)), flush=True)
    if not args.execute:
        return
    if git("branch", "--show-current") != "feat/prompt-decision":
        raise RuntimeError("expected study branch")
    expected = {"pilot": "pilot", "tune": "v2", "refine": "v3"}
    if phase in expected and args.version != expected[phase]:
        raise ValueError("separate pilot and tuned versions")
    if phase != "pilot":
        prior = {"test": "refine", "refine": "tune", "tune": "pilot"}[phase]
        if not (root/"protocol"/(prior+"-complete.json")).is_file():
            raise RuntimeError("complete prior phase first")
    if phase == "test":
        plan = read(root/"protocol/freeze.json")
        if (plan["version"] != args.version or plan["manifest"] != digest(manifest)
                or plan["signature"] != signature()):
            raise RuntimeError("frozen experiment changed")
    with lock_file(root):
        config = dict(phase=phase, version=args.version, signature=signature(), inputs=digest(manifest),
                      calls=LIMIT, stage_cap=BUDGET[phase], provider=MODEL)
        save(root/"protocol"/(phase+"-config.json"), config, immutable=True)
        wallet = Wallet(root, BUDGET[phase])
        client = Transport(auth)
        index = paths(args.old)
        t = time.monotonic()
        with concurrent.futures.ThreadPoolExecutor(max_workers=args.workers) as pool:
            for i, (key, order) in enumerate(scope):
                inputs = public_input(folder(index, key))
                if digest(inputs) != manifest["inputs"][key]:
                    raise ValueError("input changed after split")
                futures = [pool.submit(run_one, root, phase, args.version, key, arm, inputs, wallet, client)
                           for arm in order]
                for job in futures:
                    job.result()
                status = dict(phase=phase, version=args.version, completed=i+1, planned=len(labels),
                              total_calls=wallet.n, spent_cny=wallet.spent/1e7, sent_mb=round(wallet.bytes/1e6, 3),
                              current_elapsed_s=round(time.monotonic()-t, 2), time=utc())
                save(root/"logs"/(phase+"-status.json"), status)
                if (i+1) % 10 == 0 or i+1 == len(scope):
                    print(json.dumps(status), flush=True)
        if len(scope) == len(labels):
            files = sorted((root/"receipts"/phase).glob("*/*/*.json"))
            save(root/"protocol"/(phase+"-complete.json"),
                 dict(config=config, states=len(labels), receipts=len(files),
                      evidence=digest([digest(read(f)) for f in files])), immutable=True)


def main(auth=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("old", type=Path)
    p.add_argument("root", type=Path)
    p.add_argument("--phase", choices=tuple(BUDGET), required=True)
    p.add_argument("--version", choices=VERSIONS, required=True)
    p.add_argument("--workers", type=int, choices=(1, 2, 3), default=2)
    p.add_argument("--take", type=int)
    p.add_argument("--execute", action="store_true")
    args = p.parse_args()
    if args.take is not None and args.take < 1:
        p.error("--take must be positive")
    run(args, auth or (lambda: os.environ.get("VLM_API_KEY")))


if __name__ == "__main__":
    main()
