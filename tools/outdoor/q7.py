"""Q7 model sensitivity. One authentic Q1 input per station, no navigation or scoring."""
import argparse
from collections import Counter
from contextlib import closing
import json
import math
from pathlib import Path
import re
import time
from uuid import uuid4

import cv2
import requests

from . import grounding as base
from . import relook as archive


MODEL = "qwen3-vl-plus"
ENDPOINT = "https://dashscope.aliyuncs.com/compatible-mode/v1/chat/completions"
UNIT = 10_000_000
CAP = 7_500_000
HOLD = 350_000
Q1_D = "a6f7522eed43791d43342437124fffdff985d273436192b6579bae0a8f9ca545"
VERSION = "q7-vl-sensitivity-1"
SOURCE_SHA = archive._sha(Path(__file__).read_bytes())
MODEL_PATTERN = re.compile(r"qwen3-vl-plus(?:-[0-9]{4}-[0-9]{2}-[0-9]{2})?")


def _bytes(payload):
    # Match benchmarks.uav_on.wallet.envelope byte for byte, including spaces.
    return json.dumps(payload, sort_keys=True, allow_nan=False).encode()


def _read(path):
    return json.loads(path.read_bytes())


def _write_exact(path, raw, verify=False):
    if path.exists() or verify:
        if path.read_bytes() != raw:
            raise ValueError("request bytes changed")
    else:
        path.parent.mkdir(parents=True, exist_ok=True)
        temp = path.with_suffix(".tmp")
        temp.write_bytes(raw)
        temp.replace(path)


def _payload(original):
    """Make the only approved model-specific protocol substitutions."""
    if (base.API != ENDPOINT or set(original) != {"model", "messages", "modalities", "reasoning_effort",
                                                "response_format", "max_tokens", "stream"}
            or original["modalities"] != ["text"] or original["reasoning_effort"] != "none"
            or original["response_format"] != {"type": "json_object"} or original["max_tokens"] != 180
            or original["stream"] is not False or original["model"] != base.MODEL):
        raise ValueError("original Q1 request protocol has changed")
    out = dict(original)
    del out["modalities"], out["reasoning_effort"]
    out.update(model=MODEL, enable_thinking=False)
    return out


def charge(usage):
    """Integer units of 1e-7 CNY. Include cached input at full price."""
    n, m, total = (usage[k] for k in ("prompt_tokens", "completion_tokens", "total_tokens"))
    cached = (usage.get("prompt_tokens_details") or {}).get("cached_tokens", 0)
    reasoning = (usage.get("completion_tokens_details") or {}).get("reasoning_tokens", 0)
    if (any(type(t) is not int for t in (n, m, total, cached, reasoning))
            or not 0 < n <= 32768 or not 0 <= m <= 180 or total != n+m
            or not 0 <= cached <= n or reasoning != 0):
        raise ValueError("unexpected usage or reasoning")
    return 10*n+100*m


def _case(folder, wallet):
    img = (folder/"image.png").read_bytes()
    meta = (folder/"sensor.json").read_bytes()
    original = (folder/"scale2.json").read_bytes()
    query = json.loads(meta)["query"]
    receipt = json.loads(original)
    pixels = cv2.resize(archive._pixels(img), (1024, 1024), interpolation=cv2.INTER_CUBIC)
    q1 = base.payload_for(pixels, query)
    prior = base.envelope(base.API, q1)
    archive._validate(wallet, receipt, prior, query)
    raw = _bytes(_payload(q1))
    row = dict(id=folder.name, sensor_sha=archive._sha(meta), image_sha=archive._sha(img),
               q1_sha=archive._sha(original), q1_digest=prior, q1_ledger_id=receipt["ledger_id"],
               message_sha=archive._sha(_bytes(q1["messages"])), digest=archive._sha(raw),
               reference_prompt_tokens=receipt["usage"]["prompt_tokens"])
    return row, query, raw


def prepare(root, wallet, q1_sha):
    if root.name != "sensor" or q1_sha != Q1_D:
        raise ValueError("original D sensor directory and pinned Q1 list required")
    rows = []
    for path in sorted(root.glob("*/sensor.json")):
        if not re.fullmatch(r"[0-9a-f]{16}", path.parent.name):
            raise ValueError("invalid sensor key")
        rows.append(_case(path.parent, wallet)[0])
    stream = "".join(r["q1_sha"]+"  sensor/"+r["id"]+"/scale2.json\n" for r in rows)
    if not rows or archive._sha(stream.encode()) != q1_sha:
        raise ValueError("Q1 full roster or receipt bytes changed")
    unique = {r["digest"]: r for r in rows}
    estimated = sum(10*r["reference_prompt_tokens"]+100*20 for r in unique.values())
    return dict(version=VERSION, operator_sha=SOURCE_SHA, endpoint=ENDPOINT, q1_list_sha=q1_sha,
                source_model=base.MODEL, model=MODEL, prompt_sha=archive._sha(base.PROMPT.encode()),
                opencv=cv2.__version__, replaced={"model": MODEL}, added={"enable_thinking": False},
                removed={"reasoning_effort": "none", "modalities": ["text"]},
                reservation=HOLD, cap=CAP, shared_cap=base.OUTDOOR_CAP, deadline=base.STOP,
                per_token_units=dict(input=10, output=100, cache_discount=0), rows=rows,
                unique=len(unique), estimated_units_using_q1_prompt_count=estimated)


class Ledger:
    """The original shared spend table is the only place to reserve or settle money."""

    def __init__(self, q1_sha):
        if q1_sha != Q1_D or not base.LOG.is_file():
            raise ValueError("missing original wallet or incorrect D Q1 digest")
        self.wallet = base.StudyWallet(base.LOG)

    @property
    def prefix(self):
        return "Q7-"+Q1_D+"-"

    def lookup(self, digest):
        with closing(self.wallet.connect()) as db:
            rows = db.execute("SELECT id,job,status,units,request_id,prompt,completion,cached,began,ended,n "
                              "FROM spend WHERE digest=?", (digest,)).fetchall()
            if rows and db.execute("SELECT count(*) FROM spend WHERE job=?", (rows[0][1],)).fetchone()[0] != 1:
                raise ValueError("duplicate Q7 job")
        if not rows:
            return None
        if len(rows) != 1 or rows[0][-1] != 1 or not re.fullmatch(self.prefix+r"[0-9a-f]{16}", rows[0][1]):
            raise ValueError("unexpected or duplicate Q7 ledger entry")
        return dict(zip(("id", "job", "status", "units", "request_id", "prompt", "completion",
                         "cached", "began", "ended", "n"), rows[0]))

    def total(self):
        with closing(self.wallet.connect()) as db:
            used = db.execute("SELECT coalesce(sum(units),0) FROM spend WHERE job LIKE 'Q7-%'").fetchone()[0]
        if not 0 <= used <= CAP:
            raise ValueError("Q7 group budget exceeded")
        return used

    def reserve(self, station, digest):
        if not re.fullmatch("[0-9a-f]{16}", station) or not re.fullmatch("[0-9a-f]{64}", digest):
            raise ValueError("invalid Q7 reservation identity")
        with closing(self.wallet.connect()) as db, db:
            db.execute("BEGIN IMMEDIATE")
            if db.execute("SELECT 1 FROM spend WHERE digest=? OR job=?", (digest, self.prefix+station)).fetchone():
                raise RuntimeError("request already reserved, no retry")
            if db.execute("SELECT 1 FROM spend WHERE status='reserved'").fetchone():
                raise RuntimeError("other shared reservations pending, finish previous stage first")
            total, group = db.execute(
                "SELECT coalesce(sum(units),0),coalesce(sum(CASE WHEN job LIKE 'Q7-%' THEN units ELSE 0 END),0) "
                "FROM spend").fetchone()
            now = time.time()
            if total+HOLD > base.OUTDOOR_CAP or group+HOLD > CAP or now+100 >= base.STOP:
                return None
            return db.execute("INSERT INTO spend (job,attempt,n,digest,began,units,status) "
                              "VALUES(?,?,1,?,?,?,'reserved')",
                              (self.prefix+station, str(uuid4()), digest, now, HOLD)).lastrowid

    def settle(self, pending, digest, result):
        """Commit once. Transport and model protocol failures retain the entire hold."""
        if pending["status"] != "reserved" or pending["units"] != HOLD or not pending["job"].startswith(self.prefix):
            raise ValueError("cannot settle a foreign or completed reservation")
        status, amount, request, n, m, cached = _terms(result)
        with closing(self.wallet.connect()) as db, db:
            db.execute("BEGIN IMMEDIATE")
            count = db.execute("UPDATE spend SET status=?,units=?,request_id=?,prompt=?,completion=?,"
                               "cached=?,ended=? WHERE id=? AND job=? AND digest=? "
                               "AND status='reserved' AND units=?",
                               (status, amount, request, n, m, cached, time.time(), pending["id"],
                                pending["job"], digest, HOLD)).rowcount
            if count != 1:
                raise ValueError("Q7 settlement conflict")

    def validate(self, digest, result):
        bill = self.lookup(digest)
        if (not bill or bill["id"] != result["ledger_id"] or
                bill["ended"] is None or not 0 < bill["began"] <= bill["ended"] < math.inf or
                tuple(bill[k] for k in ("status", "units", "request_id", "prompt", "completion", "cached"))
                != _terms(result)):
            raise ValueError("Q7 receipt and ledger disagree")
        return bill


def _answer(body):
    if not isinstance(body["model"], str) or not MODEL_PATTERN.fullmatch(body["model"]):
        raise ValueError("unexpected returned model")
    if (not isinstance(body["id"], str) or not body["id"] or len(body["choices"]) != 1
            or not isinstance(body["choices"][0]["message"]["content"], str)):
        raise ValueError("invalid provider response")
    if body["choices"][0]["message"].get("reasoning_content"):
        raise ValueError("thinking mode not allowed")
    charge(body["usage"])
    return body["choices"][0]["message"]["content"]


def _terms(result):
    if result["state"] != "response":
        if result["state"] not in ("transport", "http_error", "invalid_response", "interrupted"):
            raise ValueError("unknown Q7 state")
        return ("unknown", HOLD, None, None, None, None)
    raw = result["body"].encode("utf-8")
    if result["http"] != 200 or archive._sha(raw) != result["body_sha"]:
        raise ValueError("changed raw return bytes")
    body = json.loads(raw)
    _answer(body)
    u = body["usage"]
    cache = (u.get("prompt_tokens_details") or {}).get("cached_tokens", 0)
    return ("billed", charge(u), body["id"], u["prompt_tokens"], u["completion_tokens"], cache)


def _transport(raw, token):
    """No redirects or retries. Never capture headers, request objects, or exception messages."""
    began = time.time_ns()
    try:
        with requests.Session() as session:
            session.trust_env = False
            response = session.post(ENDPOINT, headers={"Authorization": "Bearer "+token,
                                                        "Content-Type": "application/json"},
                                    data=raw, timeout=(8, 65), allow_redirects=False)
            data = response.content
            status = response.status_code
    except Exception:
        return dict(state="transport", started_ns=began, ended_ns=time.time_ns(), http=None)
    info = dict(started_ns=began, ended_ns=time.time_ns(), http=status, body_sha=archive._sha(data))
    # Error text can echo request headers or supplied secrets. Diagnostics are
    # a fixed vocabulary, never arbitrary provider content.
    if token.encode() in data:
        return dict(info, state="invalid_response", diagnostics=["sensitive_echo"])
    if status != 200:
        terms = ("enable_thinking", "reasoning_effort", "modalities", "max_tokens", "response_format",
                 "model", "unsupported", "invalid_parameter", "not_support", "unauthorized", "quota")
        return dict(info, state="http_error", diagnostics=[s for s in terms if s.encode() in data.lower()])
    try:
        text = data.decode("utf-8")
        body = json.loads(text)
        _answer(body)
    except (ValueError, TypeError, AttributeError, IndexError, KeyError):
        return dict(info, state="invalid_response", diagnostics=["response_contract"])
    return dict(info, state="response", body=text)


def _no_funds(ledger, digest, stamp):
    """Check an unrequested slot against the ledger as it stood at the stop."""
    if ledger.lookup(digest) is not None or not 0 < stamp <= time.time():
        raise ValueError("unsubstantiated unbilled slot")
    with closing(ledger.wallet.connect()) as db:
        rows = db.execute("SELECT job LIKE 'Q7-%',units,ended FROM spend WHERE began<=?", (stamp,)).fetchall()
    group = complete = 0
    for q7, units, ended in rows:
        reserve = HOLD if q7 else base.RESERVE
        used = units if ended is not None and ended <= stamp else reserve
        complete += used
        if q7:
            group += used
    if group+HOLD <= CAP and complete+HOLD <= base.OUTDOOR_CAP and stamp+100 < base.STOP:
        raise ValueError("unverified budget stop")
    return dict(at=stamp, group_units=group, global_units=complete)


def _result(ledger, work, row, raw, verify):
    """Write accepted bytes before settlement. Re-entry never sends an existing digest twice."""
    digest = row["digest"]
    source = work/"responses"/(digest+".json")
    cache = base.CACHE.parent/"q7-receipts"/(digest+".json")
    pending = ledger.lookup(digest)
    stop = work/"stopped"/(digest+".json")
    if stop.exists():
        record = _read(stop)
        if source.exists() or cache.exists() or _no_funds(ledger, digest, record["at"]) != record:
            raise ValueError("conflicting unbilled result")
        return None, None
    if pending is None:
        if verify or source.exists() or cache.exists():
            raise ValueError("Q7 response is absent from the shared wallet")
        try:
            token = base.get(base.SOCKET)
        except Exception:
            raise RuntimeError("Q7 session unavailable before any new reservation") from None
        try:
            index = ledger.reserve(row["id"], digest)
            if index is None:
                archive._put(stop, _no_funds(ledger, digest, time.time()))
                return None, None
            result = dict(_transport(raw, token), ledger_id=index, digest=digest)
        finally:
            del token
        pending = ledger.lookup(digest)
    elif source.exists() or cache.exists():
        result = _read(source if source.exists() else cache)
    elif pending["status"] == "reserved" and not verify and pending["job"].startswith(ledger.prefix):
        # A process died between reservation and durable response. Billing
        # outcome is unknown and the complete 350000-unit hold stays in place.
        result = dict(state="interrupted", started_ns=None, ended_ns=None, http=None,
                      ledger_id=pending["id"], digest=digest)
    else:
        raise ValueError("missing original receipt for a settled request")
    if result["digest"] != digest or pending["id"] != result["ledger_id"]:
        raise ValueError("wrong Q7 cache entry")
    _terms(result)
    archive._put(source, result, verify)
    archive._put(cache, result, verify)
    if pending["status"] == "reserved" and not verify:
        ledger.settle(pending, digest, result)
    bill = ledger.validate(digest, result)
    if result["state"] != "interrupted":
        if not (bill["began"]-.001 <= result["started_ns"]/1e9 <= result["ended_ns"]/1e9
                <= bill["ended"]+.001):
            raise ValueError("response timestamps are outside reservation")
    return result, bill


def station(root, work, row, pin, ledger, verify):
    folder = root/row["id"]
    actual, query, raw = _case(folder, ledger.wallet)
    if actual != row:
        raise ValueError("source pixels or Q1 changed")
    _write_exact(work/"requests"/(row["digest"]+".json"), raw, verify)
    result, bill = _result(ledger, work, row, raw, verify)
    state = result["state"] if result else "budget_incomplete"
    text = body = reply = None
    if state == "response":
        body = json.loads(result["body"])
        text = _answer(body)
        box, status = base.parse(text)
        reply = body["id"]
    else:
        box, status = None, state
    start, end = (result["started_ns"], result["ended_ns"]) if result else (None, None)
    current = bool(bill and bill["job"] == ledger.prefix+row["id"])
    charged = bill["units"] if bill and bill["status"] == "billed" else 0
    held = bill["units"] if bill and bill["status"] == "unknown" else 0
    record = dict(kind=VERSION, manifest_sha=pin, id=row["id"], model=MODEL,
                  returned_model=body["model"] if body else None, endpoint=ENDPOINT,
                  q1_sha=row["q1_sha"], q1_digest=row["q1_digest"], image_sha=row["image_sha"],
                  message_sha=row["message_sha"], prompt_sha256=archive._sha(base.PROMPT.encode()),
                  digest=row["digest"], input_size=[1024, 1024], query=query,
                  box=box, status=status, reply=text, request_id=reply,
                  reply_sha=archive._sha(_bytes(result)) if result else None,
                  http=result.get("http") if result else None, state=state,
                  diagnostics=result.get("diagnostics", []) if result else [],
                  usage=body["usage"] if body else None, started_ns=start, ended_ns=end,
                  elapsed_s=(end-start)/1e9 if start is not None else 0.,
                  ledger_id=bill["id"] if bill else None, reuse=bool(bill and not current),
                  cost_cny=(charged+held)/UNIT, billed_units=charged if current else 0,
                  pending_units=held if current else 0)
    archive._put(folder/"q7.json", record, verify)
    return record


def _summary(items, pin, halted):
    return dict(manifest_sha=pin, N=len(items), stream_sha=archive._sha(_bytes(items)),
                statuses=dict(Counter(i["status"] for i in items)),
                versions=dict(Counter(i["returned_model"] for i in items if i["returned_model"])),
                unique_bills=len({i["ledger_id"] for i in items if i["ledger_id"] is not None}),
                reused=sum(i["reuse"] for i in items), billed_units=sum(i["billed_units"] for i in items),
                pending_units=sum(i["pending_units"] for i in items), halted=halted,
                method_cny=sum(round(i["cost_cny"]*UNIT) for i in items)/UNIT,
                method_s=sum(i["elapsed_s"] for i in items))


def run(root, work, *, q1_sha, manifest_sha=None, limit=None, execute=False, verify=False):
    if q1_sha != Q1_D:
        raise ValueError("Q7 is authorized only for the pinned D Q1 list")
    if limit not in (8, None) or (execute and verify) or bool(execute or verify) != bool(manifest_sha):
        raise ValueError("choose a dry run or one frozen Q7 run")
    cv2.setNumThreads(1)
    ledger = Ledger(q1_sha)
    plan = prepare(root, ledger.wallet, q1_sha)
    path = work/"manifest.json"
    archive._put(path, plan, verify=execute or verify)
    pin = archive._sha(path.read_bytes())
    rows = plan["rows"][:limit]
    preview = dict(manifest_sha=pin, N=len(plan["rows"]), unique=plan["unique"], selected=len(rows),
                   first_eight=[r["id"] for r in plan["rows"][:8]],
                   forecast_units=plan["estimated_units_using_q1_prompt_count"], cap=CAP, reserve=HOLD)
    print(json.dumps(preview, sort_keys=True), flush=True)
    if not execute and not verify:
        return preview
    if pin != manifest_sha:
        raise ValueError("Q7 roster changed")
    if not limit and len(rows) >= 8 and not (work/"pilot.json").is_file():
        raise ValueError("run and audit the fixed first eight before the full cohort")
    with archive._exclusive(base.LOG.parent/"q7-writer.lock"):
        # Sequential canary: a rejected first request must never start a second.
        values = []
        for row in rows:
            result = station(root, work, row, pin, ledger, verify)
            values.append(result)
            if result["state"] not in ("response", "budget_incomplete"):
                stopped = _summary(values, pin, True)
                stopped.update(blocked_at=row["id"], http=result["http"],
                               diagnostics=result["diagnostics"], failure=result["state"])
                archive._put(work/"blocked.json", stopped, verify)
                print(json.dumps(stopped, sort_keys=True), flush=True)
                raise RuntimeError("Q7 stopped without retry, see blocked.json")
            if len(values) == 8 and not limit:
                archive._put(work/"pilot.json", _summary(values, pin, False), verify=True)
            if len(values) % 10 == 0:
                print(len(values), len(rows), "Q7 units", ledger.total(), flush=True)
        report = _summary(values, pin, False)
        if not limit and report["billed_units"]+report["pending_units"] != ledger.total():
            raise ValueError("unattributed Q7 charge")
        archive._put(work/("pilot.json" if limit else "summary.json"), report, verify)
        print(json.dumps(report, sort_keys=True), flush=True)
        return report


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("root", type=Path)
    cli.add_argument("work", type=Path)
    cli.add_argument("--q1-sha", required=True)
    cli.add_argument("--manifest-sha")
    cli.add_argument("--limit", type=int, choices=(8,))
    action = cli.add_mutually_exclusive_group(required=True)
    for mode in ("prepare", "execute", "verify"):
        action.add_argument("--"+mode, action="store_true")
    args = vars(cli.parse_args())
    args.pop("prepare")
    run(**args)


if __name__ == "__main__":
    main()
