"""Meter experiment and ROS detector requests in the same Gazebo trial process tree."""
import fcntl
import hashlib
import json
import os
import sys
import time
import uuid


def install(path):
    import requests
    original = requests.Session.request
    endpoint = "https://dashscope.aliyuncs.com/compatible-mode/v1/chat/completions"
    limit = int(os.environ["PHASE2_CALL_LIMIT"])
    expected_model = os.environ["VLM_MODEL"]

    def metered(session, method, url, **kwargs):
        if url != endpoint:
            return original(session, method, url, **kwargs)
        payload = kwargs["json"]
        if payload.get("model") != expected_model:
            raise RuntimeError("Unexpected provider model")
        tag = uuid.uuid4().hex
        digest = hashlib.sha256(json.dumps(payload,sort_keys=True).encode()).hexdigest()
        with open(path,"a+") as log:
            fcntl.flock(log,fcntl.LOCK_EX)
            log.seek(0)
            count = sum(json.loads(line)["event"] == "start" for line in log)
            start = dict(tag=tag,time=time.time(),caller=os.path.basename(sys.argv[0]),
                         model=expected_model,input_sha256=digest,event="start",ordinal=count+1)
            if count >= limit:
                start["event"] = "limit"
            log.write(json.dumps(start)+"\n")
            log.flush()
        if count >= limit:
            raise RuntimeError("Experiment provider call limit")
        budget = os.environ.get("UAV_SIM_BUDGET_FILE")
        if budget:
            from spending_guard import update
            update(budget, tag, payload=payload)
            kwargs["allow_redirects"] = False
        end = dict(event="finish",tag=tag)
        try:
            response = original(session, method, url, **kwargs)
            end["http"] = response.status_code
            if response.ok:
                end["usage"] = response.json().get("usage")
            return response
        except requests.RequestException as exc:
            end["error"] = type(exc).__name__
            raise
        finally:
            if budget:
                end["cumulative_yuan"] = update(budget, tag, usage=end.get("usage"))
            with open(path,"a") as log:
                fcntl.flock(log,fcntl.LOCK_EX)
                log.write(json.dumps(dict(end,time=time.time()))+"\n")
    requests.Session.request = metered
    requests.Session.uav_trial_meter = True


if os.environ.get("PHASE2_CALL_LEDGER"):
    install(os.environ["PHASE2_CALL_LEDGER"])
