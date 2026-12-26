"""One fresh interpreter per attempt. Keep only the simulator process warm."""
import ctypes
import os
import signal
import subprocess
import sys
import time
import traceback
from pathlib import Path

from .results import seal
from .state import read, save


def start(cmd, log, env=None, cwd=None, user=None):
    parent = os.getpid()

    def prepare():
        if user:
            os.setgroups([])
            os.setgid(user.pw_gid)
            os.setuid(user.pw_uid)
        # Linux clears PDEATHSIG on uid changes. Arm it afterwards.
        if sys.platform.startswith("linux"):
            if ctypes.CDLL(None).prctl(1, signal.SIGKILL, 0, 0, 0) != 0 or os.getppid() != parent:
                os._exit(77)

    with log.open("ab") as output:
        return subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=output, stderr=subprocess.STDOUT,
                                cwd=cwd, env=env, start_new_session=os.name=="posix",
                                preexec_fn=prepare if os.name=="posix" else None)


def stop(proc):
    if proc and proc.poll() is None:
        proc.terminate()
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()


def attempt(folder,trial):
    job = read(folder/"job.json")
    config = read(folder.parents[2]/"manifest.json")
    if config["backend"] == "mock":
        behavior = config.get("simulate",{}).get(job["id"]) if job["n"]==1 else ""
        if behavior == "crash":
            os._exit(9)
        if behavior == "hang":
            time.sleep(30)
        if behavior == "infra":
            raise RuntimeError("start mismatch")
        time.sleep(0.02)
        ok = job["seq"]%2
        row = dict(sr=ok,reason="stop" if ok else "collision",steps=1,vlm_calls=0)
    else:
        row = trial(config, job, folder)
    seal(folder, job, row)


def classify(exc):
    # Only explicit infrastructure faults qualify for another paid attempt.
    message = str(exc)
    if message == "credential rejected":
        return dict(reason=message, retryable=False)
    markers = ("start mismatch", "arm failed", "takeoff failed", "spawn collision",
               "stale panoramic90", "stale official4", "missing camera response", "incomplete images",
               "UAV-ON settings mismatch", "expected the local UAV-ON simulator",
               "Verification requires newly acquired", "VLM transport", "invalid sensor data",
               "room verification unavailable", "bounded cloud retries exhausted",
               "RPC", "Lost connection")
    name = type(exc).__name__
    for token in markers:
        if token in message:
            return dict(reason=token, retryable=True)
    return dict(reason=name, retryable=isinstance(exc,(ConnectionError,TimeoutError)) or
                type(exc).__module__.startswith(("msgpackrpc","socket","tornado")))


def main(trial=None):
    folder = Path(sys.argv[1])
    try:
        attempt(folder,trial)
    except Exception as exc:
        # Do not dump transport headers or any request body to stderr.
        traceback.print_tb(exc.__traceback__)
        error = classify(exc)
        print(error, flush=True)
        save(folder/"error.json", error)
        sys.exit(1)


if __name__ == "__main__":
    main()
