"""Select the existing 36 s disarmed wait after repeated SITL heading rejections.

Use only for the last unscored job. The scheduler and ground worker still own
all checks, the original clock, every command, and the start of measurement.
"""
from contextlib import closing
import hashlib
from pathlib import Path
import sqlite3
import sys

from benchmarks.common.state import append
from tools.experiments.ego_support import dispatch, ready

SHA = hashlib.sha256(Path(__file__).read_bytes().replace(b"\r\n",b"\n")).hexdigest()
MESSAGE = "adapters.airsim.geometry.Reject: SITL heading disagrees with start, check magnetic settings"


def request(root,job):
    if job["id"]!="F3-41" or str(job["episode"])!="41" or job["phase"]!=4:
        raise ValueError("expected final CabinLake preflight")
    with closing(sqlite3.connect((root/"state.db").resolve().as_uri()+"?mode=ro",uri=True)) as db:
        active = db.execute("select id,state,success from jobs where state!='COMPLETED'").fetchall()
        rejects = db.execute("select count(*) from attempts where id=? and state='INFRA_ERROR' and reason=?",
                             (job["id"],MESSAGE)).fetchone()[0]
        if active!=[("F3-41","RUNNING",None)] or rejects<2 or db.execute(
                "select count(*) from jobs where state='COMPLETED'").fetchone()[0]!=71:
            raise ValueError("expected 71 completed episodes and repeated preflight instability")
    append(root/"events.jsonl",event="settling_choice",job=job["id"],n=job["n"],delay_s=36,
           adapter_sha256=ready.SHA,dispatcher_sha256=dispatch.SHA,selector_sha256=SHA,
           prior_heading_rejections=rejects)
    return 36


def main(args):
    if not {"--phase4","--resume","--execute"}.issubset(args):
        raise ValueError("only a resumed fourth-phase run")
    previous = ready.admission
    try:
        ready.admission = request
        return dispatch.main(args)
    finally:
        ready.admission = previous


if __name__=="__main__":
    raise SystemExit(main(sys.argv[1:]))
