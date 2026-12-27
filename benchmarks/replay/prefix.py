"""Run the online adapter with archived observations up to the first incompatible event."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import functools
import os
from pathlib import Path
import subprocess
import tempfile
from unittest.mock import patch

import cv2

from adapters.airsim.adaptive import navigate_adaptive
from adapters.airsim.sim import Flight
from benchmarks.uav_on.dataset import instruction
from benchmarks.uav_on.runner import Calls
from navigation_core.exploration.adaptive import VARIANTS
from navigation_core.exploration.search import SearchPolicy
from navigation_core.interfaces import EndEpisode
from .dataset import arguments, read, save, selected, table
from .observation import Incompatible, MatchClient, RecordedSurvey, Tape
from .replay import fingerprint_of


def probe(ep, work, variant):
    goal=instruction(ep.task)
    tape=Tape()
    calls=Calls(32,tape.post)
    client=MatchClient(ep.folder)
    flight=Flight(client,ep.task["start_pose"],150)
    survey=RecordedSurvey(flight,ep.mode,goal,ep.folder,tape)
    policy=SearchPolicy("A",survey,goal,calls)
    model=read(ep.folder/"step-000/cloud-1.json")["model"]
    issue, reason="",None
    with patch.dict(os.environ,VLM_MODEL=model,VLM_API_KEY="offline"), patch(
            "requests.Session.request",side_effect=Incompatible("offline mode")):
        try:
            navigate_adaptive(flight,survey,policy,work,calls,variant)
        except EndEpisode as e:
            reason=str(e)
        except Incompatible as e:
            issue=str(e)
        except RuntimeError as e:
            if str(e) not in ("room verification unavailable","bounded cloud retries exhausted; see receipts"):
                raise
            reason="schema_failure"
    # Inspect historical labels only once the policy is no longer running.
    m=ep.metrics
    exact=(not issue and client.count==int(m["steps"])+1 and reason==m["reason"]
           and tape.count==int(m["vlm_calls"]) and not tape.pending
           and len(survey.records)==len(ep.observations(True)))
    plans=sorted(work.glob("step-*/adaptive.json"))
    last=read(plans[-1]) if plans else {}
    return dict(episode=ep.key,variant=variant,split=ep.split,original=m["reason"],success=int(m["sr"]),
                exact=int(exact),matched=client.count-1,steps=int(m["steps"]),calls=tape.count,
                observations=len(survey.records),reason=reason,issue=issue,
                last_step=plans[-1].parent.name if plans else None,
                proposed=last.get("action",{}).get("kind"),events=" ".join(last.get("events",[])))


def run(item, out, strict, resume, version):
    ep,variant=item
    cv2.setNumThreads(1)
    if ep.group!="A4":
        raise ValueError("only valid for the A4 adapter")
    receipt=read(strict/"episodes"/(ep.slug+".json"))
    if receipt["status"]!="strict" or fingerprint_of(ep,receipt["revision"])!=receipt["fingerprint"]:
        raise ValueError("verify original recording before testing")
    path=out/"episodes"/(ep.slug+"-"+variant+".json")
    if path.exists():
        row=read(path)
        if not resume or version!=row["git"] or receipt["fingerprint"]!=row["source"]:
            raise ValueError("incompatible resume")
        return row
    with tempfile.TemporaryDirectory(dir=".") as tmp:
        row=probe(ep,Path(os.path.relpath(tmp)),variant)
    row.update(git=version,source=receipt["fingerprint"],seed=20261226)
    save(path,row)
    print(ep.slug,variant,row["exact"],row["issue"],flush=True)
    return row


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    arguments(parser)
    parser.set_defaults(groups=["A4"])
    parser.add_argument("--strict",type=Path,required=True)
    parser.add_argument("--variants",nargs="+",choices=VARIANTS[1:]+("B10","B11"),default=["B8","B9"])
    a=parser.parse_args()
    version=subprocess.check_output(["git","rev-parse","HEAD"],text=True).strip()
    fn=functools.partial(run,out=a.out,strict=a.strict,resume=a.resume,version=version)
    with ProcessPoolExecutor(max_workers=a.workers) as pool:
        records=list(pool.map(fn,[(ep,v) for ep in selected(a) for v in dict.fromkeys(a.variants)]))
    table(a.out/"summary.csv",records)


if __name__=="__main__":
    main()
