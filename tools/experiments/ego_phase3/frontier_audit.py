"""Local post-flight inspection of the upper exploration grid, never used to navigate."""
import base64
import json
import lzma
from collections import Counter

import cv2
import numpy as np

from tools.experiments.ego_report.audit import require
from .cohort import ARMS


def decode(encoded,n):
    data=base64.b64decode(encoded,validate=True)
    require(len(data)==(n*n+7)//8,"incorrect bit mask length")
    return np.unpackbits(np.frombuffer(data,dtype=np.uint8),count=n*n).reshape(n,n)


def examine(record):
    """Recheck the four possible first edges of the frontier graph.

    The 25-cell patch includes every wall pixel that could invalidate
    a first step at the seven-cell clearance used by select_sites.
    """
    require(record["size"]==201 and record["res"]==.5,"unexpected grid dimensions")
    seen=decode(record["bits"],201)[88:113,88:113]
    wall=decode(record["local_wall"],25)
    known=decode(record["local_known"],25)
    require(int(known.sum())<=record["total_known"]<=record["observed"] and
            int(wall.sum())<=record["total_wall"] and (known<=seen).all(),"invalid map cutout")
    clear=cv2.distanceTransform(1-wall,cv2.DIST_L2,5)
    y,x=np.array([12,11,12,13,12]),np.array([12,12,13,12,11])
    observed=seen[y,x].astype(bool)
    free=clear[y,x]>=7
    require(np.array_equal(known[y,x],observed & free),"central mask incompatible with frozen clearance")
    count=int(known[y[1:],x[1:]].sum())
    fields=dict(open_neighbors=count,blocked_origin=int(count==0),
                all_neighbor_flags=int(observed[1:].all()),wall_at_origin=int(wall[12,12]),
                known_cells=record["total_known"],near_wall=int(not free[0]))
    codes=np.where(wall,3,np.where(known,2,np.where(seen,1,0)))
    return fields,"".join(str(int(x)) for x in codes.ravel())


def analyze(path,steps,groups):
    points={(s["job_id"],s["step"]):s for s in steps if s["arm"] in ARMS and s["proposal_calls"]}
    counts={k:Counter() for k in ARMS}
    evidence={}
    with lzma.open(path,"rt",encoding="utf8") as src:
        for line in src:
            batch=json.loads(line)
            for name,record in batch["masks"].items():
                s=points.pop((batch["id"],name),None)
                if s is None:
                    continue
                fields,codes=examine(record)
                s.update(fields)
                empty=s["n_choices"]==0
                blocked=bool(fields["blocked_origin"])
                arm=s["arm"]
                counts[arm].update(grids_checked=1,empty_lists=int(empty),isolated=int(blocked),
                                   empty_isolated=int(empty and blocked),
                                   empty_clearance_block=int(empty and blocked and fields["all_neighbor_flags"]),
                                   empty_center_wall=int(empty and fields["wall_at_origin"]))
                if s["episode"]==37 and name=="step-000":
                    evidence[arm]=dict(cells=codes,**fields)
    require(not points and set(evidence)==set(ARMS),"missing exploration evidence")
    case=[s for s in steps if s["episode"]==37 and s["arm"] in ARMS]
    require(len(case)==12 and all(s["n_choices"]==0 and s["blocked_origin"] and
            s["all_neighbor_flags"] for s in case),"empty-site case differs")
    for k in ARMS:
        groups[k].update(counts[k])
    return evidence
