"""Build a proposed trial order only. This module has no launch, login, network or simulator code."""
import argparse
from collections import Counter
from pathlib import Path

from .common import csv_rows, table

QUEUE = Path(__file__).resolve().parents[3]/"docs/adaptive/next/queue.csv"


def schedule(episodes):
    if len(episodes)!=51 or set(episodes)!=set(range(51)):
        raise ValueError("expected 51 distinct CabinLake tasks")
    # Alternate 26:25 in the two-way design. Rotate positions and reverse each block
    # of three in the three-way design. These are alternatives, not additive queues.
    result = []
    for i,e in enumerate(episodes):
        pair = ("A4","P3") if i%2==0 else ("P3","A4")
        three = ("A4","P3","P1") if (i//3)%2==0 else ("P1","P3","A4")
        j=i%3
        three=three[j:]+three[:j]
        result.append(dict(order=i+1,scene="CabinLake",episode=e,stage="smoke" if i<3 else "remaining",
                           pair_1=pair[0],pair_2=pair[1],trio_1=three[0],trio_2=three[1],trio_3=three[2],
                           seed=42,observation="official4",actions=150,calls=32,status="planned"))
    if any(set(Counter(r[k] for r in result).values())!={17} for k in ("trio_1","trio_2","trio_3")):
        raise ValueError("unbalanced order")
    return result


def main(root):
    order = [int(r["episode"]) for r in csv_rows(QUEUE) if r["policy"]=="B0"]
    result = schedule(order)
    table(root/"protocol/online-plan.csv",result)
    print("plan only",len(result),"trials per arm, smoke",order[:3])


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    main(p.parse_args().root)
