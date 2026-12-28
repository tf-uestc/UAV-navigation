"""Verify source requests and precommit a paired split before any paid calls."""
import argparse
from collections import Counter, defaultdict
import json
from pathlib import Path
import random

import cv2
import numpy as np

from navigation_core.perception.vlm import image, request
from .common import MODEL, FIELDS, digest, csv_rows, read, save, table, paths, folder, state, units


def photo(path):
    decoded = cv2.imdecode(np.frombuffer(path.read_bytes(), np.uint8), cv2.IMREAD_COLOR)
    if decoded is None:
        raise ValueError("unreadable archived image")
    return image(decoded)


def public_input(f):
    # Narrow allowlist: no trajectory outcomes, verifications, reference annotations or future frames.
    v = read(f/"views.json")
    sites = [{k: x[k] for k in FIELDS} for x in read(f/"choices.json")]
    task = v["task"]
    if task["landmark"] or len(v["frames"]) != 4:
        raise ValueError("expected the four-view A4 search task")
    content = []
    for i, frame in enumerate(v["frames"]):
        if frame["id"] != "view%d" % i:
            raise ValueError("unexpected frame ID")
        content.extend([dict(type="text", text="View %d: %s" % (i, frame["direction"])),
                        photo(f/("view%d.jpg" % i))])
    content.extend([dict(type="text", text="Sensor map: viewpoint at center, letters are reachable sites, dark cells are obstacles."),
                    photo(f/"map.png")])
    return dict(subject=task["subject"], location=v["origin"][:2], candidates=sites), content


def archived(prompt, visual):
    return request(MODEL, [dict(role="user", content=[dict(type="text", text=prompt), *visual])], 650)


def split(labels, meta):
    rnd = random.Random(12282026)
    tuning = sorted(k for k in labels if meta[k]["initial_null"])
    used = {k[:2] for k in tuning}
    hold = sorted(k for k in labels if k[:2] not in used)
    # All unseen tasks. Add controls from other steps of the tuning tasks separately.
    pool = sorted(set(labels)-set(hold)-set(tuning))
    rnd.shuffle(pool)
    extra = []
    # Round-robin across rare cardinalities and success / past verifier strata.
    groups = defaultdict(list)
    for k in pool:
        r = meta[k]
        groups[r["sites"], r["success"], r["proxy"]].append(k)
    while len(extra) < 200-len(hold):
        if not any(groups.values()):
            raise ValueError("not enough unique observations")
        for key in sorted(groups):
            if groups[key] and len(extra) < 200-len(hold):
                extra.append(groups[key].pop())
    pilot = []
    for failed, n in [(True, 5), (False, 7)]:
        sub = [k for k in tuning if meta[k]["persistent"] == failed]
        rnd.shuffle(sub)
        episodes = {k[:2] for k in pilot}
        for k in sub:
            if k[:2] not in episodes:
                pilot.append(k)
                episodes.add(k[:2])
                n -= 1
            if n == 0:
                break
        if n:
            raise ValueError("insufficient pilot strata")
    for s in (tuning, hold, extra, pilot):
        rnd.shuffle(s)
    return dict(pilot=pilot, tune=tuning, main=hold, extra=extra)


def build(old, root):
    cv2.setNumThreads(1)
    index = paths(old)
    episodes = {int(x["episode"]): x for x in csv_rows(old/"diagnostics/episodes.csv")}
    obs = {state(r): r for r in csv_rows(old/"diagnostics/observations.csv")}
    calls = defaultdict(list)
    for row in csv_rows(old/"diagnostics/calls.csv"):
        if row["channel"] == "cloud":
            calls[state(row)].append(row)
    if set(obs)-set(calls) != {"02-013", "19-012"} or len(calls) != 357:
        raise ValueError("unexpected A4 index")
    meta, public, sizes, summed = {}, {}, [], 0
    for k in sorted(calls):
        r = obs[k]
        episode = episodes[int(r["episode"])]
        f = folder(index, k)
        context, visual = public_input(f)
        recs = []
        for j, row in enumerate(calls[k], 1):
            rec = read(f/("cloud-%d.json" % j))
            msg = archived(rec["prompt"], visual)
            if (rec["model"] != MODEL or rec["http"] != 200 or row["input_hash"] != rec["input_sha256"]
                    or digest(msg) != rec["input_sha256"] or row["attempt"] != str(j)
                    or context["subject"] not in rec["prompt"]):
                raise ValueError("source mismatch at "+k)
            summed += units(rec["usage"])
            recs.append(digest(rec))
        if len(list(f.glob("cloud-*.json"))) != len(recs):
            raise ValueError("extra historical receipt")
        for j in range(4):
            if not (f/("view%d.npz" % j)).is_file():
                raise ValueError("missing depth")
        public[k] = digest([context, visual])
        sizes.append(sum(len(x["image_url"]["url"]) for x in visual if "image_url" in x))
        meta[k] = dict(episode=int(r["episode"]), sites=int(r["nsites"]), success=int(episode["sr"]),
                       proxy=int(r["verified"]), source=r["source"], primary=int(r["primary_box"]),
                       initial_null=int(calls[k][0]["null_pair"]), persistent=int(r["null_twice"]),
                       receipt_hashes=recs)
    groups = split(list(public), meta)
    selected = groups["tune"] + groups["main"] + groups["extra"]
    if len(set(public[k] for k in selected)) != 230:
        raise ValueError("duplicate observation or wrong split size")
    manifest = dict(schema=1, model=MODEL, groups=groups, inputs=public)
    save(root/"protocol/manifest.json", manifest, immutable=True)
    save(root/"audit/metadata.json", meta, immutable=True)
    counts = []
    for group, ks in groups.items():
        counts.append(dict(group=group, states=len(ks), episodes=len({k[:2] for k in ks}),
                           success_states=sum(meta[k]["success"] for k in ks),
                           verifier_hits=sum(meta[k]["proxy"] for k in ks),
                           primary_boxes=sum(meta[k]["primary"] for k in ks),
                           **{"sites_"+str(n): sum(meta[k]["sites"] == n for k in ks) for n in range(5)}))
    table(root/"tables/splits.csv", counts)
    stats = dict(states=len(obs), proposals=len(public), checked=sum(map(len, calls.values())),
                 exhausted=["02-013", "19-012"], historical_cost=summed/1e7, manifest_sha256=digest(manifest),
                 estimate_MB=round(sum(sizes)/len(sizes)*3*(12+30+200)/1e6, 2), design=counts)
    save(root/"audit/source.json", stats, immutable=True)
    print(json.dumps(stats))


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("old", type=Path)
    p.add_argument("root", type=Path)
    a = p.parse_args()
    build(a.old, a.root)
