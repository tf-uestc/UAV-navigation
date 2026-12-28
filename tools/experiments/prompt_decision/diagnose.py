"""Secondary checks. Never choose a test-time threshold from these tables."""
from collections import Counter, defaultdict
from pathlib import Path
import argparse
import itertools
import ast

from .common import ARMS, read, table, save, digest, folder, paths
from .metrics import view, mean, LABELS, n
from .prepare import public_input
from .runner import signature, bill, CAP, LIMIT, git
from .common import MODEL
from navigation_core.perception.prompt_decision import prompt
from navigation_core.perception.vlm import request


def movement_comparison(rows, split):
    pairs = []
    bykey = {(x["key"],x["arm"]):x for x in rows}
    for a,b in itertools.combinations(LABELS, 2):
        data = [(r,bykey[r["key"],b]) for r in rows if r["arm"]==a and r["select"] and bykey[r["key"],b]["select"]]
        if not data:
            continue
        entry = dict(split=split, a=a,b=b,n=len(data),same=sum(r["selected"]==s["selected"] for r,s in data))
        for k in ("length","gain","first_gain","efficiency","progress_m","first_supported","full_supported","revisit","revisit_first"):
            entry["d_"+k] = mean(s[k]-r[k] for r,s in data if r[k] is not None and s[k] is not None)
        pairs.append(entry)
    return pairs


def shadow(rows, all_options, split):
    # For a failed proposal report the presence of a *different* visible option.
    # No replacement is executed or credited to the treatment.
    result = []
    for r in rows:
        if not r["invalid_move"]:
            continue
        alternatives = [o for o in all_options[r["key"]] if o["first_supported"] and o["site"] != r["selected"]]
        candidate = min(alternatives, key=lambda o: (o["revisit_first"],-o["efficiency"],o["site"])) if alternatives else {}
        result.append(dict(split=split,key=r["key"],arm=r["arm"],selected=r["selected"],
                           reason=r["diagnosis"],supported_alternatives=len(alternatives),
                           illustrative_only=candidate.get("site"), full_supported=candidate.get("full_supported"),
                           revisit_first=candidate.get("revisit_first")))
    return result


def p3(rows, detail, all_options, split):
    buckets = defaultdict(list)
    for r in rows:
        if r["arm"]!="P3" or r["best_score"] is None or r["check"]:
            continue
        scores = detail[r["key"]]["P3"]["scores"]
        best = min(scores, key=lambda x: (-scores[x],x))
        matched = next(q for q in all_options[r["key"]] if q["site"]==best)
        bin_name = "uncertain" if r["uncertain"] else "certain"
        for label in (bin_name,"top_tied" if r["gap"]==0 else "not_tied_or_single",
                      "score_0_04" if r["best_score"]<.4 else "score_04_07" if r["best_score"]<.7 else "score_07_1"):
            buckets[label].append((r,matched))
    return [dict(split=split,bin=label,n=len(g),move=sum(r["select"] for r,m in g),
                 look=sum(r["look"] for r,m in g),
                 raw_rank_agree=sum(r["last_site_raw"]==m["site"] for r,m in g),
                 top_first_ok=sum(m["first_supported"] for r,m in g),
                 top_gain=mean(m["gain"] for r,m in g), top_length=mean(m["length"] for r,m in g))
            for label,g in sorted(buckets.items())]


def pilot_repairs():
    # Load the literal prompt dictionary from the historical revision without executing old code.
    source = git("show", "33c3737:navigation_core/perception/prompt_decision.py")
    return next(ast.literal_eval(n.value) for n in ast.parse(source).body if isinstance(n, ast.Assign)
                and getattr(n.targets[0],"id",None) == "REPAIR")


def verify_inputs(root,old):
    index = paths(old)
    freeze = read(root/"protocol/freeze.json")
    manifest = read(root/"protocol/manifest.json")
    if signature() != freeze["signature"] or freeze["manifest"] != digest(manifest):
        raise ValueError("wrong provider or split snapshot")
    all_ids, hashes, times = [], set(), []
    corrections = pilot_repairs()
    for phase in ["pilot","tune","refine","test"]:
        audit = read(root/"protocol"/(phase+"-complete.json"))
        ver = audit["config"]["version"]
        labels = (manifest["groups"]["main"]+manifest["groups"]["extra"] if phase=="test"
                  else manifest["groups"]["pilot" if phase=="pilot" else "tune"])
        receipts = sorted((root/"receipts"/phase).glob("*/*/*.json"))
        if digest([digest(read(f)) for f in receipts]) != audit["evidence"]:
            raise ValueError("receipt SHA mismatch")
        for key in labels:
            ctx, photos = public_input(folder(index, key))
            if digest([ctx, photos]) != manifest["inputs"][key]:
                raise ValueError("changed public observation")
            for arm in ARMS:
                fault = None
                matches = sorted((root/"receipts"/phase/key/arm).glob("*.json"))
                if len(matches) not in (1,2):
                    raise ValueError("bad number of requests")
                for turn,path in enumerate(matches,1):
                    rec = read(path)
                    text = prompt(ctx, arm, ver, fault)
                    if phase == "pilot" and fault:
                        text = (prompt(ctx, arm, ver)+"\nCorrection for previous invalid answer: "
                                +corrections[fault]+" Return the complete corrected object.")
                    payload = request(MODEL,[dict(role="user",content=[dict(type="text",text=text), *photos])],650)
                    if (rec["input_sha256"] != digest(payload) or rec["prompt"] != text
                            or rec["status"]!="done" or rec["attempt"]!=turn or rec["version"]!=ver
                            or turn==2 and not fault):
                        raise ValueError("request audit failed %s/%s/%s/%s" % (phase, key, arm, turn))
                    fault = rec["fault"]
                    hashes.add(rec["input_sha256"])
                    all_ids.append((phase,key,arm,turn))
                    if phase=="test":
                        times.append(rec["utc"])
    b = bill(root)
    if not (b["calls"]==len(set(all_ids))==len(hashes)==len(all_ids) and not b["pending"]
            and b["cost_units"]<=CAP and b["calls"]<=LIMIT and min(times)>=freeze["frozen_utc"]):
        raise ValueError("budget, duplication or freeze failure")
    out = dict(frozen_utc=freeze["frozen_utc"], test_first_utc=min(times), test_last_start_utc=max(times),
               verified=len(all_ids), unique_inputs=len(hashes), **b)
    save(root/"audit/check.json",out)
    print(out)


def diagnostics(root):
    inputs = read(root/"audit/paired.json")
    detail = read(root/"audit/paired-detail.json")
    opt = defaultdict(list)
    for row in read(root/"audit/routes.json"):
        opt[row["state"]].append(row)
    result = defaultdict(list)
    for split in ("main","extra","paired","tune","persistent"):
        rows = view(inputs,split)
        result["alternative-audit"] += shadow(rows, opt, split)
        result["common-moves"] += movement_comparison(rows,split)
        result["score-audit"] += p3(rows,detail,opt,split)
        for arm in LABELS:
            batch=[x for x in rows if x["arm"]==arm]
            for fault,k in sorted(Counter(r["first_fault"] for r in batch if r["first_fault"]).items()):
                rec = [r for r in batch if r["first_fault"]==fault]
                result["repairs"].append(dict(split=split, arm=arm, fault=fault, count=k, recovered=n(rec,"retry_ok")))
            counts = Counter((x["first_id"],x["intent"]) for x in batch if x["nsites"]>1)
            result["flow"] += [dict(split=split,arm=arm,initial_id=v,intent=i,n=k) for (v,i),k in sorted(counts.items())]
    for name,rows in result.items():
        table(root/("tables/"+name+".csv"),rows)
    print({k:len(v) for k,v in result.items()})


if __name__ == "__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("root",type=Path)
    p.add_argument("--verify",type=Path,help="history root for exact request regeneration")
    a=p.parse_args()
    if a.verify:
        verify_inputs(a.root,a.verify)
    diagnostics(a.root)
