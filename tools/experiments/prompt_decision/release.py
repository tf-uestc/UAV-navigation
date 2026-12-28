"""Create a compact, allowlisted research packet, or verify one with the Python standard library."""
import argparse
import csv
from collections import Counter, defaultdict
from decimal import Decimal
from pathlib import Path
import re

from .common import ARMS, digest, read, save, table

LABELS = ("A4",) + ARMS
CSV_FILES = ("summary intervals billing development splits failures score-audit repairs flow "
             "strata by-task common-moves shared-sites format-sensitivity field-omissions transitions "
             "ranking-check visibility").split()
PHASES = ("pilot", "tune", "refine", "test")
DATA = ["tables/"+s+".csv" for s in CSV_FILES] + [
    "audit/source.json", "audit/check.json", "protocol/manifest.json", "protocol/freeze.json",
    "tests/browser.txt", "tests/summary.json", "tests/replay.json", "tests/split-check.json","tables/states.csv",
    "prompts/repairs.json","protocol/online-plan.csv",
    *("protocol/"+p+"-complete.json" for p in PHASES), *("prompts/"+p+"-v3.txt" for p in ARMS)]
KEEP = ("group key arm nsites hist_success old_verified first_ok first_id final_id fallback retried "
        "retry_ok accepted intent source selected look_room first_supported full_supported near3 near5 near10 "
        "evidence5 severe diagnosis keep_evidence keep_action revisit_first gain length calls seconds units").split()


def rows(p):
    with p.open(encoding="utf-8-sig", newline="") as f:
        return list(csv.DictReader(f))


def require(ok, msg):
    if not ok:
        raise ValueError(msg)


def summarize_tests(root):
    suites = {}
    for suite in "adaptive continuous localization offline probe prompt_decision refactor uavon".split():
        raw = (root/"tests"/(suite+".log")).read_bytes().decode("utf-8-sig",errors="replace")
        matches = re.findall(r"Ran (\d+) tests in ([.0-9]+)s\s+OK\s*\Z", raw)
        require(len(matches)==1,"test result missing "+suite)
        number, seconds = matches[0]
        suites[suite] = dict(passed=int(number), seconds=float(seconds))
    result = dict(passed=sum(x["passed"] for x in suites.values()), suites=suites)
    save(root/"tests/summary.json",result)


def build(root, dest):
    from .bundle import templates, REPAIR
    require(root.resolve()!=dest.resolve(),"separate local and public folders required")
    version = read(root/"protocol/freeze.json")["version"]
    require(version=="v3","check template label before release")
    summarize_tests(root)
    prompts = root/"prompts"
    save(prompts/"repairs.json",REPAIR)
    for a,t in templates(version).items():
        (prompts/(a+"-v3.txt")).write_bytes((t+"\n").encode())
    table(root/"tables/states.csv",[{k:x[k] for k in KEEP} for x in read(root/"audit/paired.json")])
    for relative in DATA:
        f = dest/relative
        f.parent.mkdir(exist_ok=True,parents=True)
        f.write_bytes((root/relative).read_bytes().replace(b"\r\n",b"\n"))


def check(public):
    """No raw images, annotations, NumPy, API credentials or network needed."""
    freeze, manifest = read(public/"protocol/freeze.json"), read(public/"protocol/manifest.json")
    audit = read(public/"audit/check.json")
    require(digest(manifest)==freeze["manifest"],"manifest checksum")
    require(audit["frozen_utc"]==freeze["frozen_utc"]<audit["test_first_utc"],"holdout chronology")
    require(audit["calls"]==audit["verified"]==audit["unique_inputs"] and not audit["pending"],"request audit")
    for name in DATA:
        require((public/name).is_file(),name)
    keys = {g:set(ks) for g,ks in manifest["groups"].items()}
    require({k:len(v) for k,v in keys.items()}==dict(tune=30,pilot=12,main=183,extra=17),"split sizes")
    require(keys["pilot"]<=keys["tune"],"pilot membership")
    require(not {k[:2] for k in keys["tune"]}&{k[:2] for k in keys["main"]},"task overlap")
    require(len(keys["main"]|keys["extra"]|keys["tune"])==230,"state overlap")
    images=read(public/"tests/split-check.json")
    require(images==dict(distinct_four_frames={g:len(keys[g]) for g in ("main","extra","tune")},
                         main_tune=0,extra_tune=0,main_extra=0),"repeated four-view images")
    rows_by_id = defaultdict(dict)
    states = rows(public/"tables/states.csv")
    for r in states:
        key = r["key"]
        require(r["group"]!="pilot" and key in keys[r["group"]] and r["arm"] in LABELS,"wrong cohort")
        require(r["arm"] not in rows_by_id[key],"duplicate state-arm")
        rows_by_id[key][r["arm"]] = r
        move = int(r["first_supported"] or 0)
        box = int(r["near5"])
        require(move+box==int(r["evidence5"])<=1,"outcome accounting")
        require((not move or r["intent"]=="SELECT") and (not box or r["intent"]=="CHECK"),"bad credit")
        require(int(r["calls"])==1+int(r["retried"]),"retry count")
    require(len(states)==920 and all(set(b)==set(LABELS) for b in rows_by_id.values()),"pairing")
    def total(batch,k):
        return sum(int(r[k] or 0) for r in batch)
    summaries = rows(public/"tables/summary.csv")
    require(len(summaries)==20 and len(set((s["split"],s["arm"]) for s in summaries))==20,"summary rows")
    for s in summaries:
        if s["split"] == "persistent":
            ks = {k for k in keys["tune"] if rows_by_id[k]["A4"]["accepted"]=="0"}
        elif s["split"] == "paired":
            ks = keys["main"]|keys["extra"]
        else:
            ks = keys[s["split"]]
        batch=[rows_by_id[k][s["arm"]] for k in ks]
        require(int(s["n"])==len(batch),"denominator")
        for k in "first_ok accepted retried retry_ok first_supported full_supported near3 near5 near10 evidence5 severe calls keep_evidence keep_action".split():
            require(int(s[k])==total(batch,k),"inconsistent "+k)
        multi=[r for r in batch if int(r["nsites"])>1]
        require(int(s["multi_first"])==total(multi,"first_id"),"first IDs")
        require(int(s["multi_last"])==total(multi,"final_id"),"final IDs")
        intents=Counter(r["intent"].lower() for r in batch)
        for name in ("halt","auto","select","check","look"):
            require(int(s[name])==intents[name],"action decomposition")
        require(Decimal(s["cost_cny"])*10**7==total(batch,"units"),"cost accounting")
    for s in rows(public/"tables/intervals.csv"):
        if s["metric"]!="evidence5":
            continue
        changes=Counter(int(rows_by_id[k][s["arm"]]["evidence5"])-int(rows_by_id[k][s["reference"]]["evidence5"])
                        for k in keys["main"])
        require(all(changes[t]==int(s[n]) for t,n in [(1,"more"),(-1,"less"),(0,"tied")]),"paired counts")
    billing=rows(public/"tables/billing.csv")
    require(tuple(b["phase"] for b in billing)==PHASES,"billing phases")
    require(total(billing,"n")==audit["calls"],"total calls")
    require(sum(Decimal(b["cost_cny"]) for b in billing)*10**7==audit["cost_units"],"cost total")
    require(sum(Decimal(b["sent_mb"]) for b in billing)*10**6==audit["bytes"],"body bytes")
    for b in billing:
        record = read(public/("protocol/"+b["phase"]+"-complete.json"))
        require(record["config"]["inputs"]==freeze["manifest"] and record["receipts"]==int(b["n"]),"receipt count")
        if b["phase"] in ("test","refine"):
            cohort = [r for r in states if r["arm"]!="A4" and (r["group"]=="tune")== (b["phase"]=="refine")]
            require(record["config"]["signature"]==freeze["signature"],"frozen inputs")
            require(total(cohort,"calls")==int(b["n"]) and total(cohort,"units")==Decimal(b["cost_cny"])*10**7,
                    "paid cohort mismatch")
    qa=(public/"tests/browser.txt").read_text(encoding="utf-8-sig").splitlines()
    plan=rows(public/"protocol/online-plan.csv")
    require(len(plan)==51 and {int(r["episode"]) for r in plan}==set(range(51)), "future plan tasks")
    require(all(r["status"]=="planned" and {r["pair_1"],r["pair_2"]}=={"A4","P3"}
                and {r["trio_1"],r["trio_2"],r["trio_3"]}=={"A4","P1","P3"} for r in plan),"arm balance")
    require(sum(x["stage"]=="smoke" for x in plan)==3,"smoke stages")
    require(len(qa)==4 and all(" OK," in x and "0 external requests" in x for x in qa),"browser QA")
    replay=read(public/"tests/replay.json")
    require(not replay["mismatches"] and replay["completed_calls"]==audit["calls"] and
            replay["paired_rows"]==len(states) and replay["new_requests"]==0,"local replay checks")
    winners=sorted((int(s["evidence5"])*-1,int(s["severe"]),int(s["calls"]),s["arm"])
                   for s in summaries if s["split"]=="main" and s["arm"]!="A4")
    print("checked",len(rows_by_id),"observations,",len(states),"rows,",
          audit["verified"],"archived requests, order",[w[-1] for w in winners])


if __name__ == "__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("public",type=Path,help="compact report folder")
    p.add_argument("--from-local",type=Path,help="regenerate allowlisted files from complete local evidence")
    a=p.parse_args()
    if a.from_local:
        build(a.from_local,a.public)
    check(a.public)
