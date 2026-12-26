"""Build observational, abstention, stratified and paired tables without rolling out new routes."""
import argparse
from analysis_utils import ROOT, by, emit, group_split, load_sets, mean, paired, q, rows, wilson
from navigation_core.exploration.adaptive import VARIANTS


def total(data,key):
    return sum(r[key] for r in data)


def historical(data):
    for g,a in by(data,"group").items():
        for section in ("overall","size","direction","distance","source","split","cause","stage"):
            for name,b in ([(section,a)] if section=="overall" else by(a,section).items()):
                yield dict(group=g,section=section,level=name,tasks=len(b),sr=total(b,"sr"),osr=total(b,"osr"),
                           **wilson(total(b,"sr"),len(b)),spl=mean(r["spl"] for r in b),
                           dts=mean(r["dts"] for r in b),action_count=total(b,"steps"),turns=total(b,"turns"),
                           miss=total(b,"missed"),visits=total(b,"revisits"),cycles=total(b,"cycles"),
                           seconds=total(b,"elapsed_s"),calls=total(b,"calls"),tokens=total(b,"tokens"),
                           cny=total(b,"estimated_cny"),initial_empty=total(b,"first_empty"))


def summarize(items):
    sites=[r for r in items if r["base_kind"] in ("visit","halt")]
    tries=[r for r in items if r["move"]]
    valid=[r for r in items if r["move_ok"] and r["gain"] is not None]
    target=[r["target_error"] for r in items if r["target_error"] is not None]
    at_null=[r for r in items if r["rejected"]]
    at_empty=[r for r in items if r["empty"]]
    return dict(tasks=len(by(items,"episode")),states=len(items),executable=total(items,"executable"),
                moves=len(tries),path_supported=total(items,"supported"),move_ok=total(items,"move_ok"),
                first_ok=total(items,"first_ok"),search=len(sites),search_ok=total(sites,"move_ok"),
                search_first_ok=total(sites,"first_ok"),rejected=len(at_null),repair=total(at_null,"move_ok"),
                empty=len(at_empty),escape=total(at_empty,"move_ok"),
                trigger_look=sum(r["kind"]=="look" for r in at_null+at_empty),
                looks=sum(r["kind"]=="look" for r in items),holds=sum(r["kind"]=="halt" for r in items),
                turns=total(items,"turns"),planned=total(items,"n"),gain_samples=len(valid),
                gain=mean(r["gain"] for r in valid),efficiency=mean(r["efficiency"] for r in valid),
                relative_gain_per_action=sum(r["gain"] for r in valid)/total(valid,"n") if valid else None,
                stop_ok=sum(r["stop_correct"]==1 for r in items),stop_bad=sum(r["stop_correct"]==0 for r in items),
                veto=total(items,"veto"),estimates=len(target),med_err=q(target),avg_err=mean(target),
                within5=sum(v<=5 for v in target),changed=total(items,"changed"),first_diff=total(items,"first_diff"),
                positive_changed=sum(r["first_diff"]*r["history_success"] for r in items),
                positive_total=len({r["episode"] for r in items if r["history_success"]}),
                ms=mean(r["decision_ms"] for r in items),ms95=q([r["decision_ms"] for r in items],.95),
                support_ms=mean(r["support_ms"] for r in items))


def stratified(items,tasks):
    for section in ("size","direction","distance","cause","missed","source"):
        sets=by(tasks,section)
        for k,v in sets.items():
            ids={r["episode"] for r in v}
            for variant,b in by(items,"variant").items():
                x=[r for r in b if r["episode"] in ids]
                yield dict(section=section,level=k,variant=variant,**summarize(x))


def single(data):
    groups=by(data,"variant")
    out=[]
    for variant,vs in groups.items():
        for ep,x in by(vs,"episode").items():
            start=x[0]
            final=x[-1]
            delta=next((r for r in x if r["changed"]),None)
            out.append(dict(variant=variant,episode=ep,split=start["split"],success=start["history_success"],
                            first_change=delta["step"] if delta else None,initial=start["kind"],
                            early_supported=start["move_ok"],final=final["kind"],recovery=final["move_ok"],
                            trigger=int(final["empty"] or final["rejected"]),null=final["rejected"],
                            no_site=final["empty"],end_reason=final["reason"],**summarize(x)))
    return out


def compare(single_rows):
    for split,rows_in_split in group_split(single_rows):
        groups=by(rows_in_split,"variant")
        for variant,vs in groups.items():
            if variant=="B0":
                continue
            a={r["episode"]:r for r in groups["B0"]}
            b={r["episode"]:r for r in vs}
            assert set(a)==set(b)
            for col in ("executable","move_ok","search_ok","first_ok","turns","looks","changed",
                        "avg_err","positive_changed","stop_ok","stop_bad","early_supported",
                        "trigger","null","no_site"):
                def read_metric(r):
                    if col=="avg_err":
                        return r[col]
                    if col=="positive_changed":
                        return r[col] if r["success"] else None
                    if col in ("stop_ok","stop_bad","early_supported"):
                        return r[col]
                    if col in ("trigger","null","no_site"):
                        return r["recovery"] if r[col] else None
                    if col=="search_ok":
                        return r[col]/r["search"] if r["search"] else None
                    return r[col]/r["states"]
                x=[(read_metric(a[i]),read_metric(b[i])) for i in sorted(a,key=int)]
                x=[(p,r) for p,r in x if p is not None and r is not None]
                if x:
                    numeric=col in ("avg_err","executable","search_ok","move_ok","first_ok","turns","looks","changed")
                    yield dict(split=split,variant=variant,metric=col,
                               **paired(*map(list,zip(*x)),binary=not numeric))


def tests(hist):
    groups=by(hist,"group")
    for variant,x in groups.items():
        if variant=="A4":
            continue
        for field in ("sr","osr","spl","steps","turns","calls","dts"):
            def values(a):
                return [r[field] for r in sorted(a,key=lambda r:int(r["episode"]))]
            yield dict(reference="A4",alternative=variant,metric=field,
                       **paired(values(groups["A4"]),values(x),field in ("sr","osr")))


def intervals(conditions):
    for row in conditions:
        for num,den in (("repair","rejected"),("escape","empty"),("positive_changed","positive_total")):
            x,n=row[num],row[den]
            yield dict(variant=row["variant"],split=row["split"],metric=num,k=x,n=n,**wilson(x,n))
        x,n=row["repair"]+row["escape"],row["rejected"]+row["empty"]
        yield dict(variant=row["variant"],split=row["split"],metric="joint",k=x,n=n,**wilson(x,n))


def main(root):
    hist,records,all_rows=load_sets(root)
    m=root/"metrics"
    emit(root/"baseline"/"historical",historical(hist))
    emit(m/"historical_pairs",tests(hist))
    tasks=by(hist,"group")["A4"]
    methods=[r for r in all_rows if r["variant"] in VARIANTS]
    assert len(methods)==359*len(VARIANTS)
    sums=emit(m/"variants",(dict(split=s,variant=v,**summarize(b))
                            for s,x in group_split(methods) for v,b in by(x,"variant").items()))
    emit(m/"intervals",intervals(sums))
    per_task=emit(m/"task_variants",single(methods))
    emit(m/"paired",compare(per_task))
    emit(m/"stratified",stratified(methods,tasks))
    emit(m/"final_recovery",[r for r in methods if r["empty"] or r["rejected"]])
    emit(m/"stop_decisions",[r for r in methods if r["base_kind"]=="stop"])
    emit(m/"missed",[e for e in tasks if e["missed"]])
    emit(m/"success_regression",[r for r in per_task if r["success"]])
    sweep=[r for r in all_rows if r["split"]=="development"]
    emit(root/"ablations/sensitivity",(dict(setting=v,**summarize(x)) for v,x in by(sweep,"variant").items()))
    ema=[]
    for key,series in by(methods,"variant").items():
        for r in series:
            if r["target_error"] is not None and key in ("B0","B8"):
                ema.append({k:r[k] for k in ("variant","episode","step","split","target_error","predicted","kind")})
    emit(m/"tracking",ema)
    obs=[r for rec in records for r in rec["observations"] if r["group"]=="A4"]
    emit(m/"a4_observations",obs)
    for s in sums:
        if s["split"]=="all":
            print(*(s[k] for k in ("variant","states","executable","move_ok","repair","escape","looks","stop_ok","stop_bad","positive_changed")))


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root",type=type(ROOT),default=ROOT)
    main(parser.parse_args().root)
