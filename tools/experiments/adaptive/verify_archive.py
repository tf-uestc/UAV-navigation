"""Read-only evidence checks. Only write compact receipts outside the raw directories."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path

from analysis_utils import ROOT, emit, read, rows, save

J = ROOT / "jetson"
OUT = ROOT / "reproducibility"


def sha(path):
    digest = hashlib.sha256()
    with path.open("rb") as f:
        for block in iter(lambda: f.read(1048576), b""):
            digest.update(block)
    return digest.hexdigest()


def verify_files():
    manifest = J / "all.sha256"
    expected = "2450c884495d88926d32cb9a2bf0de24dd90d23708a490a7a98378f664c79804"
    assert sha(manifest) == expected
    root = (J / "raw").resolve()
    seen = set()
    size = 0
    for line in manifest.read_text().splitlines():
        f = (root / line[66:]).resolve()
        assert root in f.parents and f not in seen and sha(f) == line[:64], line[66:]
        seen.add(f)
        size += f.stat().st_size
    assert (len(seen), size) == (6483, 7716299262)
    batches = []
    for path in sorted(J.glob("*.verified")):
        receipt = path.read_text().strip()
        count = len(path.with_suffix(".sha256").read_text().splitlines())
        assert receipt == f"{count} files OK", path.name
        batches.append(dict(batch=path.stem, entries=count, receipt=receipt))
    emit(OUT / "batches", batches)
    inc = J / "arm-a4-increment"
    pack, = inc.glob("*.tar.gz")
    assert sha(pack) == Path(str(pack)+".verified").read_text().split()[0]
    import tarfile
    with tarfile.open(pack) as archive:
        for item in archive:
            if item.isfile():
                path = (inc / item.name).resolve()
                assert inc.resolve() in path.parents
                assert sha(path) == hashlib.sha256(archive.extractfile(item).read()).hexdigest()
    a4 = list(rows(inc / "arm-a4/summary.csv"))
    assert len(a4) == len({r["episode"] for r in a4}) == 51
    assert all(r["revision"].startswith("e75d4fd") and r["status"] == "strict" for r in a4)
    return dict(files=len(seen), size=size, manifest=expected, batches=len(batches),
                increment=sha(pack), compressed=pack.stat().st_size, raster_strict=len(a4))


def transactions():
    ledger = [json.loads(s) for s in (J / "raw/budget.jsonl").read_text().splitlines()]
    ids = {r["tag"] for r in ledger}
    assert len(ids) == 459 and len(ledger) == 918
    assert all([r["event"] for r in ledger if r["tag"] == t] == ["reserve", "settle"] for t in ids)
    provider = []
    for path in (J / "raw").glob("*/data/**/provider.jsonl"):
        provider.extend(json.loads(s) for s in path.read_text().splitlines())
    done = [r for r in provider if r["event"] == "finish"]
    assert Counter(r["tag"] for r in done) == Counter(ids)
    prompt, reply = (sum(r["usage"][k] for r in done) for k in ("prompt_tokens", "completion_tokens"))
    assert prompt*8 + reply*27 == ledger[-1]["total"] == 6288266
    trials = read(J / "summary/costs.json")
    assert len(trials) == 43 and sum(t["tokens"] for t in trials) == prompt + reply
    films = {r["trial"]: r for r in read(ROOT / "videos/index.json")}
    assert set(films) == {r["trial"] for r in trials}
    for r in trials:
        base = J / "raw" / r["trial"]
        assert (base / "run.log").exists()
        video, = base.rglob("camera.mp4")
        r.update(folder=base.relative_to(ROOT).as_posix(), video=video.relative_to(ROOT).as_posix(),
                 video_sha256=films[r["trial"]]["sha256"], git=(base / "revision").read_text().strip())
    emit(OUT / "jetson_index", trials)
    return dict(calls=len(done), trials=len(trials), prompt=prompt, completion=reply,
                http=dict(Counter(r["http"] for r in done)), estimate_cny=ledger[-1]["total"]/1e7)


def inputs():
    base = list(rows(ROOT / "baseline/index.csv"))
    assert len(base) == len({(r["episode"], r["group"]) for r in base}) == 204
    assert all(Path(r["folder"]).is_dir() for r in base)
    assert len({(r["episode"], r["section"]) for r in base}) == 51
    prefixes = list(rows(ROOT / "replay/anchor-prefix/summary.csv"))
    assert len(prefixes) == len({(r["episode"], r["variant"]) for r in prefixes}) == 204
    assert all(r["git"].startswith("cb7a487") for r in prefixes)
    queue = list(rows(ROOT / "configs/next/queue.csv"))
    assert len(queue) == len({(r["episode"], r["policy"]) for r in queue}) == 153
    return dict(original=len(base), prefixes=len(prefixes), planned=len(queue))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--hash", action="store_true", help="also verify all 7.7 GB locally")
    args = parser.parse_args()
    checks = dict(inputs=inputs(), accounting=transactions())
    if args.hash:
        checks["files"] = verify_files()
    save(OUT / ("verification.json" if args.hash else "quick.json"), checks)
    print(checks["inputs"], checks["accounting"])
