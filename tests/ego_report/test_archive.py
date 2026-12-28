"""Temporary synthetic inputs only. No connections, no API or batch starts."""
import csv
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
import zipfile

from tools.experiments.ego_report import archive


def generate(root):
    for name in sorted(archive.BASIC | {"plots/case-40.svg", "bundles/part-001.tar.xz"}):
        p=root/name
        p.parent.mkdir(exist_ok=True, parents=True)
        p.write_text("<svg/>" if p.suffix==".svg" else "fixture", encoding="utf8")

    def store(name, obj):
        (root/name).write_text(json.dumps(obj), encoding="utf8")

    def table(name, rows):
        with (root/"summary"/(name+".csv")).open("w", encoding="utf-8-sig", newline="") as f:
            w=csv.DictWriter(f, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)

    store("audit/release-scan.json", dict(findings=[]))
    store("summary/cases.json", [dict(episode=40)])
    store("bundles/parts.json", [dict(file="part-001.tar.xz", jobs=dict.fromkeys(sorted(archive.ROW_IDS)))])
    manifest = [dict(file=p.name,sha256=archive.file_hash(p)) for p in (root/"bundles").iterdir()]
    audit=dict(sealed=255, complete_matrix=True, fixed=51, scores_recomputed=306, final=True, evidence=manifest)
    store("summary/validation.json",audit)
    measures = dict(sr=0, spl=0, collision=0, osr=0, path_m=0.3, cost_cny=0, wall_s=5, vlm_calls=0)
    seq = [dict(arm=k.split("-")[0], job_id=k, episode=int(k[-2:]), **measures) for k in sorted(archive.ROW_IDS)]
    prior = [dict(arm="A4-fixed", job_id="fixed-%02d"%i, episode=i, **measures) for i in range(51)]
    table("trials",seq)
    table("historical",prior)
    arms=sorted(set(r["arm"] for r in seq+prior))
    table("groups",[dict(arm=a,n=51,success=0,entered=0,collisions=0,**measures) for a in arms])
    ids=[r["job_id"] for r in seq+prior]
    view=dict(rows=dict(fields=["job_id"],rows=[[k] for k in ids]),tracks=dict.fromkeys(ids),
              audit=audit, photos=["fixture"], winner="P1")
    template='<script id="records" type="application/json">%s</script>'
    (root/"交互式报告.html").write_text(template%json.dumps(view),encoding="utf8")
    (root/"综合研究报告.md").write_text("[结果](summary/groups.csv)",encoding="utf8")


class ArchiveChecks(unittest.TestCase):
    def test_positive_names(self):
        for k in ("bundles/part-003.tar.xz","bundles/case05.tar.xz","summary/costs.json","plots/case-01.svg"):
            self.assertTrue(archive.permitted(k))
        for k in ("logs/debug.csv","private/auth","../reports.html","bundles/x.tar.xz","plots/case-01.svg/new"):
            self.assertFalse(archive.permitted(k))
        with self.assertRaises(ValueError):
            archive.markdown(b"[report](not-found.csv)", archive.BASIC, "report.md")

    def test_pack_only_expected_and_verify(self):
        with TemporaryDirectory() as d:
            root=Path(d)
            generate(root)
            (root/"untracked.txt").write_bytes(b"not in release")
            zip_path=root/"r.zip"
            first=archive.build(root,zip_path)
            self.assertEqual(archive.verify(zip_path),first)
            with zipfile.ZipFile(zip_path) as z:
                self.assertNotIn("untracked.txt",z.namelist())
            self.assertEqual(first,archive.build(root,zip_path))
            with zip_path.open("ab") as f:
                f.write(b"corrupt")
            with self.assertRaisesRegex(ValueError,"ZIP digest"):
                archive.verify(zip_path)

    def test_fail_if_mismatched(self):
        with TemporaryDirectory() as d:
            root=Path(d)
            generate(root)
            table=root/"summary/groups.csv"
            table.write_bytes(table.read_bytes().replace(b"0.3",b"0.5"))
            with self.assertRaisesRegex(ValueError,"path_m"):
                archive.build(root,root/"r.zip")
            self.assertFalse((root/"r.zip").exists())
            (root/"bundles/part-001.tar.xz").write_bytes(b"changed")
            with self.assertRaisesRegex(ValueError,"evidence changed"):
                list(archive.sources(root))


if __name__=="__main__":
    unittest.main()
