"""Bundle the charts and public numeric receipts in a self-contained offline report."""
from pathlib import Path
import argparse
import base64
import json

from .figures import generate, rows, file


def build(root):
    pictures = {path.stem: "data:image/svg+xml;base64,"+base64.b64encode(path.read_bytes()).decode()
                for directory in ("figures", "architecture") for path in (root/directory).glob("*.svg")}
    summary = file(root/"metrics/evidence.json")
    assert summary["counts"]["episodes"] == 204 and summary["stable"]["cancellations"] == 995
    assert all(item["passed"] and item["disarmed"] for item in summary["gazebo"])
    climb = file(root/"jetson/climb.json")
    assert climb["successful_goals"] == 3 and climb["obstacle_motion_m"] == 0
    message = ("上升试验中，第三段首次因路径上有未知体素被拒绝。改变视角并重新建图后完成三段跟踪。"
               "两次成功的上升试验都创建了两张局部地图。墙面目标明确拒绝，墙后请求一次拒绝、一次在 8 秒后超时。"
               "两种情况下都未产生新增位移。")
    payload = dict(pics=pictures, motion=rows(root/"jetson/motion.csv").tolist(),
                   history=summary["replay"], fail=[
                       json.loads(s) for s in (root/"replay/terminals.jsonl").read_text(encoding="utf-8-sig").splitlines()])
    page = Path(__file__).with_name("report.html").read_text(encoding="utf-8")
    page = page.replace("@@CLIMB@@", message).replace("@@DATA@@",
        json.dumps(payload, separators=(",", ":"), allow_nan=False).replace("</", r"<\/"))
    (root/"reports/index.html").write_text(page, encoding="utf-8")


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("results", type=Path)
    p.add_argument("previous", type=Path, nargs="?", help="previous adaptive results for rebuilding SVGs")
    a = p.parse_args()
    if a.previous:
        generate(a.results, a.previous)
    build(a.results)
