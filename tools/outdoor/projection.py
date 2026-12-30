"""Evaluation-only SVG and JSON for one central exposure and actual judge rows.

Keep out of the inference path. The image and all projected LiDAR points come
from sensor/. The mask is separate, and never selects or creates measurements.
"""
from __future__ import annotations

import argparse
import base64
from dataclasses import dataclass
import hashlib
from html import escape
import json
import math
from pathlib import Path
import re
import unicodedata

import cv2
import numpy as np

from .judge import associate, classification
from .sensors import read_observation


def _check(condition, reason):
    if not condition:
        raise ValueError(reason)


def _png(raw, grayscale=False):
    data = cv2.imdecode(np.frombuffer(raw, np.uint8),
                        cv2.IMREAD_GRAYSCALE if grayscale else cv2.IMREAD_UNCHANGED)
    _check(raw.startswith(b"\x89PNG\r\n\x1a\n") and data is not None and
           data.shape == ((512, 512) if grayscale else (512, 512, 3)) and data.dtype == np.uint8,
           "expected original 512 x 512 PNG")
    return data


def _hash(blob):
    return hashlib.sha256(blob).hexdigest()


def _box(det):
    raw = det["box"]
    if raw is None:
        return None
    box = np.asarray(raw, dtype=float)
    _check(box.shape == (4,) and np.all(box[:2] < box[2:]) and
           np.all((box >= 0.) & (box <= 1000.)), "invalid detector rectangle")
    return box * .512


def _inside(points, box):
    if box is None:
        return np.zeros(len(points), dtype=bool)
    return np.all((points >= box[:2]) & (points < box[2:]), axis=1)


@dataclass(frozen=True)
class _Points:
    # Continuous pixel-edge coordinates for the drawing. The optical model
    # and the optional downloadable point table use pixel centers instead.
    xy: np.ndarray
    slant: np.ndarray
    scan: np.ndarray
    row: np.ndarray
    inside: np.ndarray


def _project(camera, scans, box):
    blocks = []
    for k, scan in enumerate(scans):
        uv, z = camera.project(scan.points_enu)
        visible = (z > 0.) & np.all((uv >= -.5) & (uv < 511.5), axis=1)
        xy = uv[visible] + .5
        slant = np.linalg.norm(scan.points_enu[visible] - camera.origin, axis=1)
        blocks.append((xy, slant, np.full(len(slant), k, dtype=int), np.flatnonzero(visible)))
    if not blocks:
        return _Points(np.empty((0, 2)), np.empty(0), np.empty(0, int), np.empty(0, int),
                       np.empty(0, bool))
    xy, slant, scan, row = (np.concatenate(column) for column in zip(*blocks))
    return _Points(xy, slant, scan, row, _inside(xy, box))


def _zones(points, reference):
    # 0 outside detector, 1 closer, 2 within tolerance, 3 farther, 4 unscored.
    # The mask cannot change this array.
    result = np.zeros(len(points.xy), dtype=np.uint8)
    keep = points.inside
    if reference is None:
        result[keep] = 4
    else:
        delta = points.slant[keep] - reference
        result[keep] = np.where(delta < -.5, 1, np.where(delta > .5, 3, 2))
    return result


def _stats(points, zones, select, mask):
    x, y = np.rint(points.xy[select] - .5).astype(int).T
    count = np.bincount(zones[select], minlength=5)
    dist = points.slant[select & points.inside]
    return dict(in_frame=int(select.sum()), in_box=len(dist), closer=int(count[1]),
                within_05=int(count[2]), farther=int(count[3]), no_reference=int(count[4]),
                mask_overlap_only=int(np.count_nonzero(mask[y, x])),
                median_in_box_m=float(np.median(dist)) if len(dist) else None)


def _close(a, b):
    return a is None and b is None or (a is not None and b is not None and
                                       math.isclose(a, b, rel_tol=1.e-7, abs_tol=1.e-6))


def _check_row(row, meta, det, gt, association, camera, points):
    """Fail closed on a second view or an inconsistent saved judgement."""
    mode = row["mode"]
    _check(not row.get("use_second") and row["channel"] == row["final_channel"] == meta["camera"],
           f"{mode}: not the central exposure")
    _check(row["box"] == det["box"] and row["detector"] == det["status"] and
           row["digest"] == det["digest"] and row["ledger_id"] == det["ledger_id"],
           f"{mode}: detector receipt mismatch")
    _check(_close(row["reference_m"], gt.get("surface_m")) and
           row["mask_px"] == gt["mask_repeat_pixels"], f"{mode}: reference mismatch")
    iou, coverage = association
    matched = bool(iou >= .25 and coverage >= .35 and gt.get("reference_verified")
                   and gt.get("measurable_surface") and gt.get("surface_m", 0) > 0)
    _check(_close(iou, row["iou"]) and _close(coverage, row["coverage"]) and
           matched == row["matched"] and row["detected"] == (det["box"] is not None),
           f"{mode}: inconsistent detection judgement")
    xyz, distance = row["surface_enu"], row["range_m"]
    status = row["failure"]
    _check((xyz is not None) == (distance is not None) == row["returned"] and
           row["valid"] == (matched and row["returned"]), f"{mode}: inconsistent return")
    uv = None
    raw_match = None
    if xyz is not None:
        _check(len(xyz) == 3 and np.isfinite(xyz).all() and distance > 0. and
               _close(math.dist(camera.origin, xyz), distance), f"{mode}: camera/range mismatch")
        pos, depth = camera.project(xyz)
        if depth > 0. and np.isfinite(pos).all():
            uv = pos.tolist()
            if row.get("source") == "lidar":
                found = np.flatnonzero((np.linalg.norm(points.xy - (pos + .5), axis=1) < 1.e-4)
                                       & (abs(points.slant - distance) < 1.e-5))
                if len(found):
                    raw_match = [int(points.scan[found[-1]]), int(points.row[found[-1]])]
    if row["valid"]:
        signed = distance - row["reference_m"]
        _check(_close(signed, row["signed_m"]) and _close(abs(signed), row["ae_m"]) and
               (abs(signed) <= .5) == row["hit05"] and
               status == (None if row["hit05"] else "large_error"),
               f"{mode}: inconsistent error fields")
    else:
        failure = ("no_ground_truth" if classification(gt) == "unverified" else
                   "no_box" if det["box"] is None else "wrong_box" if not matched else "no_range")
        _check(not row["hit05"] and row.get("ae_m") is None and row.get("signed_m") is None and
               status == failure, f"{mode}: invalid row must not have a scored error")
    keys = ("mode", "source", "support", "confidence", "reason", "range_m", "surface_enu",
            "center_enu", "matched", "returned", "valid", "hit05", "signed_m", "ae_m", "failure",
            "iou", "coverage", "direction_deg", "reference_m")
    return dict({k: row.get(k) for k in keys}, uv=uv, raw_scan_row=raw_match)


def _sources(paths, ids, modes):
    selected = {key: [] for key in ids}
    sources = []
    for number, path in enumerate(paths, 1):
        raw = Path(path).read_bytes()
        rows = json.loads(raw)
        _check(isinstance(rows, list), "expected a judge rows.json array")
        label = Path(path).parent.name or Path(path).stem
        sources.append(dict(number=number, label=label, sha256=_hash(raw)))
        present = set()
        seen = set()
        for index, row in enumerate(rows):
            key = row["id"]
            if key not in selected:
                continue
            present.add(key)
            if modes and row["mode"] not in modes:
                continue
            pair = (key, row["mode"])
            _check(pair not in seen, f"duplicate {pair} in score file {number}")
            seen.add(pair)
            selected[key].append((number, index, row))
        _check(set(ids) <= present, f"score file {number} missing selected id")
    for key, rows in selected.items():
        _check(rows and set(modes) <= {r["mode"] for _, _, r in rows},
               f"missing requested score for {key}")
    return sources, selected


def _read(root, key, sources, rows, focus):
    packet = root / "sensor" / key
    evaluation = root / "evaluation" / key
    camera, scans = read_observation(packet)
    files = {p.name: p.read_bytes() for p in (packet / "sensor.json", packet / "image.png",
             packet / "detector.json", evaluation / "reference.json", evaluation / "mask.png")}
    meta, det, gt = (json.loads(files[f"{k}.json"]) for k in ("sensor", "detector", "reference"))
    _check(meta["query"] == det["query"], "detector query mismatch")
    _check(all(0 <= camera.stamp_ns - s.stamp_ns <= 1_000_000_000 for s in scans),
           "scans outside the recorded 1 s window")
    _check("camera_enu" not in gt or math.dist(camera.origin, gt["camera_enu"]) <= .01,
           "measured camera and reference disagree")
    rgb = files["image.png"]
    _png(rgb)
    box = _box(det)
    points = _project(camera, scans, box)
    mask = _png(files["mask.png"], True)
    _check(np.count_nonzero(mask) == gt["mask_repeat_pixels"], "invalid reference mask")
    reference = gt.get("surface_m") if (gt.get("reference_verified") and
                                        gt.get("measurable_surface")) else None
    _check(reference is None or (math.isfinite(reference) and reference > 0.), "bad surface range")
    zones = _zones(points, reference)
    association = associate(det["box"], gt, mask)
    scores = []
    for number, index, row in rows:
        score = _check_row(row, meta, det, gt, association, camera, points)
        scores.append(dict(score, file=number, row_index=index))
    chosen = [i for i, row in enumerate(scores)
              if focus in (row["mode"], str(row["file"]) + ":" + row["mode"])] if focus else [0]
    _check(len(chosen) == 1, "focus needs one selected mode, use FILE_NUMBER:MODE to disambiguate")
    hashes = {name: _hash(data) for name, data in files.items()}
    hashes["lidar.npz"] = _hash((packet / "lidar.npz").read_bytes())
    ages = [(camera.stamp_ns - s.stamp_ns) / 1.e6 for s in scans]
    latest = points.scan == len(scans) - 1
    report = dict(schema="outdoor.projection.v1", id=key, sha256=hashes,
                  camera=dict(name=camera.name, channel=meta["camera"], time_ns=str(camera.stamp_ns),
                              origin_enu=camera.origin.tolist(), K=camera.K.tolist(),
                              optical_to_enu=camera.optical_to_enu.tolist(), size_px=[512, 512]),
                  detector=dict(box=det["box"], status=det["status"], digest=det["digest"],
                                ledger_id=det["ledger_id"], query=det["query"]),
                  reference=dict(category=classification(gt), surface_m=reference,
                                 mask_px=gt["mask_repeat_pixels"], tight_px=gt.get("tight_px")),
                  scans=[dict(index=k, time_ns=str(scan.stamp_ns), age_ms=ages[k],
                              n=len(scan.points_enu), origin_enu=scan.origin.tolist())
                         for k, scan in enumerate(scans)],
                  latest_fresh=bool(ages and ages[-1] <= 200.),
                  latest=_stats(points, zones, latest, mask),
                  window=_stats(points, zones, np.ones(len(points.scan), bool), mask),
                  score_files=sources, scores=scores, focus_index=chosen[0],
                  coordinates="u,v are pixel centers. Draw at u+0.5,v+0.5 in [0,512).",
                  layers="raw returns, newest included in window, no deduplication or interpolation")
    return report, rgb, files["mask.png"], points, zones, box


_INK, _MUTED, _PAPER = "#142638", "#516478", "#f0f4f7"
_CYAN, _ORANGE, _GREEN, _VIOLET = "#36dcff", "#ffb447", "#54f1af", "#f3a4ff"
_POINT_COLORS = ("#e0eaf5", _ORANGE, _GREEN, _VIOLET, "#ffffff")
_OUTCOMES = {
    None: ("命中 ±0.50 m", "Hit ±0.50 m", "#087558"),
    "large_error": ("超差", "Outside tolerance", "#ad4b15"),
    "no_box": ("无检测框", "No detection", "#596675"),
    "wrong_box": ("误识别", "Wrong box", "#b52e4a"),
    "no_range": ("拒测", "No range", "#596675"),
    "no_ground_truth": ("参考未核验", "Unverified", "#596675"),
}


def _number(value, digits=2, signed=False):
    if value is None:
        return "—"
    return format(value, ("+" if signed else "") + f".{digits}f")


def _short(value, width, size):
    text = " ".join(str(value).split())
    used = 0.
    for i, character in enumerate(text):
        used += size * (1.02 if unicodedata.east_asian_width(character) in "WF" else
                        .88 if character in "WMO@%" else .69)
        if used > width - size:
            return text[:i] + "…"
    return text


def _glyphs(xy, zones, factor=1.):
    """Batch vector glyphs by class. The neutral field is always painted first."""
    groups = []
    for zone in (0, 4, 3, 1, 2):
        p = xy[zones == zone]
        if not len(p):
            continue
        color = _POINT_COLORS[zone]
        r = (1.0 if zone == 0 else 2.5) * factor
        if zone == 1:  # upward triangle
            d = "".join(f"M{x:.2f} {y-r:.2f}l{r:.2f} {2*r:.2f}h{-2*r:.2f}z" for x, y in p)
            style = f'fill="{color}"'
        elif zone == 3:  # diamond
            d = "".join(f"M{x:.2f} {y-r:.2f}l{r:.2f} {r:.2f} {-r:.2f} {r:.2f} {-r:.2f} {-r:.2f}z"
                        for x, y in p)
            style = f'fill="{color}"'
        else:
            d = "".join(f"M{x:.2f} {y:.2f}h.02" for x, y in p)
            style = f'fill="none" stroke="{color}" stroke-linecap="round" stroke-width="{2*r:.2f}"'
        groups.append(f'<path data-zone="{zone}" {style} opacity="{.45 if zone == 0 else .95}" d="{d}"/>')
    return "".join(groups)


def _crop(box):
    if box is None:
        return 0, 0, 512
    center = .5 * (box[:2] + box[2:])
    span = min(512, max(48, math.ceil(1.55 * max(box[2:] - box[:2]))))
    x, y = np.clip(np.rint(center - .5 * span), 0, 512 - span).astype(int)
    return int(x), int(y), int(span)


class _Page:
    def __init__(self, report, lang):
        self.report = report
        self.zh = lang == "zh"
        self.table_y = 1536
        self.bottom = self.table_y + 88 + 48 * len(report["scores"])
        self.height = self.bottom + 68 + 24 * len(report["score_files"])
        self.lines = [
            '<svg xmlns="http://www.w3.org/2000/svg" xmlns:xlink="http://www.w3.org/1999/xlink"'
            f' width="1800" height="{self.height}" viewBox="0 0 1800 {self.height}"'
            ' font-family="Segoe UI, Microsoft YaHei, Noto Sans CJK SC, Arial, sans-serif">',
            f'<title>{escape(report["id"])} · RGB / LiDAR</title>']
        self.rect(0, 0, 1800, self.height, _PAPER)

    def t(self, zh, en):
        return zh if self.zh else en

    def text(self, x, y, value, size=16, color=_INK, weight=400, width=None, right=False):
        if width:
            value = _short(value, width, size)
        content = escape(str(value))
        align = "end" if right else "start"
        self.lines.append(f'<text x="{x}" y="{y}" text-anchor="{align}" font-size="{size}" '
                          f'font-weight="{weight}" fill="{color}">{content}</text>')

    def rect(self, x, y, w, h, color, radius=0):
        self.lines.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="{radius}" '
                          f'fill="{color}"/>')

    def assets(self, raw, mask, points, zones):
        self.lines.append("<defs>")
        for key, data in (("raw", raw), ("mask", mask)):
            encoded = base64.b64encode(data).decode("ascii")
            self.lines.append(f'<image id="{key}" width="512" height="512" '
                              f'xlink:href="data:image/png;base64,{encoded}"/>')
        latest = points.scan == len(self.report["scans"]) - 1
        for name, selected in (("history", ~latest), ("latest", latest)):
            self.lines.extend((f'<g id="{name}">', _glyphs(points.xy[selected], zones[selected]), "</g>"))
        self.lines.append("</defs>")

    def header(self):
        camera = self.report["camera"]
        self.text(38, 31, "OUTDOOR   /   RGB + LiDAR", 15, "#096e81", 700)
        self.text(36, 73, self.t("激光投影与测距核验", "LiDAR projection and range review"), 34, _INK, 700)
        self.text(38, 101, self.t("同一中心曝光 · 原始传感器与判分记录",
                                  "One central exposure · recorded observations and scores"), 17, _MUTED)
        self.text(1764, 46, self.report["id"], 24, _INK, 650, 720, right=True)
        self.text(1764, 75, f'{camera["name"]}   /   512 × 512   /   {camera["time_ns"]} ns',
                  17, _MUTED, right=True)
        self.text(1764, 102, self.t("图像坐标以左上为原点，向右为 u，向下为 v，单位 px",
                                    "Image edges in px · origin top left · u right, v down"),
                  15, _MUTED, right=True)

    def panel(self, panel, title, subtitle, foot, *, box=None, cloud=None, zoom=None, marker=None,
              notice=None):
        x = 36 + (panel - 1) % 3 * 584
        y = 122 + (panel - 1) // 3 * 662
        self.rect(x, y, 560, 644, "#ffffff", 12)
        self.text(x + 20, y + 27, f"{panel:02}", 18, "#08768a", 700)
        self.text(x + 58, y + 27, title, 20, _INK, 700, 480)
        self.text(x + 32, y + 50, subtitle, 15, _MUTED, width=510)
        left, top, span = zoom or (0, 0, 512)
        s = span / 512.
        self.lines.append(f'<svg id="panel-{panel}" x="{x+32}" y="{y+61}" width="512" height="512" '
                          f'viewBox="{left} {top} {span} {span}" overflow="hidden">')
        self.lines.append('<use xlink:href="#mask"/>' if panel == 3 else '<use xlink:href="#raw"/>')
        if cloud is not None:
            self.lines.append('<rect width="512" height="512" fill="#071420" opacity=".56"/>')
            if isinstance(cloud, str):
                if cloud == "window":
                    self.lines.append('<use xlink:href="#history" opacity=".76"/>')
                self.lines.append('<use xlink:href="#latest"/>')
            else:
                self.lines.append(_glyphs(*cloud, factor=min(1., 1.6 * s)))
        if box is not None:
            a, b, c, d = box
            for color, w in (("#081828", 5.), (_CYAN, 2.5)):
                self.lines.append(f'<rect x="{a:.3f}" y="{b:.3f}" width="{c-a:.3f}" height="{d-b:.3f}" '
                                  f'fill="none" stroke="{color}" stroke-width="{w*s:.3f}"/>')
        if marker is not None:
            u, v = marker
            for color, w in (("#001421", 6.), ("white", 3.)):
                self.lines.append(f'<circle cx="{u:.3f}" cy="{v:.3f}" r="{10*s:.3f}" '
                                  f'fill="none" stroke="{color}" stroke-width="{w*s:.3f}"/>')
        self.lines.append("</svg>")
        if notice:
            self.rect(x + 64, y + 293, 448, 48, "#142638", 6)
            self.text(x + 84, y + 324, notice, 18, "#ffffff", 600, 410)
        for k in range(5):
            self.text(x + 32 + k*128, y + 591, left + round(span*k/4.), 12, _MUTED, right=k == 4)
            self.text(x + 27, y + 65 + k*128, top + round(span*k/4.), 12, _MUTED, right=True)
        self.text(x + 32, y + 617, foot[0], 16, _INK, 600, 510)
        self.text(x + 32, y + 637, foot[1], 14, _MUTED, width=510)

    def panels(self, points, zones, box):
        r = self.report
        det, ref = r["detector"], r["reference"]
        cam = r["camera"]
        pos = ", ".join(f"{a:.3f}" for a in cam["origin_enu"])
        self.panel(1, self.t("原始彩色图", "Original RGB"),
                   self.t("原始 PNG，未加叠层", "Original PNG, no overlay"),
                   (f"ENU   ({pos}) m", "fx = fy = 256 px    ·    cx = cy = 255.5 px"))
        coords = "—" if box is None else ", ".join(f"{v:.1f}" for v in box)
        self.panel(2, self.t("视觉模型检测框", "Detector rectangle"),
                   f'VLM   /   {det["status"]}',
                   (f"xyxy   [{coords}] px", self.t("查询  ", "Query  ") + det["query"]), box=box,
                   notice=self.t("未返回检测框", "No box reported") if box is None else None)
        self.panel(3, self.t("独立参考掩码", "Independent reference mask"),
                   self.t("评估专用 · 不参与感知或投影筛选", "Evaluation only · no filtering of the cloud"),
                   (f'{ref["category"]}   ·   {ref["mask_px"]:,} px   ·   '
                    + self.t("表面斜距 ", "Surface ") + _number(ref["surface_m"], 3) + " m",
                    self.t("窗口内投到白区的回波 ", "Window projections on mask ")
                    + str(r["window"]["mask_overlap_only"]) +
                    self.t("  ·  仅表示二维重合", "  ·  2D overlap only")))
        n = len(r["scans"])
        for panel, key in ((4, "latest"), (5, "window")):
            stat = r[key]
            full = key == "window"
            header = (self.t("多帧激光叠加", "LiDAR scan window") if full else
                      self.t("最新单帧激光", "Latest LiDAR scan"))
            if full:
                timing = f'{n} ' + self.t("帧，含最新帧", "scans including latest")
                if n:
                    timing += self.t("  ·  帧龄 ", "  ·  ages ") + \
                              f'{r["scans"][-1]["age_ms"]:.1f} – {r["scans"][0]["age_ms"]:.1f} ms'
            else:
                timing = self.t("无扫描", "No scan")
                if n:
                    timing = (self.t("帧龄 ", "Age ") + f'{r["scans"][-1]["age_ms"]:.1f} ms   ·   '
                              + (self.t("时效合格", "Fresh") if r["latest_fresh"] else
                                 self.t("已过期，仅显示原始记录", "Stale · diagnostic only")))
            line1 = (self.t("画面内 ", "In frame ") + f'{stat["in_frame"]:,}   ·   '
                     + self.t("框内 ", "In box ") + f'{stat["in_box"]:,}   ·   '
                     + self.t("中位斜距 ", "Median ") + _number(stat["median_in_box_m"]) + " m")
            line2 = (self.t("前方 ", "Closer ") + str(stat["closer"]) + self.t("    同距 ", "    Within ")
                     + str(stat["within_05"]) + self.t("    后方 ", "    Farther ") + str(stat["farther"]))
            if ref["surface_m"] is None:
                line2 = self.t("无可靠表面参考，框内回波不分层", "No verified surface range · no depth classes")
            notice = None
            if not stat["in_frame"]:
                notice = self.t("没有画面内实测回波", "No measured returns in frame")
            elif box is not None and not stat["in_box"]:
                line2 = self.t("框内无激光回波支撑", "No LiDAR support inside the box")
            self.panel(panel, header, timing, (line1, line2), box=box, cloud=key, notice=notice)
        row = r["scores"][r["focus_index"]]
        crop = _crop(box)
        left, top, span = crop
        region = np.array([left, top, left + span, top + span])
        keep = _inside(points.xy, region)
        marker = np.array(row["uv"]) + .5 if row["uv"] is not None else None
        marker_visible = marker is not None and bool(_inside(marker[None, :], region)[0])
        status = _OUTCOMES[row["failure"]][0 if self.zh else 1]
        sub = self.t("白圈为判分输出点的投影", "White ring · projected reported point") if marker_visible else (
            self.t("输出点不在本裁剪区域", "Output outside crop") if row["returned"] else
            self.t("没有测距输出", "No range reported"))
        title = self.t("局部核验", "Detail") + f'    {row["mode"]}   ·   {512./span:.1f}×'
        self.panel(6, title, sub, (f'{status}   ·   {_number(row["range_m"],3)} m',
                   self.t("叠加窗口原始回波，未进行插值或补点", "Recorded window returns · no interpolation")),
                   box=box, cloud=(points.xy[keep], zones[keep]), zoom=crop,
                   marker=marker if marker_visible else None)
        r["detail"] = dict(crop_xywh=[left, top, span, span], marker_visible=marker_visible)


    def legend(self):
        self.rect(36, 1444, 1728, 73, _INK, 10)
        self.text(55, 1472, self.t("框内回波相对参考表面的斜距差 Δ", "In-box return range minus reference Δ"),
                  17, "#ffffff", 600, 475)
        self.text(55, 1499, self.t("原始计数保留多帧重复点", "Counts include repeated returns"),
                  15, "#cad9e5", width=460)
        for x, zone, title, value in (
                (570, 1, self.t("前方", "Closer"), "Δ < −0.50 m"),
                (807, 2, self.t("同距", "Within tolerance"), "|Δ| ≤ 0.50 m"),
                (1065, 3, self.t("后方", "Farther"), "Δ > +0.50 m"),
                (1295, 4, self.t("白色回波", "White points"), self.t("框外或无参考", "Outside / no reference"))):
            self.lines.append(_glyphs(np.array([[x, 1480.]]), np.array([zone]), factor=2.6))
            self.text(x + 18, 1472, title, 17, "#ffffff", 600)
            self.text(x + 18, 1499, value, 15, "#cad9e5")
        self.lines.append(f'<rect x="1549" y="1468" width="27" height="22" fill="none" '
                          f'stroke="{_CYAN}" stroke-width="3"/>')
        self.text(1590, 1486, self.t("检测框", "VLM box"), 17, "#ffffff", 600)

    def scores(self):
        rows = self.report["scores"]
        top = self.table_y
        self.rect(36, top, 1728, self.bottom - top, "#ffffff", 10)
        self.text(54, top + 30, self.t("实际判分结果", "Recorded judgements"), 21, _INK, 700)
        self.text(1744, top + 30, self.t("误差为输出减参考，误识别与拒测不计距离误差",
                                        "Signed error = reported − reference · wrong boxes and abstentions unscored"),
                  15, _MUTED, width=1140, right=True)
        self.rect(36, top + 44, 1728, 42, "#e0e9f0")
        x = (56, 240, 538, 684, 827, 961, 1075, 1190, 1222)
        headers = (self.t("文件 / 方法", "File / mode"), self.t("判定", "Outcome"),
                   self.t("输出 m", "Range m"), self.t("参考 m", "Ref m"),
                   self.t("误差 m", "Signed m"), self.t("绝对误差 m", "Abs m"),
                   self.t("支持数", "Support"), self.t("置信度", "Conf."),
                   self.t("来源 / 返回原因", "Source / reason"))
        for j, heading in enumerate(headers):
            self.text(x[j], top + 71, heading, 16, _INK, 650, right=2 <= j <= 7)
        for i, row in enumerate(rows):
            y = top + 87 + i * 48
            chosen = i == self.report["focus_index"]
            if chosen or i % 2:
                self.rect(36, y, 1728, 47, "#e4f5f7" if chosen else "#f5f8fa")
            if chosen:
                self.rect(36, y, 5, 47, "#08768a")
            status = _OUTCOMES[row["failure"]]
            self.text(x[0], y + 30, f'{row["file"]:02}  /  {row["mode"]}', 17, _INK, 650, 177)
            self.text(x[1], y + 30, status[0 if self.zh else 1], 16, status[2], 650, 220)
            values = (_number(row["range_m"], 3), _number(row["reference_m"], 3),
                      _number(row["signed_m"], 3, True), _number(row["ae_m"], 3),
                      _number(row["support"], 0), _number(row["confidence"], 2))
            for j, value in enumerate(values, 2):
                self.text(x[j], y + 30, value, 17, status[2] if j == 4 else _INK,
                          600 if j == 4 else 400, right=True)
            comment = "  /  ".join(filter(None, (row["source"], row["reason"]))) or "—"
            self.text(x[8], y + 29, comment, 15, _MUTED, width=523)
        self.text(38, self.bottom + 27,
                  self.t("浅色高亮行为局部核验方法。误差阈值按判分文件，表中数值四舍五入。",
                         "Highlighted row is the detail view. Judgements use unrounded values."),
                  15, _MUTED)
        for i, file in enumerate(self.report["score_files"]):
            label = f'{file["number"]:02}   {file["label"]}    /    SHA-256  {file["sha256"]}'
            self.text(38, self.bottom + 53 + i * 24, label, 14, _MUTED, width=1710)

    def draw(self, raw, mask, points, zones, box):
        self.assets(raw, mask, points, zones)
        self.header()
        self.panels(points, zones, box)
        self.legend()
        self.scores()
        self.lines.append("</svg>")
        return "\n".join(self.lines).encode("utf-8")


def _json(path, data):
    path.write_bytes(json.dumps(data, ensure_ascii=False, separators=(",", ":"),
                                allow_nan=False).encode("utf-8") + b"\n")


def _layers(path, key, points, zones):
    # Row and scan are zero-based indices into the unmodified sK arrays.
    rows = [[int(s), int(k), round(float(x-.5), 3), round(float(y-.5), 3),
             round(float(d), 4), int(z)] for s, k, (x, y), d, z in
            zip(points.scan, points.row, points.xy, points.slant, zones)]
    _json(path, dict(id=key, columns=["scan", "row", "u", "v", "slant_m", "zone"],
                     zones=["outside", "closer", "within_05", "farther", "no_reference"], data=rows))


def run(root, out, rows, ids, modes=(), focus=None, lang="zh", points=False):
    """Export original central observations paired to one or more judge tables."""
    root, out = Path(root), Path(out)
    _check(lang in ("zh", "en"), "language must be zh or en")
    _check(ids and len(set(ids)) == len(ids) and
           all(re.fullmatch(r"[a-zA-Z0-9][a-zA-Z0-9_.-]{0,127}", i) for i in ids),
           "supply unique observation identifiers")
    destination = out.resolve()
    _check(all((root / name).resolve() not in (destination, *destination.parents)
               for name in ("sensor", "evaluation")), "do not write into source evidence")
    protected = {Path(path).resolve() for path in rows}
    _check(not any((destination / (key + suffix)).resolve() in protected
                   for key in ids for suffix in (".json", ".points.json", ".svg")),
           "a report would replace a judge file")
    sources, selected = _sources(rows, ids, modes)
    written = []
    for key in ids:
        report, raw, mask, returns, zones, box = _read(root, key, sources, selected[key], focus)
        page = _Page(report, lang)
        svg = page.draw(raw, mask, returns, zones, box)
        out.mkdir(exist_ok=True, parents=True)
        filename = out / f"{key}.svg"
        filename.write_bytes(svg)
        report["svg_sha256"] = _hash(svg)
        if points:
            path = out / f"{key}.points.json"
            _layers(path, key, returns, zones)
            report["points_file"] = path.name
            report["points_sha256"] = _hash(path.read_bytes())
        _json(out / f"{key}.json", report)
        written.append(filename)
    return written


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path, help="capture root with sensor/ and evaluation/")
    parser.add_argument("out", type=Path, help="report directory, separate from raw evidence")
    parser.add_argument("rows", nargs="+", type=Path, help="one or more central judge rows.json files")
    parser.add_argument("--id", dest="ids", action="append", required=True, help="repeat per exposure")
    parser.add_argument("--mode", dest="modes", action="append", default=[], help="repeat to filter methods")
    parser.add_argument("--focus", help="detail mode, optionally qualified as FILE_NUMBER:MODE")
    parser.add_argument("--lang", choices=("zh", "en"), default="zh")
    parser.add_argument("--points", action="store_true", help="also export interactive point layers")
    for path in run(**vars(parser.parse_args(argv))):
        print(path)


if __name__ == "__main__":
    main()
