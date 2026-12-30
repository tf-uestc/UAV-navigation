"""Read-only D-only native-depth and LiDAR consistency diagnostic.

Never reads annotations, changes a decision, publishes a point or writes a
file. The input tree and the original detector/measurement bytes are sealed.
"""
import argparse
from collections import Counter, defaultdict
from dataclasses import asdict
from hashlib import sha256
import json
from pathlib import Path
from zipfile import BadZipFile
import zlib

import cv2
import numpy as np

from navigation_core.outdoor import near_backup
from navigation_core.outdoor.contracts import CameraModel, Estimate, TargetView
from . import _near_segments as geo
from . import sensors, triview_replay as frozen
from .near_warp_replay import _depth
from .single_replay import _encode, _estimate, _need, _read, _sha


_MIN = 8


def _events(counts, key, values, labels):
    if len(values):
        for i, n in enumerate(np.bincount(values, minlength=len(labels))):
            if n:
                counts[key+labels[i]] += int(n)


def _status(n):
    return "none" if n == 0 else ("insufficient" if n < _MIN else "available")


def _distribution(values):
    stats = dict(n=len(values), status=_status(len(values)))
    if len(values) >= _MIN:
        stats.update(median_mm=round(float(np.median(values))*1000., 3),
                     p90_abs_mm=round(float(np.percentile(np.abs(values), 90.))*1000., 3))
    return stats


def _native(folder, cam, box, meta):
    if box is not None:
        # Reuse the existing native decoder and exposure checks exactly.
        return _depth(folder, TargetView(cam, box, ()))
    # Unboxed observations are a separate background stratum. Do not
    # manufacture a detector window for them.
    stamp = meta.get("depth_ns")
    if (type(stamp) is not int or not meta["first_ns"] <= stamp <= meta["last_ns"] or
            abs(stamp-cam.stamp_ns) > 20_000_000):
        return None, "invalid_depth_clock"
    try:
        raw = sensors.native_depth(folder)
        camera = CameraModel(stamp, 256, 256, sensors.K256, cam.origin, cam.optical_to_enu, cam.name)
        return (camera, raw.astype(np.float32)), None
    except (BadZipFile, KeyError, EOFError, OSError, ValueError, TypeError, zlib.error):
        return None, "invalid_depth"


def _record(folder, old):
    meta = _read(folder/"sensor.json")
    detected = _read(folder/"consensus.json")
    cam, scans = sensors.read_observation(folder)
    _need(len(scans) == 5, "incomplete station")
    digest = _sha((folder/"sensor.json").read_bytes()+(folder/"consensus.json").read_bytes())
    doc = _read(old)
    _need(doc["identity"] == digest and [r["mode"] for r in doc["estimates"]] == ["F4", "F4N"],
          "unpaired original")
    f4, extended = doc["estimates"]
    box = detected["box"]
    for r in (f4, extended):
        _need(r["id"] == folder.name and r["box"] == box and r["stamp_ns"] == cam.stamp_ns and
              r["receipt"] == "consensus.json" and r["camera"] == meta["camera"]
              and r["nscans"] == len(scans), "inconsistent observation")
    source, err = _native(folder, cam, box, meta)
    base = Estimate(**_estimate(f4))
    if box is None:
        _need(base.surface_enu is None and _encode(_estimate(f4)) == _encode(_estimate(extended)),
              "unpaired no-box result")
        return cam, scans, None, source, err, "unboxed", "no_box"
    view = TargetView(cam, box, scans)
    _need(_encode(extended["base_estimate"]) == _encode(_estimate(f4)), "changed F4 baseline")
    result = base
    if base.surface_enu is None and source is not None:
        result = near_backup.supplement(base, view, source)
    _need(_encode(asdict(result)) == _encode(_estimate(extended)), "F4N replay differs")
    _need((extended["range_m"] is None if result.surface_enu is None
           else abs(result.range_m(cam)-extended["range_m"]) < 1.e-8), "changed F4N slant")
    if base.surface_enu is not None:
        cohort, reason = "preserved", "preserved"
    else:
        reason = ("invalid_depth" if err else "accepted" if result.surface_enu is not None
                  else result.reason.rsplit("|near_depth:", 1)[-1])
        cohort = "conflict" if reason == "near_lidar_conflict" else "other_trigger"
    data = None if source is None else (source.camera, source.depth_m)
    return cam, scans, view, data, err, cohort, reason


def _component(region, label, obs, raw_rows, laser, s):
    """Reconstruct the exact old veto, including its all-echo pixel policy."""
    patch = region.labels == label
    target = patch & region.inside
    inside = cv2.erode(patch.astype(np.uint8), np.ones((3, 3), np.uint8),
                       borderType=cv2.BORDER_CONSTANT, borderValue=0).astype(bool) & target
    count, veto = near_backup._corroborate(region, inside, laser)
    _need(veto, "missing original conflict")
    v, u, distance = laser
    error = abs(distance-region.slant[v, u])
    agree = inside[v, u] & (error <= .055+.028*region.slant[v, u])
    opposed = inside[v, u] & (error > .14+.045*region.slant[v, u])
    pixel = v*region.u.shape[1]+u
    bad = np.unique(pixel[opposed])
    good = np.setdiff1d(pixel[agree], bad)
    core = region.core[v, u]
    core_bad = np.unique(pixel[opposed & core])
    core_good = np.setdiff1d(pixel[agree & core], bad)
    _need((len(good) if len(core_good) else 0) == count and
          (len(core_bad) >= max(1, .1*len(core_good)) or len(bad) >= max(2, .2*len(good))),
          "pixel conflict arithmetic")
    stats = Counter(components=1, raw_conflicts=int(opposed.sum()), opposed_pixels=len(bad),
                    agreement_pixels=len(good), core_opposed=len(core_bad), core_agree=len(core_good),
                    conflicting_and_agreeing=len(np.intersect1d(bad, pixel[agree])))
    spill = int((patch & ~region.inside).sum())/max(1, int((~region.inside).sum()))
    if spill > .25:
        stats["also_excessive_spill"] += 1
    # A conflict can precede later rejection. Check only unconditional
    # necessary conditions; never call a weaker variant to obtain a point.
    members = np.zeros_like(s.z, bool)
    members[region.v[inside], region.u[inside]] = True
    support = np.zeros_like(s.z, bool)
    support[region.v[patch], region.u[patch]] = True
    lookup = np.full(len(obs.valid_raw), -1)
    lookup[obs.row] = np.arange(len(obs.row))
    raw = raw_rows[opposed]
    labels = []
    for row in raw:
        j = lookup[row]
        if not obs.valid_raw[row]:
            labels.append("outside_laser_range")
        elif j < 0:
            labels.append("same_beam_behind_first")
        elif not obs.nearest[j]:
            labels.append("same_pixel_behind_first")
        elif not obs.aligned:
            labels.append("timing")
        elif obs.kind[j] < geo.PLANE:
            labels.append("unknown_"+geo.SURFACES[obs.kind[j]])
        else:
            outcome = geo.COMPARISONS[obs.comparison[j]]
            if outcome == "crossed":
                x, y = np.floor(obs.hits.pixel[j]+.5).astype(int)
                outcome = ("through_candidate" if members[y, x] else
                           "through_component_margin" if support[y, x] else "through_other")
                stats[outcome+"_"+geo.SURFACES[obs.hit_kind[j]]] += 1
                if (obs.dz[j] > 0.) != (obs.dr[j] > 0.):
                    stats["inconsistent_signed_residual"] += 1
            labels.append(outcome)
    far = np.flatnonzero(np.asarray(labels) == "far_unverified")
    bypass = geo.cannot_reach(s, obs, support, lookup[raw[far]])
    for i in far[bypass]:
        labels[i] = "outside_candidate_prism"
    stats.update("row_"+key for key in labels)
    stats["components_with_through_candidate"] += int("through_candidate" in labels)
    stats["components_with_laser_before"] += int("laser_before" in labels)
    stats["components_with_certified_bypass"] += int("outside_candidate_prism" in labels)
    stats["components_without_confirmed_contradiction"] += int(
        not set(labels).intersection(("through_candidate", "laser_before", "through_other")))
    _need(len(raw) == len(labels), "missing conflict rows")
    return stats


def _legacy(view, camera, depth, s, obs):
    """Inspect every component reaching the original F4N conflict test."""
    packet = TargetView(camera, view.box, (), depth)
    r, _ = near_backup._region(packet)
    result = Counter()
    if r is None:
        return result
    counts = np.bincount(r.labels[r.core])
    ids = sorted((i for i in np.flatnonzero(counts >= 9) if i), key=lambda i: -counts[i])
    if len(ids) > 15:
        return result
    laser = near_backup._laser(view, packet, r)
    if laser is None:
        return result
    xy, z = camera.project(view.scans[-1].points_enu)
    offset = xy-[r.u[0, 0], r.v[0, 0]]
    raw = np.flatnonzero((z > 0.) & (offset >= -.5).all(axis=1)
                         & (offset < np.array(r.u.shape[::-1])-.5).all(axis=1))
    _need(len(raw) == len(laser[0]), "unregistered rows")
    for label in ids:
        _, reason = near_backup._assess(r, label, laser, camera)
        if reason == "near_lidar_conflict":
            result.update(_component(r, label, obs, raw, laser, s))
    if result:
        _need(sum(v for k, v in result.items() if k.startswith("row_")) == result["raw_conflicts"],
              "unclassified conflict")
    return result


def _cells(obs, which):
    if which == "through":
        ids = (obs.segment_class == 6) & (obs.hit_zone <= 1)
        points = np.floor(obs.hits.pixel[ids]+.5).astype(int)
    else:
        points = obs.pixels[(obs.comparison == 5) & (obs.zones <= 1)]
    return set((points[:, 0]//4+64*(points[:, 1]//4)).tolist())


def _repeat(s, camera, photo, scans, box, latest):
    counts = Counter()
    agreements = {k: Counter() for k in ("through", "before")}
    for scan in scans[:-1]:
        if np.linalg.norm(scan.origin-scans[-1].origin) > .02:
            counts["changed_origin"] += 1
            continue
        old = geo.observe(s, camera, photo, scan, box, history=True)
        if not old.aligned:
            counts["history_clock_unknown"] += 1
            continue
        age = "recent" if old.age_ms <= 200. else "older"
        counts[age+"_sweeps"] += 1
        counts[age+"_empty"] += int(not len(old.row))
        for name, cells in agreements.items():
            old_cells = _cells(old, name)
            counts[age+"_"+name+"_cells"] += len(old_cells)
            cells.update(old_cells)
    for name, cells in agreements.items():
        direct = _cells(latest, name)
        counts[name+"_current_cells"] += len(direct)
        counts[name+"_also_in_two_history"] += sum(cells[k] >= 2 for k in direct)
    return counts


def _controls(s, obs):
    """Signed normal residuals on one common set of measured planar samples.

    All perturbations are fixed in advance. No optimisation, calibration
    update or recomputed decision is allowed from these values.
    """
    slant = np.linalg.norm(obs.end, axis=1)
    ids = np.flatnonzero(obs.nearest & (obs.kind == geo.PLANE)
                        & np.isin(obs.comparison, (3, 4, 5, 6, 7)) & (slant >= .30) & (slant <= 3.))
    if not len(ids):
        return ids, {}
    nominal = obs.end[ids]
    x, y = obs.pixels[ids].T
    z = s.z[y, x]
    normal = s.normal[y, x]
    common = np.ones(len(ids), bool)
    variants = dict(nominal=nominal)
    for sign, side in ((-1., "minus"), (1., "plus")):
        for i, axis in enumerate("xyz"):
            direction = np.eye(3)[i]*sign
            variants["offset_"+axis+"_"+side] = nominal+.005*direction
            r, _ = cv2.Rodrigues(np.deg2rad(.25)*direction)
            variants["rotate_"+axis+"_"+side] = nominal @ r.T
            if i < 2:
                changed = nominal.copy()
                changed[:, i] += sign*.5*nominal[:, 2]/s.k[i, i]
                variants["half_pixel_"+axis+"_"+side] = changed
    errors = {}
    for name, points in variants.items():
        uv = np.floor(geo.project(points, s.k)+.5).astype(int)
        common &= (uv >= 0).all(axis=1) & (uv < 256).all(axis=1)
        u, v = uv.clip(0, 255).T
        local = s.normal[v, u]
        common &= ((s.kind[v, u] == geo.PLANE) & (abs(s.z[v, u]-z) <= .05+.05*z)
                   & (np.sum(local*normal, axis=1) >= .98))
        direction = np.column_stack(((u-s.k[0, 2])/s.k[0, 0],
                                     (v-s.k[1, 2])/s.k[1, 1], np.ones(len(u))))
        errors[name] = np.sum((points-direction*s.z[v, u, None])*local, axis=1)
        if name == "nominal":
            errors["slant_as_z"] = np.sum((points-direction*s.slant[v, u, None])*local, axis=1)
    return ids[common], {k: v[common] for k, v in errors.items()}


class _Band:
    def __init__(self):
        self.stats = Counter()
        self.signed = defaultdict(list)

    def add(self, obs, region):
        direct = obs.nearest & (obs.zones == region)
        # Keep endpoints and crossings separate. A ray ending outside the
        # image can still pass through the measured surface of this region.
        traversed = obs.hit_zone == region
        c = self.stats
        c["no_projected_beams"] += int(not direct.any())
        c["first_pixels"] += int(direct.sum())
        c["through"] += int(((obs.segment_class == 6) & traversed).sum())
        c["hit_unknown"] += int((np.isin(obs.segment_class, (1, 2, 3, 4, 7)) & traversed).sum())
        _events(c, "surface_", obs.kind[direct], geo.SURFACES)
        _events(c, "direct_", obs.comparison[direct], geo.COMPARISONS)
        usable = direct & np.isin(obs.comparison, (3, 4, 5, 6, 7))
        planar = usable & (obs.kind == geo.PLANE)
        c["no_comparable_beams"] += int(not usable.any())
        c["no_plane"] += int(not planar.any())
        c["few_plane"] += int(0 < planar.sum() < _MIN)
        # All residual summaries use independent camera pixels. Report
        # sample counts below eight without estimating a distribution.
        for name, values in (("dz", obs.dz), ("slant", obs.dr), ("normal", obs.perpendicular)):
            self.signed[name].extend(values[planar])
        self.signed["relief_dz"].extend(obs.dz[usable & (obs.kind == geo.RELIEF)])

    def result(self):
        return dict(counts=dict(self.stats), plane=_status(len(self.signed["normal"])),
                    errors={k: _distribution(v) for k, v in self.signed.items()})


class _Group:
    def __init__(self, unboxed):
        self.c = Counter()
        self.legacy = Counter()
        self.history = Counter()
        self.age = defaultdict(Counter)
        self.region = {i: _Band() for i in ([4] if unboxed else range(4))}

    def add(self, cam, scans, view, data, err, reason, calibration):
        c = self.c
        c["stations"] += 1
        c["reason_"+reason] += 1
        if err:
            c["bad_depth_or_clock"] += 1
            return
        camera, raw = data
        box = view.box if view else None
        s = geo.surface(camera, raw)
        latest = geo.observe(s, camera, cam.stamp_ns, scans[-1], box)
        c["valid_packets"] += 1
        c["invalid_pair_time"] += int(not latest.aligned)
        c["depth_earlier_than_rgb"] += int(camera.stamp_ns < cam.stamp_ns)
        c["depth_later_than_rgb"] += int(camera.stamp_ns > cam.stamp_ns)
        c["no_near_pixels"] += int(not np.any(s.slant))
        c["no_near_quads"] += int(not s.bounds)
        # Censoring totals only. Invalid values were already erased in
        # surface() and never participate in any geometric comparison.
        finite = np.isfinite(raw)
        c["native_nonfinite"] += int((~finite).sum())
        c["native_too_close"] += int((finite & (raw < .30)).sum())
        c["native_too_far"] += int((finite & (raw > 3.)).sum())
        c["native_in_band"] += int((s.slant > 0.).sum())
        c["first_beams"] += len(latest.row)
        c["no_first_beams"] += int(not len(latest.row))
        c["invalid_beams"] += int((~latest.valid_raw).sum())
        c["extra_echoes"] += int(latest.valid_raw.sum()-len(latest.row))
        c["compared_native_pixels"] += int(latest.nearest.sum())
        c["traversed_cells"] += latest.hits.tested_cells
        _events(c, "path_", latest.segment_class, geo.SEGMENTS)
        age = ("invalid" if not latest.aligned else "0_50" if latest.age_ms <= 50.
               else "50_100" if latest.age_ms <= 100. else "100_200")
        clock = self.age[age]
        clock["stations"] += 1
        for label in ("same_surface", "laser_before", "far_unverified", "crossed"):
            clock[label] += int((latest.comparison == geo.COMPARISONS.index(label)).sum())
        for i, band in self.region.items():
            band.add(latest, i)
        if reason not in ("preserved", "no_box"):
            conflicts = _legacy(view, camera, raw, s, latest)
            if reason == "near_lidar_conflict":
                _need(conflicts["components"] >= 1, "lost old veto")
            if conflicts["components"]:
                self.legacy["conflict_stations"] += 1
                for key in ("through_candidate", "through_component_margin", "through_other",
                            "laser_before", "outside_candidate_prism"):
                    self.legacy["stations_with_"+key] += int(conflicts["row_"+key] > 0)
                self.legacy["stations_no_confirmed_contradiction"] += int(
                    conflicts["components_without_confirmed_contradiction"] == conflicts["components"])
            self.legacy.update(conflicts)
            self.history.update(_repeat(s, camera, cam.stamp_ns, scans, box, latest))
        ids, errors = _controls(s, latest)
        for name, keep in (("inside", latest.zones[ids] <= 1), ("outside", latest.zones[ids] > 1)):
            # Equal weight per eligible exposure prevents a densely sampled
            # wall from dominating the camera-level sensitivity summary.
            summary = calibration[name]
            n = int(keep.sum())
            summary["stations_"+_status(n)] += 1
            summary["pixels"] += n
            if n >= _MIN:
                for key, e in errors.items():
                    summary["residuals"][key].append(float(np.median(abs(e[keep]))))

    def result(self):
        if not self.c:
            return dict(stations=0, status="empty")
        return dict(counts=dict(self.c), ages_ms=dict(self.age), exposure_status=_status(self.c["stations"]),
                    regions={geo.REGIONS[k]: v.result() for k, v in self.region.items()},
                    f4n_conflicts=dict(self.legacy), historical=dict(self.history))


class _Camera:
    def __init__(self):
        self.groups = {name: _Group(name == "unboxed")
                       for name in ("unboxed", "preserved", "conflict", "other_trigger")}
        self.calibration = {name: dict(stations_none=0, stations_insufficient=0,
                                      stations_available=0, pixels=0, residuals=defaultdict(list))
                            for name in ("inside", "outside")}

    def result(self):
        control = {}
        for name, summary in self.calibration.items():
            control[name] = dict(summary, status=_status(summary["stations_available"]),
                                 residuals={k: _distribution(v) for k, v in summary["residuals"].items()})
        return dict(groups={k: v.result() for k, v in self.groups.items()}, shared_planes=control)


def run(sensor, lateral, f4):
    """Two passes on the fixed central measurements. No prediction or score path."""
    cv2.setNumThreads(1)
    folders, names = frozen._freeze(sensor, lateral, f4)
    # Finish validating every original F4N outcome before any cross-sensor
    # statistics. Lateral exposure metadata only authenticates the F4 input.
    originals = sha256()
    classes = []
    for folder, name in zip(folders, names):
        *_, cohort, reason = _record(folder, f4/name)
        classes.append((cohort, reason))
        originals.update(_encode([cohort, reason]))
    cameras = defaultdict(_Camera)
    for folder, name, prior in zip(folders, names, classes):
        cam, scans, view, data, err, cohort, reason = _record(folder, f4/name)
        _need((cohort, reason) == prior, "source changed")
        book = cameras[cam.name]
        book.groups[cohort].add(cam, scans, view, data, err, reason, book.calibration)
    _need(frozen._freeze(sensor, lateral, f4) == (folders, names), "changed source inventory")
    result = dict(version="D-native-ray-1", count=frozen._COUNT, sensor_sha=frozen._SENSOR,
                  f4_sha=frozen._F4_STREAM, q2_sha=frozen._Q2, secondary_sha=frozen._SIDE_STREAM,
                  f4n_decisions_sha=originals.hexdigest(), n_min=_MIN,
                  cameras={k: v.result() for k, v in cameras.items()})
    result["report_sha"] = _sha(_encode(result))
    return result


def main(argv=None):
    parser = argparse.ArgumentParser()
    for name in ("sensor", "lateral", "f4"):
        parser.add_argument(name, type=Path)
    try:
        report = run(**vars(parser.parse_args(argv)))
    except Exception:
        parser.exit(1, "D native sensor consistency check failed\n")
    print(json.dumps(report, sort_keys=True, separators=(",", ":"), allow_nan=False))


if __name__ == "__main__":
    main()
