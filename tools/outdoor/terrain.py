"""Independent static CabinLake survey. Never import this module from a flying stack."""
import argparse
from hashlib import sha256
import json
import math
from pathlib import Path
import time

import cv2
import numpy as np

from adapters.airsim.geometry import enu_flu, matrix, optical
from adapters.airsim.outdoor import NAME, profile
from adapters.airsim.sim import NED_ENU, OPTICAL_FRD
from adapters.airsim.stream import DRONE, connect, quaternion, xyz
from tools.outdoor.acquire import check_pose, scan_window
from tools.outdoor.probe import EXE, decode, fixture, locate, show, views


VERSION = "cabinlake-survey-v1"
# Broad environment classes only. No dataset instances, task text or detector
# results are read. Missing or ambiguous colors never imply walkable ground.
CLASSES = (
    ("terrain", "Landscape|landscape|Terrain|terrain|Ground|ground|Grass|grass"),
    ("road", "Road|road|Path|path|Asphalt|asphalt|Pavement|pavement"),
    ("structure", "Roof|roof|Wall|wall|House|house|Building|building|Cabin|cabin|Fence|fence"),
    ("rock", "Rock|rock|Boulder|boulder|Cliff|cliff"),
    ("tree", "Tree|tree|Pine|pine|Spruce|spruce|Trunk|trunk|Birch|birch|Cedar|cedar|Oak|oak|Palm|palm|Foliage|foliage"),
    ("water", "Water|water|Lake|lake|River|river|Ocean|ocean"),
)
LABELS = ("unclassified",) + tuple(name for name, _ in CLASSES)
COLORS = np.array([[68, 68, 68], [124, 181, 186], [186, 204, 221], [79, 110, 219],
                   [180, 137, 163], [74, 150, 42], [205, 140, 32]], dtype=np.uint8)


def canonical(value):
    return json.dumps(value, sort_keys=True, separators=(",", ":"), ensure_ascii=True, allow_nan=False).encode()


def digest(file):
    return sha256(file.read_bytes()).hexdigest()


def encode_png(path, image):
    ok, encoded = cv2.imencode(".png", image)
    if not ok:
        raise OSError("PNG encode failed")
    path.write_bytes(encoded.tobytes())


def plan(preset="pilot", stations=None, bounds=None, resolution=.5):
    """Stations are ENU metres and mathematical yaw radians. Numbered in visit order."""
    if stations is None:
        if preset == "pilot":
            xs, ys, extent = (200, 168, 232), (-80, -112, -48), (128, -152, 272, -8)
        elif preset == "survey":
            xs, ys, extent = range(-60, 320, 40), range(-240, 60, 40), (-80, -260, 320, 60)
        else:
            raise ValueError("unknown preset")
        stations = [dict(enu=[x, y, 44.], yaw_enu=math.pi/2, channels=[3])
                    for i, y in enumerate(ys) for x in (xs if i % 2 == 0 else reversed(xs))]
        if bounds is None:
            bounds = extent
    else:
        preset = "custom"
    if not isinstance(stations, list) or not 1 <= len(stations) <= 2048:
        raise ValueError("expected 1 to 2048 stations")
    rows = []
    for i, raw in enumerate(stations):
        if not isinstance(raw, dict) or set(raw) != {"enu", "yaw_enu", "channels"}:
            raise ValueError("a station contains only enu, yaw_enu and channels")
        p, yaw, channels = raw["enu"], raw["yaw_enu"], raw["channels"]
        if (not isinstance(p, list) or len(p) != 3 or any(type(x) not in (float, int)
                or not math.isfinite(x) for x in [*p, yaw]) or max(map(abs, p[:2])) > 1000 or
                not -50 <= p[2] <= 100 or not isinstance(channels, list) or not channels or
                any(type(k) is not int or k not in range(4) for k in channels) or
                len(set(channels)) != len(channels)):
            raise ValueError("invalid station pose or cameras")
        rows.append(dict(id="%04d" % i, enu=list(map(float, p)), yaw_enu=float(yaw), channels=channels))
    if bounds is None:
        xy = np.asarray([r["enu"][:2] for r in rows])
        bounds = [*np.floor(xy.min(axis=0)-25.), *np.ceil(xy.max(axis=0)+25.)]
    b = np.asarray(bounds, float)
    if (b.shape != (4,) or not np.isfinite(b).all() or np.any(b[2:] <= b[:2]) or
            not .1 <= resolution <= 1. or max((b[2:]-b[:2])/resolution) > 3000):
        raise ValueError("invalid atlas dimensions")
    return dict(schema=VERSION, preset=preset, stations=rows, bounds=b.tolist(), resolution=resolution,
                labels=list(LABELS), expressions=[v for _, v in CLASSES], profile=profile())


def place(rpc, row):
    """Only called inside the owned ExternalPhysicsEngine fixture."""
    p = (NED_ENU @ row["enu"]).tolist()
    yaw = math.remainder(math.pi/2-row["yaw_enu"], 2*math.pi)
    locate(rpc, p, yaw)
    stable = 0
    for _ in range(60):
        time.sleep(.025)
        stable = stable+1 if check_pose(rpc, p, yaw) else 0
        if stable == 4:
            return p, yaw
    raise RuntimeError("fixture did not stabilize")


def palette(rpc, channel, path):
    """Identify each UE color on this specific process, without listing any actors."""
    values, colors = [], {}
    rpc.simPause(True)
    try:
        for code in range(len(LABELS)):
            if not rpc.simSetSegmentationObjectID(".*", code, True):
                raise RuntimeError("environment stencil unsupported")
            for _ in range(3):
                image = decode(views(rpc, channel, (5,))[0])
            values.append(image)
            if code:
                changed = image[(image != values[0]).any(axis=2)]
                if len(changed) >= 512:
                    rgb, counts = np.unique(changed.reshape(-1, 3), axis=0, return_counts=True)
                    if counts.max() >= .97*len(changed):
                        colors[code] = rgb[counts.argmax()].tolist()
        if not rpc.simSetSegmentationObjectID(".*", 0, True):
            raise RuntimeError("stencil reset failed")
        matched = [bool(rpc.simSetSegmentationObjectID(".*("+expression+").*", code, True))
                   for code, (_, expression) in enumerate(CLASSES, 1)]
    finally:
        rpc.simPause(False)
    np.savez_compressed(path/"palette.npz", images=np.stack(values))
    return {str(k): v for k, v in colors.items() if matched[k-1] and list(colors.values()).count(v) == 1}


def frame_metadata(frame):
    q, p = quaternion(frame.camera_orientation), xyz(frame.camera_position)
    return dict(camera_enu=(NED_ENU @ p).tolist(), axes_enu=(NED_ENU @ matrix(q) @ OPTICAL_FRD).tolist(),
                position_ned=p, quaternion_xyzw=q, stamp_ns=int(frame.time_stamp), kind=int(frame.image_type))


def stable_pixels(plane, repeat):
    return (np.isfinite(plane) & np.isfinite(repeat) & (plane > .15) & (plane < 120.) &
            np.isclose(plane, repeat, atol=.04, rtol=.005))


def exposure(rpc, ch, body, path):
    views(rpc, ch, (1, 5))
    frames = views(rpc, ch, (0, 1, 5))+views(rpc, ch, (1, 5))
    bgr, plane, seg, repeat, seg2 = map(decode, frames)
    metas = [frame_metadata(f) for f in frames]
    center, axes = optical(*enu_flu(*body), ch)
    repeated = float(np.isclose(plane, repeat, atol=.04, rtol=.005).mean())
    if (max(math.dist(x["camera_enu"], center) for x in metas) > .02 or
            max(np.linalg.norm(x["axes_enu"]-axes) for x in metas) > .003 or repeated < .95 or
            any(x["stamp_ns"] <= 0 for x in metas) or
            max(x["stamp_ns"] for x in metas)-min(x["stamp_ns"] for x in metas) > 100_000_000):
        raise RuntimeError("unstable exposure or extrinsics")
    encode_png(path/("c%d.png" % ch), bgr)
    np.savez_compressed(path/("c%d.npz" % ch), planar=plane, repeat=repeat, segmentation=seg, repeat_seg=seg2)
    return dict(channel=ch, frames=metas, repeat_ratio=repeated, stable_pixels=int(stable_pixels(plane, repeat).sum()),
                stable_seg=float(np.all(seg == seg2, axis=2).mean()))


def capture(rpc, row, path, colors):
    ned, yaw = place(rpc, row)
    start = int(rpc.getMultirotorState(vehicle_name=DRONE).timestamp)
    body = show(rpc.simGetVehiclePose(vehicle_name=DRONE))
    position, rotation = enu_flu(*body)
    # At altitude a measured absence of returns remains an explicit gap.
    scans, drops = scan_window(rpc, start, count=1 if row["channels"] == [3] else 2)
    rpc.simPause(True)
    try:
        cameras = [exposure(rpc, ch, body, path) for ch in row["channels"]]
        if not check_pose(rpc, ned, yaw):
            raise RuntimeError("fixture moved during exposure")
    finally:
        rpc.simPause(False)
    earliest = min(f["stamp_ns"] for c in cameras for f in c["frames"])
    if earliest < start:
        raise RuntimeError("prior exposure retained")
    packets, data = [], {}
    for i, (stamp, flu, pose) in enumerate(scans):
        origin, axes = enu_flu(*pose)
        aligned = (math.dist(origin, position-profile()["Z"]*rotation[:, 2]) <= .02 and
                   np.linalg.norm(axes-rotation) < .003 and start < stamp <= earliest)
        packets.append(dict(stamp_ns=stamp, pose_ned=pose, n=len(flu), aligned=bool(aligned)))
        data["s%d" % i] = flu
    np.savez_compressed(path/"laser.npz", **data)
    rec = dict(station=row, body_ned=body, start_ns=start, cameras=cameras, palette=colors,
               laser=packets, drops=drops, static_render_lock=True)
    (path/"measurement.json").write_bytes(canonical(rec))
    return sum(int(p["aligned"]) for p in packets)


def verified(root, spec):
    """Replay only immutable first successful captures. Reject partial or substituted files."""
    if (root/"plan.json").read_bytes() != canonical(spec):
        raise ValueError("survey plan changed")
    by_id = {r["id"]: r for r in spec["stations"]}
    accepted, failures, engines = {}, [], {}
    if not (root/"capture.jsonl").exists():
        return accepted, failures
    for raw in (root/"capture.jsonl").read_bytes().splitlines():
        line = json.loads(raw)
        key = line["id"]
        if key not in by_id or key in accepted:
            raise ValueError("unknown or repeated station")
        if line["stored"] is False:
            failures.append(line)
            continue
        name = line["path"]
        if (line["stored"] is not True or Path(name).name != name or not name.startswith(key+"-") or
                (root/name).resolve().parent != root.resolve()):
            raise ValueError("station path mismatch")
        folder = root/name
        run = line["engine"]
        if not run.startswith("ue-") or not run[3:].isdigit() or (root/run).resolve().parent != root.resolve():
            raise ValueError("engine path mismatch")
        if run not in engines:
            engines[run] = {fname: digest(root/run/fname) for fname in
                            ("settings.json", "processes.jsonl", "palette.npz")}
        if engines[run] != line["engine_files"]:
            raise ValueError("engine receipt changed")
        required = {"measurement.json", "laser.npz"}
        for ch in by_id[key]["channels"]:
            required.update(("c%d.png" % ch, "c%d.npz" % ch))
        if set(line["files"]) != required or any(digest(folder/f) != line["files"][f] for f in required):
            raise ValueError("survey digest mismatch")
        meta = json.loads((folder/"measurement.json").read_bytes())
        if meta["station"] != by_id[key] or [c["channel"] for c in meta["cameras"]] != by_id[key]["channels"]:
            raise ValueError("station receipt mismatch")
        accepted[key] = (folder, meta)
    return accepted, failures


def collect(root, spec, exe=EXE):
    root.mkdir(exist_ok=True, parents=True)
    if not (root/"plan.json").exists():
        (root/"plan.json").write_bytes(canonical(spec))
    done, _ = verified(root, spec)
    pending = [r for r in spec["stations"] if r["id"] not in done]
    if not pending:
        return
    engine = root/("ue-%d" % time.time_ns())
    engine.mkdir()
    with fixture(engine, exe=exe) as stack, (root/"capture.jsonl").open("a", encoding="utf8") as file:
        rpc = connect(20)
        cfg = json.loads(rpc.getSettingsString())
        drone = cfg["Vehicles"][DRONE]
        if (stack.px4 or stack.ego or cfg.get("PhysicsEngineName") != "ExternalPhysicsEngine" or
                drone["VehicleType"] != "SimpleFlight" or drone["Sensors"][NAME] != profile()):
            raise RuntimeError("isolated stationary fixture required")
        place(rpc, pending[0])
        colors = palette(rpc, pending[0]["channels"][0], engine)
        engine_files = {fname: digest(engine/fname) for fname in ("settings.json", "processes.jsonl", "palette.npz")}
        print("environment labels", colors, flush=True)
        for i, row in enumerate(pending, 1):
            for attempt in (1, 2):
                stack.check()
                path = root/(row["id"]+"-"+str(time.time_ns()))
                path.mkdir()
                t = time.monotonic()
                result = dict(id=row["id"], path=path.name, engine=engine.name, attempt=attempt)
                try:
                    n = capture(rpc, row, path, colors)
                except Exception as exc:
                    result.update(stored=False, error=type(exc).__name__, detail=str(exc)[:200])
                else:
                    result.update(stored=True, laser_aligned=n, engine_files=engine_files,
                                  files={p.name: digest(p) for p in path.iterdir()})
                result["seconds"] = time.monotonic()-t
                print(canonical(result).decode(), file=file, flush=True)
                print("survey", i, "/", len(pending), result["id"], result.get("detail", "ok"),
                      round(result["seconds"], 2), flush=True)
                if result["stored"]:
                    break


def project(depth, meta, u, v):
    """DepthPlanar is optical z. Transform from the measured optical center, not the vehicle."""
    z = np.asarray(depth, float)
    xyz_cam = np.column_stack(((np.asarray(u)-255.5)/256., (np.asarray(v)-255.5)/256., np.ones(z.size)))
    return (xyz_cam*z[:, None]) @ np.asarray(meta["axes_enu"]).T + meta["camera_enu"]


def frame(folder, measurement, camera):
    base = folder/("c%d.npz" % camera["channel"])
    with np.load(base, allow_pickle=False) as raw:
        depth = raw["planar"]
        good = stable_pixels(depth, raw["repeat"])
        seg = raw["segmentation"]
        stable = (seg == raw["repeat_seg"]).all(axis=2)
    classes = np.zeros(depth.shape, np.uint8)
    for key, color in measurement["palette"].items():
        classes[stable & (seg == color).all(axis=2)] = int(key)
    return depth, good, classes, camera["frames"][1]


def laser(folder, measurement):
    with np.load(folder/"laser.npz", allow_pickle=False) as raw:
        for i, packet in enumerate(measurement["laser"]):
            if packet["aligned"]:
                p, r = enu_flu(*packet["pose_ned"])
                yield p, raw["s%d" % i] @ r.T+p


def indices(points, lower, resolution, shape):
    x, y = np.floor((points[:, :2]-lower)/resolution).astype(np.int64).T
    valid = (x >= 0) & (x < shape[1]) & (y >= 0) & (y < shape[0])
    return (y[valid]*shape[1]+x[valid]), valid


def raster(spec, accepted):
    """A first-surface map for selecting survey sites, never an occupancy or terrain oracle."""
    lower, upper = np.split(np.array(spec["bounds"], float), 2)
    resolution = spec["resolution"]
    shape = tuple(np.ceil((upper-lower)[::-1]/resolution).astype(int))
    top, bottom, laser_top, laser_bottom, costs = [
        np.full(math.prod(shape), v, np.float32) for v in (-np.inf, np.inf, -np.inf, np.inf, np.inf)]
    counts = np.zeros(top.shape, np.uint16)
    scans = np.zeros_like(counts)
    labels = np.zeros(top.shape, np.uint8)
    mosaic = np.zeros((*top.shape, 3), np.uint8)
    for folder, rec in accepted.values():
        # Two packets of one stationary beam pattern only count as one viewpoint.
        hits = []
        for _, points in laser(folder, rec):
            k, inside = indices(points, lower, resolution, shape)
            np.maximum.at(laser_top, k, points[inside, 2])
            np.minimum.at(laser_bottom, k, points[inside, 2])
            hits.append(k)
        if hits:
            scans[np.unique(np.concatenate(hits))] += 1
        for camera in rec["cameras"]:
            if camera["channel"] != 3:
                continue
            depth, good, classes, meta = frame(folder, rec, camera)
            rgb = cv2.imdecode(np.frombuffer((folder/"c3.png").read_bytes(), np.uint8), cv2.IMREAD_COLOR)
            v, u = np.nonzero(good)
            points = project(depth[v, u], meta, u, v)
            k, inside = indices(points, lower, resolution, shape)
            if not len(k):
                continue
            points, u, v = points[inside], u[inside], v[inside]
            np.maximum.at(top, k, points[:, 2])
            np.minimum.at(bottom, k, points[:, 2])
            # Choose the observation nearest the vertical and the cell center.
            rel = (points[:, :2]-lower)/resolution
            cost = np.square(rel-np.floor(rel)-.5).sum(axis=1)+((u-255.5)**2+(v-255.5)**2)/256**2
            order = np.lexsort((cost, k))
            selected = order[np.r_[True, np.diff(k[order]) != 0]]
            counts[k[selected]] += 1
            better = selected[cost[selected] < costs[k[selected]]]
            sample = k[better]
            costs[sample] = cost[better]
            labels[sample] = classes[v[better], u[better]]
            mosaic[sample] = rgb[v[better], u[better]]
    out = dict(origin_xy=lower, resolution=np.asarray(resolution), down_views=counts.reshape(shape),
               laser_views=scans.reshape(shape), classes=labels.reshape(shape), bgr=mosaic.reshape(*shape, 3))
    for name, data in zip(("surface_z", "lower_z", "laser_top_z", "laser_low_z"),
                          (top, bottom, laser_top, laser_bottom)):
        data[~np.isfinite(data)] = np.nan
        out[name] = np.round(data.reshape(shape), 2)
    return out


def preview(atlas):
    """North-up, common scale, ENU meter ticks and fixed palettes across batches."""
    z, views_count, scans = atlas["surface_z"], atlas["down_views"], atlas["laser_views"]
    ny, nx = z.shape
    scale = min(2., 840./max(nx, ny))
    w, h = int(round(nx*scale)), int(round(ny*scale))
    if min(w, h) < 2:
        raise ValueError("empty overview")
    height = np.clip((np.nan_to_num(z)+10)*255./40., 0, 255).astype(np.uint8)
    height = cv2.applyColorMap(height, cv2.COLORMAP_VIRIDIS)
    height[views_count == 0] = 0
    semantics = COLORS[atlas["classes"]]
    semantics[views_count == 0] = 0
    coverage = np.zeros_like(height)
    coverage[:, :, 1] = np.clip(views_count*65, 0, 255)
    coverage[:, :, 0] = np.clip(scans*65, 0, 255)
    panels = (("Scene    N up, E right", atlas["bgr"]), ("Top surface ENU z    -10 to +30 m", height),
              ("Environment stencil", semantics), ("Native views    green depth / blue laser", coverage))
    board = np.full((2*(h+60)+51, 2*(w+68), 3), 25, np.uint8)
    def text(x, y, s, color=(225, 225, 225)):
        cv2.putText(board, s, (int(x), int(y)), cv2.FONT_HERSHEY_SIMPLEX, .43, color, 1, cv2.LINE_AA)
    origin, step = atlas["origin_xy"], float(atlas["resolution"])
    tick = next((x for x in (1, 2, 5, 10, 20, 40, 80, 100, 200) if x*scale/step >= 58), 500)
    for n, (title, image) in enumerate(panels):
        x0, y0 = 48+n%2*(w+68), 32+n//2*(h+60)
        text(x0, y0-12, title)
        board[y0:y0+h, x0:x0+w] = cv2.resize(image[::-1], (w, h), interpolation=cv2.INTER_NEAREST)
        for axis, cells in enumerate((nx, ny)):
            for value in np.arange(math.ceil(origin[axis]/tick)*tick, origin[axis]+cells*step, tick):
                fraction = (value-origin[axis])/(cells*step)
                if axis:
                    text(x0-40, y0+h*(1-fraction)+5, str(int(value)))
                else:
                    text(x0+w*fraction-10, y0+h+18, str(int(value)))
    for i, label in enumerate(LABELS):
        x, y = 44+i*int((board.shape[1]-60)/len(LABELS)), board.shape[0]-27
        board[y-9:y+4, x:x+14] = COLORS[i]
        text(x+18, y+2, label)
    return board


def rebuild(root):
    spec = json.loads((root/"plan.json").read_bytes())
    if spec["schema"] != VERSION:
        raise ValueError("wrong survey version")
    accepted, failures = verified(root, spec)
    if not accepted:
        raise ValueError("no usable stations, inspect capture.jsonl")
    atlas = raster(spec, accepted)
    np.savez_compressed(root/"atlas.npz", **atlas)
    encode_png(root/"atlas.png", preview(atlas))
    surface = atlas["surface_z"]
    valid = np.isfinite(surface)
    stats = dict(schema=VERSION, survey_only=True, planned=len(spec["stations"]), captured=len(accepted),
                 missing=[s["id"] for s in spec["stations"] if s["id"] not in accepted],
                 failed_attempts=len(failures), bounds=spec["bounds"], resolution=spec["resolution"],
                 surface_z_p05_50_95=(np.percentile(surface[valid], [5, 50, 95]).tolist() if valid.any() else []),
                 coverage=float(valid.mean()), repeat_coverage=float((atlas["down_views"] >= 2).mean()),
                 laser_coverage=float((atlas["laser_views"] > 0).mean()),
                 aligned_scans=sum(int(p["aligned"]) for _, r in accepted.values() for p in r["laser"]),
                 classes={s: int((valid & (atlas["classes"] == i)).sum()) for i, s in enumerate(LABELS)},
                 hashes={name: digest(root/name) for name in ("plan.json", "capture.jsonl", "atlas.npz", "atlas.png")})
    (root/"summary.json").write_bytes(canonical(stats))
    return stats


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--execute", action="store_true")
    mode.add_argument("--rebuild", action="store_true")
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--preset", choices=("pilot", "survey"), default="pilot")
    source.add_argument("--stations", type=Path)
    parser.add_argument("--bounds", type=float, nargs=4, metavar=("E0", "N0", "E1", "N1"))
    parser.add_argument("--resolution", type=float, default=.5)
    parser.add_argument("--exe", type=Path, default=EXE)
    args = parser.parse_args()
    if not args.rebuild:
        rows = json.loads(args.stations.read_bytes()) if args.stations else None
        spec = plan(args.preset, rows, args.bounds, args.resolution)
        if not args.execute:
            print(canonical(spec).decode())
            return
        collect(args.out, spec, args.exe)
    print(canonical(rebuild(args.out)).decode(), flush=True)


if __name__ == "__main__":
    main()
