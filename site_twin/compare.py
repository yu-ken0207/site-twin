"""A scene of a place against the runs a robot recorded there, in one command: a verdict in the terminal and a
report in one HTML file, to be opened anywhere and sent on.

  site-twin compare SCENE.usd BAG_A [BAG_B] [--out DIR] [--map MAP.yaml] [--body X0,X1,Y0,Y1]
                    [--scan TOPIC | --points TOPIC] [--image TOPIC --camera-info TOPIC] [--placed X,Y,YAW | --placed none]

The robot's lidar in BAG_A is cast again in the scene, from where it was and the way it looked, and the two are
compared (the boundary deviation, Site Scene Spec, Scene Fidelity); BAG_B, a second run of the same place, says
how far two real runs are apart, and the scene is judged beside that. With BAG_A alone the office sample's two runs
stand in for that, and the report says it is for reference only.

The scene is laid on what the lidar found unless --placed says where it stands (none: as it is). Where a bag has a
camera, each difference is shown on the photo that sees it best, every person in it filled solid first.
"""
from __future__ import annotations

import base64
import io
import json
import math
import shutil
from importlib import resources
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

from . import any_scene, cells, from_rosbag, lidar, people, views
from .source import Source

# the office sample's two real runs, 2026-11-20 and -21: what one run alone is judged beside, for reference only
REFERENCE = {"deviation": {"mean_cm": 1.31, "p95_cm": 5.0}, "share": 0.004, "noise_cells": 16}
BODY = (-0.25, 0.25, -0.25, 0.25)  # the robot's box when none is given: what the lidar finds within it is left out
LISTED = 0.95  # a difference is listed when larger than this share of those between the two real runs
PHOTO_M = (0.6, 4.0)  # a photo of a difference is taken this near and this far from it
BOX_HIGH_M = 0.3  # a difference is boxed on a photo from the floor to this high
CODES = {"clear": 1, "both": 2, "extra": 3, "missing": 4}  # how each cell is drawn in the report's map


def cameras_in(bag: Path) -> tuple[str | None, str | None]:
    """The one colour camera a bag holds (its image topic and its camera_info), or None for both when it holds none
    or several that cannot be told apart: depth is left out by its name."""
    from rosbags.highlevel import AnyReader
    with AnyReader([bag]) as reader:
        infos = [c.topic for c in reader.connections if c.msgtype == "sensor_msgs/msg/CameraInfo" and "depth" not in c.topic]
        images = [c.topic for c in reader.connections if c.msgtype in ("sensor_msgs/msg/Image", "sensor_msgs/msg/CompressedImage")
                  and "depth" not in c.topic]
    if len(infos) != 1 or not images:
        return None, None
    base = infos[0].rsplit("/", 1)[0]
    beside = [t for t in images if t.startswith(base + "/")] or (images if len(images) == 1 else [])
    return (beside[0], infos[0]) if len(beside) == 1 else (None, None)


def lumps(pairs: tuple[tuple[str, np.ndarray], ...], box: tuple[int, int, int, int]) -> list[dict]:
    """The cells that differ as lumps (cells within 15 cm of each other), each with its kind, its size in cells and
    where it lies (its middle, and its box from x0, y0, w by h, in metres)."""
    import cv2
    found = []
    for kind, mask in pairs:
        n, lab = cv2.connectedComponents(cv2.dilate(mask.astype(np.uint8), np.ones((7, 7), np.uint8)))
        for k in range(1, n):
            part = mask & (lab == k)
            if part.sum() < 2:
                continue
            i, j = np.nonzero(part)
            x, y = (i + box[0] + 0.5) * cells.CELL, (j + box[1] + 0.5) * cells.CELL
            found.append({"kind": kind, "cells": int(part.sum()), "x": round(float(x.mean()), 2), "y": round(float(y.mean()), 2),
                          "x0": round(float(x.min()) - cells.CELL / 2, 2), "y0": round(float(y.min()) - cells.CELL / 2, 2),
                          "w": round(float(np.ptp(x)) + cells.CELL, 2), "h": round(float(np.ptp(y)) + cells.CELL, 2)})
    return sorted(found, key=lambda d: -d["cells"])


def _lifted(cam: dict, shot: dict, points: np.ndarray, high: float) -> np.ndarray:
    """Where points HIGH above the floor fall in a photo (views.pixels is for the floor)."""
    return views.pixels(cam, {**shot, "z": (shot.get("z", cam.get("z")) or 0.0) - high}, points)


def photo_of(d: dict, shots: list[dict], cams: dict, detector) -> str | None:
    """The photo that sees a difference best (all of it in the frame, near the middle, little of it filled solid),
    people filled solid and the difference boxed on it, as a data URL; None when no photo sees it."""
    m = 0.1
    corners = np.array([(d["x0"] - m, d["y0"] - m), (d["x0"] + d["w"] + m, d["y0"] - m),
                        (d["x0"] + d["w"] + m, d["y0"] + d["h"] + m), (d["x0"] - m, d["y0"] + d["h"] + m)])
    edge = np.array([a + (b - a) * t for a, b in zip(corners, np.roll(corners, -1, axis=0)) for t in np.linspace(0, 1, 20, endpoint=False)])
    best = None
    for p in shots:
        cam = cams.get(p["camera"])
        if cam is None or not PHOTO_M[0] <= math.hypot(d["x"] - p["x"], d["y"] - p["y"]) <= PHOTO_M[1]:
            continue
        uv = views.pixels(cam, p, edge)
        if np.isnan(uv).any():
            continue
        inside = (uv[:, 0] >= 0) & (uv[:, 0] < cam["width"]) & (uv[:, 1] >= 0) & (uv[:, 1] < cam["height"])
        if inside.mean() < 0.9:
            continue
        mid = uv.mean(axis=0)
        score = math.hypot(mid[0] / cam["width"] - 0.5, mid[1] / cam["height"] - 0.6) + math.hypot(d["x"] - p["x"], d["y"] - p["y"]) * 0.05
        if best is None or score < best[0]:
            best = (score, p, uv, cam)
    if best is None:
        return None
    _, p, uv, cam = best
    jpg = Path(p["path"]).read_bytes()
    im = Image.open(io.BytesIO(people.block(jpg, detector(jpg)))).convert("RGBA")
    sx, sy = im.width / cam["width"], im.height / cam["height"]
    colour = (209, 36, 47) if d["kind"] == "missing" else (23, 100, 214)
    floor = [(u * sx, v * sy) for u, v in uv]
    veil = Image.new("RGBA", im.size, (0, 0, 0, 0))
    ImageDraw.Draw(veil).polygon(floor, fill=colour + (70,))
    im = Image.alpha_composite(im, veil).convert("RGB")
    draw = ImageDraw.Draw(im)
    draw.line(floor + floor[:1], fill=colour, width=6)
    top = _lifted(cam, p, edge, BOX_HIGH_M)
    if not np.isnan(top).any():
        roof = [(u * sx, v * sy) for u, v in top]
        draw.line(roof + roof[:1], fill=colour, width=4)
        for k in range(0, len(floor), 20):
            draw.line([floor[k], roof[k]], fill=colour, width=4)
    im.thumbnail((960, 540))
    buf = io.BytesIO()
    im.save(buf, "JPEG", quality=80)
    return "data:image/jpeg;base64," + base64.b64encode(buf.getvalue()).decode()


def compare(scene: Path, bags: list[Path], out: Path, map_yaml: Path | None = None, body: tuple[float, ...] | None = None,
            scan: str | None = None, points: str | None = None, image: str | None = None, camera_info: str | None = None,
            placed: tuple[float, float, float] | str | None = None, said=print, fixed: str | None = None) -> dict:
    if not 1 <= len(bags) <= 2:
        raise SystemExit("one or two recordings of the place: the first is measured, the second says how far two real runs are apart")
    src_dir = out / "source"
    shutil.rmtree(src_dir, ignore_errors=True)
    runs, fixed = [], None  # where the robot was on its map; if a bag has no map, where its odometry says
    for k, bag in enumerate(bags, 1):
        img, info = (image, camera_info) if image else cameras_in(bag)
        said(f"reading {bag.name}" + (f" (photos from {img})" if img else ""))
        got = from_rosbag.write(bag, src_dir, map_yaml, body or BODY, "site", f"run{k}", scan=scan, points=points,
                                image=img, camera_info=info, fixed=fixed)
        if fixed is None and got["fixed"] == "odom" and runs:  # the first had a map, this has not: all from odometry
            return compare(scene, bags, out, map_yaml, body, scan, points, image, camera_info, placed, said, "odom")
        fixed = got["fixed"]
        runs.append(got["run"])
    if fixed == "odom":
        if len(runs) < 2:
            raise SystemExit("the recording does not say where the robot was on a map, only where its wheels say it went, "
                             "which drifts: record the route twice, so that how far the two runs are apart says whether "
                             "the drift is small enough to judge by")
        said("the recordings do not say where the robot was on a map: taken where its wheels say it went (odometry), "
             "and judged only if the two runs agree")
    return measure(scene, Source(src_dir), runs, out, placed, said, [b.name for b in bags], odometry=fixed == "odom")


def measure(scene: Path, src: Source, runs: list[str], out: Path, placed: tuple[float, float, float] | str | None = None,
            said=print, names: list[str] | None = None, odometry: bool = False) -> dict:
    """SCENE against the source's real run RUNS[0], beside how far RUNS[1] is from it (or the office's, for
    reference, when there is no second): the report written to OUT, and what the terminal says it from. Where the
    two real runs are further apart than the marks, the robot did not know where it was well enough for the scene
    to be judged by its lidar (ODOMETRY: its poses were its wheels' alone), and nothing is judged."""
    if placed is None:
        placed = tuple(any_scene.placed_by_fit(scene, src, runs[0])["placed"])
        if any(abs(v) > 1e-6 for v in placed):
            said(f"the scene laid on what the lidar found: moved {placed[0]:.2f}, {placed[1]:.2f} m, turned {math.degrees(placed[2]):.1f} degrees")
        else:
            placed = None
            said("the scene stands on the robot's map as it is")
    elif placed == "none":
        placed = None
    other = runs[1] if len(runs) > 1 else None
    L = lidar.laid(scene, src, runs[0], other, None, placed)
    snap, near, twin, got, yard, box = L["snap"][runs[0]], L["near"][runs[0]], L["twin"], L["got"], L["yard"], L["box"]
    deviation = lidar.deviation(twin, snap, near, near)
    if other:
        baseline = {"deviation": lidar.deviation(snap, L["snap"][other], near, L["near"][other]), "share": yard["share"],
                    "noise_cells": int(np.percentile([d["cells"] for d in lumps((("a", yard["only_first"]), ("b", yard["only_second"])), box)]
                                                     or [0], LISTED * 100))}
    else:
        baseline = REFERENCE
    found = lumps((("extra", got["only_first"]), ("missing", got["only_second"])), box)
    halves = {name: lidar.halves(src.run(name), box) for name in runs}
    if other is not None and not lidar.within(baseline["deviation"]):
        unsure = "runs"  # the two real runs disagree
    elif any(h and h["mean_cm"] > lidar.HALVES_MAX_CM for h in halves.values()):
        unsure = "drift"  # a run disagrees with itself where it came back
    elif odometry and not any(halves.values()):
        unsure = "unchecked"  # wheels alone, and no run came back where it had been to check them by
    else:
        unsure = None
    trusted = unsure is None
    listed = [d for d in found if d["cells"] > baseline["noise_cells"]] if trusted else []
    shots = [p for r in runs for p in src.run(r).photos()]
    if shots and listed:
        if not (people.MODEL_DIR / people.MODEL_NAME).is_file():
            said("fetching the detector that fills people in the photos solid (once)")
            people.fetch_model()
        detector = people.load()
        cams = src.cameras()
        for d in listed:
            d["photo"] = photo_of(d, shots, cams, detector)
    grid = np.zeros(twin.occ.shape, np.uint8)
    grid[(snap.free | twin.free) & near] = CODES["clear"]
    grid[(snap.occ | twin.occ) & near] = CODES["both"]
    grid[got["only_first"]], grid[got["only_second"]] = CODES["extra"], CODES["missing"]
    rows = np.flipud(grid.T)  # the picture's rows from the top, y up
    passed = lidar.within(deviation)
    data = {"scene": scene.name, "runs": names or runs, "reference": other is None, "passed": passed if trusted else None,
            "trusted": trusted, "unsure": unsure, "odometry": odometry,
            "halves": {n: h["mean_cm"] if h else None for n, h in halves.items()},
            "deviation": deviation, "baseline": baseline, "share": got["share"], "max": lidar.DEVIATION_MAX_CM,
            "box": [box[0] * cells.CELL, box[1] * cells.CELL, (box[2] + 1) * cells.CELL, (box[3] + 1) * cells.CELL],
            "cell": cells.CELL, "grid_w": int(rows.shape[1]), "grid_h": int(rows.shape[0]),
            "grid": base64.b64encode(rows.tobytes()).decode(),
            "path": [[round(float(x), 2), round(float(y), 2)] for x, y in L["path"][::max(1, len(L["path"]) // 400)]],
            "diffs": listed, "others": len(found) - len(listed) if trusted else 0, "placed": list(placed) if placed else None}
    out.mkdir(parents=True, exist_ok=True)
    page = resources.files("site_twin").joinpath("compare.html").read_text(encoding="utf-8")
    (out / "report.html").write_text(page.replace("/*DATA*/null", json.dumps(data, ensure_ascii=False)), encoding="utf-8")
    return {**{k: v for k, v in data.items() if k not in ("grid", "path", "diffs")},
            "differences": [{k: v for k, v in d.items() if k != "photo"} | {"photo": bool(d.get("photo"))} for d in listed],
            "report": str(out / "report.html")}


def verdict(r: dict) -> str:
    """What the terminal says."""
    d, b = r["deviation"], r["baseline"]["deviation"]
    said = "CANNOT TELL" if not r["trusted"] else "PASS" if r["passed"] else "FAIL"
    lines = [f"{r['scene']} against the place: {said}",
             f"  lidar gap       mean {d['mean_cm']} cm, 95th percentile {d['p95_cm']} cm (marks {r['max']['mean_cm']:g} and {r['max']['p95_cm']:g} cm)",
             f"  two real runs   mean {b['mean_cm']} cm, 95th percentile {b['p95_cm']} cm"
             + ("  (the office sample's, for reference: record a second run to judge)" if r["reference"] else "")]
    if not r["trusted"]:
        why = {"runs": "the two real runs are further apart than the marks",
               "drift": "a run finds the same walls in two places where it came back past them, so its pose drifted",
               "unchecked": "no run came back where it had been, so how far its wheels drifted cannot be checked"}[r["unsure"]]
        lines.append(f"  {why}: the robot did not know where it was well enough to judge by")
        lines.append("  record while the robot localises on a map (AMCL, or slam_toolbox in localisation mode)"
                     if r["odometry"] else "  check its localisation, and record again")
    elif r["differences"]:
        lines.append(f"  where it differs most ({len(r['differences'])}, larger than between two real runs):")
        for k, x in enumerate(r["differences"][:5], 1):
            what = "missing in the scene" if x["kind"] == "missing" else "in the scene, not on the spot"
            lines.append(f"    {k}. ({x['x']}, {x['y']}) {what}, {x['w']} x {x['h']} m")
    elif r["passed"]:
        lines.append("  no difference larger than between two real runs")
    else:
        lines.append("  no single difference larger than between two real runs: many small ones add up (the report's map shows where)")
    lines.append(f"report: {r['report']}")
    return "\n".join(lines)
