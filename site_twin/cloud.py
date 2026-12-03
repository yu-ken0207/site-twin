"""What a capture run's depth camera adds to the lidar's flat picture: how high things stand.

The cockpit leaves each capture run's depth frames as one point cloud on the map (tof_points.ply, a point every
2 cm). Here it is laid over the scene: over each piece candidate (how high it stands, and at which heights there is
anything of it: a chair has a seat and a back, a desk a top with nothing under it but its legs), and over the whole
floor as a picture of the highest point above each cell (heights.png), to see what the lidar took for one lump or
left with the walls. The robot's depth camera looks ahead and up from 4 cm above the floor: it sees undersides and
edges, not tops, and nothing beyond 3 m.
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np
import yaml
from PIL import Image, ImageDraw

from . import candidates
from .source import Source

BAND_M = 0.1  # heights are counted in bands this thick
TOP_M = 2.0  # up to here: what is higher is the ceiling and what hangs from it, no furniture
MARGIN_M = 0.05  # a candidate's points: within its box, this much wider
FEW = 30  # fewer points than this over a candidate say nothing of it


def over(points: np.ndarray, candidate: dict) -> np.ndarray:
    """The points above a candidate's box."""
    c, s = math.cos(candidate["yaw"]), math.sin(candidate["yaw"])
    dx, dy = points[:, 0] - candidate["x"], points[:, 1] - candidate["y"]
    along, across = c * dx + s * dy, -s * dx + c * dy
    return points[(np.abs(along) <= candidate["length"] / 2 + MARGIN_M) & (np.abs(across) <= candidate["width"] / 2 + MARGIN_M)]


SOLID_SHARE = 0.05  # a band of height with less than this share of a candidate's points is not the thing itself


def stands_to(bands: list[int] | np.ndarray) -> float | None:
    """How high a thing stands, from its points by band of height: the top of the highest band that holds a fair
    share of them. The depth camera leaves stray points high above open floor (2026-11-20, a room with nobody in
    it; up to 4 % of a candidate's points in one band), which a percentile of all the points takes for height."""
    total = int(np.sum(bands))
    solid = [i for i, n in enumerate(bands) if total and n >= SOLID_SHARE * total]
    return round((solid[-1] + 1) * BAND_M, 2) if solid else None


def profile(points: np.ndarray, candidate: dict) -> dict:
    """How high a candidate stands and its points in each band of height, from the floor up; `enough` false when
    too few points fell on it to tell."""
    own = over(points, candidate)
    bands = np.histogram(own[:, 2], bins=int(round(TOP_M / BAND_M)), range=(0.0, TOP_M))[0]
    return {"points": int(len(own)), "enough": bool(len(own) >= FEW), "height_m": stands_to(bands),
            "bands": [int(b) for b in bands]}


CELL_FEW = 8  # a cell with fewer points above it is left as the map has it: stray points say nothing


def cell_heights(points: np.ndarray, shape: tuple[int, int], res: float, ox: float, oy: float) -> np.ndarray:
    """How high things stand above each cell of the map: the height 9 of 10 of the points above it are under
    (one stray point high up does not make a cell tall); NaN where fewer than CELL_FEW points fell."""
    rows = shape[0] - 1 - np.floor((points[:, 1] - oy) / res).astype(int)
    cols = np.floor((points[:, 0] - ox) / res).astype(int)
    ok = (rows >= 0) & (rows < shape[0]) & (cols >= 0) & (cols < shape[1])
    cell, z = rows[ok] * shape[1] + cols[ok], points[ok, 2]
    order = np.lexsort((z, cell))
    cell, z = cell[order], z[order]
    first = np.flatnonzero(np.r_[True, cell[1:] != cell[:-1]])
    count = np.diff(np.r_[first, len(cell)])
    top = np.full(shape[0] * shape[1], np.nan)
    enough = count >= CELL_FEW
    top[cell[first[enough]]] = z[first[enough] + (count[enough] * 9) // 10]
    return top.reshape(shape)


SURFACE_M = (0.55, 0.95)  # a table top's underside is looked for between these heights...
UNDER_M = (0.1, 0.5)  # ...with little beneath it, down here: a wall has points at every height, a table has legs
UNDER_SHARE = 0.5  # at most this many points beneath, for one in the band
SURFACE_MIN_M2 = 0.3  # smaller patches are no table
LEVEL_M, LEVEL_SHARE = 0.2, 0.5  # a top is level: this share of all that is above its cells lies within this much height
JOIN_CELLS = 2  # patches of top no further apart than twice this many cells are one top: a gap the camera left
TOP_THICK_M = 0.03  # the depth camera looks up from the floor and sees the underside: the top is this much higher


def _count(points: np.ndarray, lo: float, hi: float, shape: tuple[int, int], res: float, ox: float, oy: float) -> np.ndarray:
    q = points[(points[:, 2] >= lo) & (points[:, 2] < hi)]
    rows = shape[0] - 1 - np.floor((q[:, 1] - oy) / res).astype(int)
    cols = np.floor((q[:, 0] - ox) / res).astype(int)
    ok = (rows >= 0) & (rows < shape[0]) & (cols >= 0) & (cols < shape[1])
    n = np.zeros(shape, int)
    np.add.at(n, (rows[ok], cols[ok]), 1)
    return n


def _patches(points: np.ndarray, shape: tuple[int, int], res: float, ox: float, oy: float, band: tuple[float, float],
             beneath: tuple[float, float], join: int, least_m2: float, level_m: float, level_share: float, upto: float = TOP_M) -> list[dict]:
    """Level patches at some height with little beneath them: cells with points in BAND and at most UNDER_SHARE as
    many in BENEATH, thin streaks taken out, patches JOIN cells apart put together, LEAST_M2 large at least, and
    level: LEVEL_SHARE of the points above them (up to UPTO) lie within LEVEL_M of height. Each with its cells,
    its box and the height its points lie at."""
    n, under = _count(points, *band, shape, res, ox, oy), _count(points, *beneath, shape, res, ox, oy)
    top = (n >= CELL_FEW) & (under <= UNDER_SHARE * n)
    core = top.copy()
    for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):  # thin streaks go: a cell stays with its four neighbours
        core &= np.roll(np.roll(top, dr, 0), dc, 1)
    kept = candidates.grown(core, 1) & top
    groups = candidates.grouped(candidates.grown(kept, join) if join else kept)  # patches a gap apart are one
    groups[~kept] = 0
    rows = shape[0] - 1 - np.floor((points[:, 1] - oy) / res).astype(int)
    cols = np.floor((points[:, 0] - ox) / res).astype(int)
    ok = (rows >= 0) & (rows < shape[0]) & (cols >= 0) & (cols < shape[1]) & (points[:, 2] < upto)
    of = np.zeros(len(points), int)
    of[ok] = groups[rows[ok], cols[ok]]
    out = []
    for g in range(1, groups.max() + 1):
        r, c = np.nonzero(groups == g)
        if len(r) * res * res < least_m2:
            continue
        z = np.sort(points[of == g, 2])
        inside = np.searchsorted(z, z + level_m) - np.arange(len(z))  # points within level_m above each
        low = int(np.argmax(inside))
        if inside[low] < level_share * len(z):
            continue
        out.append({"cells": np.column_stack((ox + (c + 0.5) * res, oy + (shape[0] - 1 - r + 0.5) * res)),
                    "height_m": float(np.median(z[low:low + inside[low]])), "level_share": float(inside[low] / len(z))})
    return out


def _named(letter: str, patches: list[dict], res: float) -> list[dict]:
    """Patches with their boxes, each named by where it is, to the 10 cm: more captures do not rename it."""
    def tenths(v: float) -> str:
        return f"{'m' if v < 0 else ''}{abs(int(round(v * 10)))}"
    out = []
    for p in patches:
        box = candidates.boxed(p["cells"])
        length, width = box["length"] + res, box["width"] + res
        area = len(p["cells"]) * res * res
        out.append({"id": f"{letter}{tenths(box['x'])}_{tenths(box['y'])}", "x": round(box["x"], 3), "y": round(box["y"], 3),
                    "length": round(length, 3), "width": round(width, 3), "yaw": round(box["yaw"], 4),
                    "area_m2": round(area, 2), "fill": round(area / (length * width), 2),
                    "height_m": round(p["height_m"], 2), "level_share": round(p["level_share"], 2),
                    "cell_middles": [[round(float(x), 3), round(float(y), 3)] for x, y in p["cells"]]})
    return sorted(out, key=lambda t: (-t["y"], t["x"]))


def surfaces(points: np.ndarray, shape: tuple[int, int], res: float, ox: float, oy: float) -> list[dict]:
    """Table tops, which the lidar does not see (it finds the legs): level patches at table height with little
    beneath, each with its box and how high its top is. Two tables pushed together come out as one patch (`fill`
    tells how much of its box it covers): which are split is judged afterwards."""
    return surfaces_of([points], shape, res, ox, oy)


def surfaces_of(clouds: list[np.ndarray], shape: tuple[int, int], res: float, ox: float, oy: float) -> list[dict]:
    """Table tops as each capture found them by itself, those that share a cell put together: one capture sees the
    part of a top the chairs under it leave open. (The captures' points taken together first, the space under a top
    is no longer empty, chairs standing elsewhere each time: the office's L-shaped table was no top at all then.)"""
    tops: list[dict] = []
    for points in clouds:
        for p in _patches(points, shape, res, ox, oy, SURFACE_M, UNDER_M, JOIN_CELLS, SURFACE_MIN_M2, LEVEL_M, LEVEL_SHARE):
            p = {**p, "at": {(round(float(x), 3), round(float(y), 3)) for x, y in p["cells"]}, "seen": [p]}
            same = [t for t in tops if t["at"] & p["at"]]
            tops = [t for t in tops if not t["at"] & p["at"]]
            tops.append({"at": p["at"].union(*(t["at"] for t in same)),
                         "seen": p["seen"] + [q for t in same for q in t["seen"]]})
    return _named("t", [{"cells": np.array(sorted(t["at"])),
                         "height_m": float(np.mean([q["height_m"] for q in t["seen"]])) + TOP_THICK_M,
                         "level_share": float(min(q["level_share"] for q in t["seen"]))} for t in tops], res)


SEAT_M = (0.30, 0.52)  # a chair's seat, seen from beneath, lies between these heights...
SEAT_UNDER_M = (0.13, 0.27)  # ...with only its column beneath, above the feet
SEAT_MIN_M2 = 0.12
SEAT_NARROW_M = 0.55  # a patch narrower than this is no seat: a desk's front panel hangs through the same heights
SEAT_APART_M = 0.5  # the middles of two seats are at least this far apart
SEAT_PITCH_M = 0.6  # chairs side by side stand this far apart: a row of seats in one patch is cut this often


def seats(points: np.ndarray, shape: tuple[int, int], res: float, ox: float, oy: float) -> list[dict]:
    """Chair seats, found as table tops are, lower down; how level they are tells nothing (a seat's underside is
    its mechanism), so that is not asked. A row of chairs side by side is one patch: it is cut along its length
    into as many seats as chairs fit in it, which is a count by size, not by sight."""
    out = []
    for p in _patches(points, shape, res, ox, oy, SEAT_M, SEAT_UNDER_M, 0, SEAT_MIN_M2, LEVEL_M, 0.0, SEAT_M[1]):
        box = candidates.boxed(p["cells"])
        if min(box["length"], box["width"]) + res < SEAT_NARROW_M:
            continue
        long_way = box["yaw"] + (0.0 if box["length"] >= box["width"] else math.pi / 2)
        along = p["cells"] @ np.array([math.cos(long_way), math.sin(long_way)])
        n = max(1, int(round((np.ptp(along) + res) / SEAT_PITCH_M)))
        part = np.minimum((along - along.min()) / (np.ptp(along) + 1e-9) * n, n - 1e-9).astype(int)
        out += [{**p, "cells": p["cells"][part == i]} for i in range(n) if (part == i).sum() >= 3]
    kept = []  # two chairs do not stand in one another: of seats too near each other the larger stays
    for p in sorted(out, key=lambda p: -len(p["cells"])):
        if all(np.hypot(*(p["cells"].mean(0) - q["cells"].mean(0))) >= SEAT_APART_M for q in kept):
            kept.append(p)
    return _named("s", kept, res)


def picture(points: np.ndarray, site: Path, tops: list[dict] = ()) -> None:
    """heights.png: the scene's map with how high things stand above each cell, from blue (the floor) to red
    (TOP_M)."""
    pgm = np.array(Image.open(site / "nav" / "map.pgm"))
    meta = yaml.safe_load((site / "nav" / "map.yaml").read_text(encoding="utf-8"))
    res, (ox, oy, _) = float(meta["resolution"]), meta["origin"]
    top = cell_heights(points, pgm.shape, res, ox, oy)
    im = np.repeat(pgm[:, :, None], 3, axis=2).astype(np.uint8)
    seen = ~np.isnan(top)
    h = np.clip(top[seen] / TOP_M, 0.0, 1.0)
    im[seen] = np.column_stack((255 * h, 255 * (1 - np.abs(2 * h - 1)), 255 * (1 - h))).astype(np.uint8)
    big = Image.fromarray(im).resize((pgm.shape[1] * 4, pgm.shape[0] * 4), Image.NEAREST)
    d = ImageDraw.Draw(big)
    for t in tops:  # each table top's box and id
        c, s = math.cos(t["yaw"]), math.sin(t["yaw"])
        corners = [((t["x"] + c * a * t["length"] / 2 - s * b * t["width"] / 2 - ox) / res * 4,
                    (pgm.shape[0] - (t["y"] + s * a * t["length"] / 2 + c * b * t["width"] / 2 - oy) / res) * 4)
                   for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
        d.polygon(corners, outline=(0, 0, 0))
        d.text(((t["x"] - ox) / res * 4, (pgm.shape[0] - (t["y"] - oy) / res) * 4), t["id"], fill=(0, 0, 0))
    big.save(site / "heights.png")


def write(src: Source, run_ids: list[str], site: Path, tops_too: list[str] = ()) -> dict:
    """RUN_IDS: runs of the source with depth, each of some part of the site; their points are taken together.
    TOPS_TOO: more runs, looked at for table tops only: tables stay where chairs do not, and a capture by day, the
    chairs pulled out, sees more of a top than the night's the site is built from."""
    clouds = []
    for run_id in [*run_ids, *tops_too]:
        run = src.run(run_id)
        if not run.has_depth():
            sys.exit(f"{run_id} has no depth (depth.ply, or depth/ and depth.csv)")
        points = run.depth_points()
        clouds.append(points[points[:, 2] < TOP_M])
    points = np.vstack(clouds[:len(run_ids)])
    found = json.loads((site / "candidates.json").read_text(encoding="utf-8"))["candidates"]
    profiles = {c["id"]: profile(points, c) for c in found}
    judged = site / "judgments.json"
    if judged.exists():  # a part judged apart from the thing it stands with has a height of its own, by its key
        cut = json.loads((site / "candidates.json").read_text(encoding="utf-8"))
        res = float(yaml.safe_load((site / "nav" / "map.yaml").read_text(encoding="utf-8"))["resolution"])
        for key, j in json.loads(judged.read_text(encoding="utf-8"))["candidates"].items():
            got = candidates.part(j, [*cut["candidates"], *cut["walls"]], res) if j.get("part") else None
            if got:
                profiles[key] = profile(points, got)
    (site / "cloud.json").write_text(json.dumps({"runs": run_ids, "points": int(len(points)), "band_m": BAND_M,
                                                 "candidates": profiles}, indent=1), encoding="utf-8")
    pgm = Image.open(site / "nav" / "map.pgm")
    meta = yaml.safe_load((site / "nav" / "map.yaml").read_text(encoding="utf-8"))
    tops = surfaces_of(clouds, (pgm.height, pgm.width), float(meta["resolution"]), *meta["origin"][:2])
    sat = seats(points, (pgm.height, pgm.width), float(meta["resolution"]), *meta["origin"][:2])
    (site / "surfaces.json").write_text(json.dumps({"runs": run_ids, "tops_too": list(tops_too), "surfaces": tops, "seats": sat}, ensure_ascii=False, indent=1),
                                        encoding="utf-8")
    picture(points, site, tops + sat)
    return {"points": int(len(points)), "candidates_with_enough": sum(p["enough"] for p in profiles.values()),
            "table_tops": len(tops), "seats": len(sat)}
