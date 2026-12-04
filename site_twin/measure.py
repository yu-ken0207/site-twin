"""A site's pieces against a measurement they were not made from (Site Scene Spec, Geometric Accuracy): where another run's lidar
finds each piece, and how large. A cell that run found standing counts for the piece nearest it, and for none when
the site's structure holds it. The pieces came out of the runs the site was built from, so those cannot
judge them; a run from another day can, and it also tells when a piece has since been moved or taken away.
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np

from . import candidates, navmap, occupancy
from .cells import CELL, Snapshot
from .source import Source

MAX_M = 0.05  # Site Scene Spec, Geometric Accuracy
# ...but for chairs, of which the lidar finds the legs it happens to see between the others': the same 24 chairs'
# boxes on two nights with nobody in (2026-11-20, -21) lay this far apart and differed this much in size at the 90th
# percentile, and their seats in the depth cloud agreed less still (place, size)
MAX_BY_KIND = {"chair": (0.11, 0.18)}
ROUND_M = 0.2  # the run's cells this near a piece's box are taken for the piece, unless another piece is nearer
SEEN_SHARE = 0.5  # a run that saw less than this much of a piece's place does not judge it
FEW = 3  # fewer cells than this standing there: the piece is not there


def within(p: dict, xy: np.ndarray, grow: float) -> np.ndarray:
    dx, dy = xy[:, 0] - p["x"], xy[:, 1] - p["y"]
    c, s = math.cos(p["yaw"]), math.sin(p["yaw"])
    return (np.abs(c * dx + s * dy) <= p["length"] / 2 + grow) & (np.abs(-s * dx + c * dy) <= p["width"] / 2 + grow)


def away(p: dict, xy: np.ndarray) -> np.ndarray:
    """How far each point is from a piece's box (0 inside it)."""
    dx, dy = xy[:, 0] - p["x"], xy[:, 1] - p["y"]
    c, s = math.cos(p["yaw"]), math.sin(p["yaw"])
    return np.hypot(np.maximum(np.abs(c * dx + s * dy) - p["length"] / 2, 0),
                    np.maximum(np.abs(-s * dx + c * dy) - p["width"] / 2, 0))


def nearest(pieces: list[dict], xy: np.ndarray) -> np.ndarray:
    """Which piece each point is nearest to: chairs stand closer together than ROUND_M, and a cell is one's only."""
    return np.argmin([away(lidar_sees(p), xy) for p in pieces], axis=0)


def structure(nav: Path, pieces: list[dict]) -> np.ndarray:
    """The middles of the cells the site's map holds that are no piece's: walls, and what was left with them."""
    pgm, cx, cy = navmap.read(nav)
    held = np.column_stack((cx[pgm == navmap.OCCUPIED], cy[pgm == navmap.OCCUPIED]))
    return held[~np.any([within(lidar_sees(p), held, CELL) for p in pieces], axis=0)]


def of_structure(held: np.ndarray, xy: np.ndarray) -> np.ndarray:
    """Which points lie on the structure (a wall a chair stands against), to within a cell: the map's cells and a
    run's lie half a cell apart."""
    walls = {(int(i), int(j)) for i, j in np.floor(held / CELL)}
    return np.array([any((i + di, j + dj) in walls for di in (-1, 0, 1) for dj in (-1, 0, 1))
                     for i, j in np.floor(xy / CELL).astype(int)], bool).reshape(len(xy))


def lidar_sees(p: dict) -> dict:
    """What of a piece the lidar finds: its own box, or for a table, which stands on legs, the box round those; so
    too for a door's leaf, thinner than a cell: the box round the cells it was found in. A chair's base is made by
    its class where the chair was put: there, as large as its feet were found. Measured by its feet as found, a
    chair whose base was put 18 cm out from them passed, and a route touched it (the office, 2026-12-04)."""
    if not (p.get("stands_on_legs") or p.get("door")):
        return p
    box = candidates.boxed(np.array(p["cells"], float))
    box = {**box, "length": box["length"] + CELL, "width": box["width"] + CELL}
    return {**box, "x": p["x"], "y": p["y"]} if p.get("kind") == "chair" else box


def piece(p: dict, standing: np.ndarray, seen: np.ndarray) -> dict:
    """One piece against the middles of the cells a run found standing nearest it and of all the cells it saw."""
    p = lidar_sees(p)
    looked = within(p, seen, ROUND_M)
    reach = (p["length"] + 2 * ROUND_M) * (p["width"] + 2 * ROUND_M) / CELL ** 2
    if looked.sum() < SEEN_SHARE * reach:
        return {"found": "not seen"}
    mid = standing[within(p, standing, ROUND_M)]
    if len(mid) < FEW:
        return {"found": "nothing stands there"}
    box = candidates.boxed(mid)
    sides = sorted((box["length"] + CELL, box["width"] + CELL))
    return {"found": "there", "place_m": round(math.hypot(box["x"] - p["x"], box["y"] - p["y"]), 3),
            "size_m": round(max(abs(a - b) for a, b in zip(sides, sorted((p["length"], p["width"])))), 3),
            "x": round(box["x"], 3), "y": round(box["y"], 3), "length": round(sides[1], 3), "width": round(sides[0], 3)}


def _run(manifest: dict, run_dir: Path) -> tuple[str, np.ndarray, np.ndarray]:
    """A run of the source (SOURCE/runs/<name>): its name and the middles of the cells it found standing and of
    all the cells it saw."""
    run_dir = Path(run_dir)
    run = Source(run_dir.parent.parent).run(run_dir.name)  # the source's site.yaml says how its sensors are mounted
    name, rows = run.name, run.lidar()
    if name in manifest["runs"]:
        sys.exit(f"the site was built from {name}: its pieces cannot be judged on it")
    both = np.vstack([rows[k][:, :2] for k in ("hits", "free")])
    box = (int(both[:, 0].min()), int(both[:, 1].min()), int(both[:, 0].max()), int(both[:, 1].max()))
    snap = Snapshot.of(name, rows, box)
    snap.occ[occupancy.off_the_peak(rows["hits"], box, snap.occ.shape)] = False  # as the site's own runs are read
    if "track" in rows:  # a sensor held in the hand leaves none
        stood = occupancy.under_body(rows["track"], tuple(manifest["robot_body"]), box, snap.occ.shape)
        snap.occ[stood], snap.free[stood] = False, True

    def middles(cells: np.ndarray) -> np.ndarray:
        i, j = np.nonzero(cells)
        return np.column_stack(((i + box[0] + 0.5) * CELL, (j + box[1] + 0.5) * CELL))
    return name, middles(snap.occ), middles(snap.occ | snap.free)


def judged(saw: list[dict], most: tuple[float, float]) -> dict:
    """The one of a piece's measurements (each by a run that saw its place, in the runs' order) it is judged by: the
    first, or when that one finds it off, the first that finds it within MOST (place, size). The others go with it."""
    within_it = [g for g in saw if g["found"] == "there" and g["place_m"] <= most[0] and g["size_m"] <= most[1]]
    got = dict((within_it or saw)[0])
    if len(saw) > 1:
        got["by_other_runs"] = [{k: g[k] for k in ("run", "found", "place_m", "size_m") if k in g}
                                for g in saw if g is not (within_it or saw)[0]]
    return got


def write(site: Path, run_dirs: list[Path]) -> dict:
    """Each piece against the runs that saw its place (a capture sees one room): the first of them, or when that one
    finds it off, the first that finds it within what is allowed. One run's view of a chair's legs is off one time
    in ten with nothing moved (MAX_BY_KIND); the others that measured it are kept beside it."""
    manifest = json.loads((site / "site.json").read_text(encoding="utf-8"))
    runs = [_run(manifest, d) for d in run_dirs]
    listed = json.loads((site / "pieces.json").read_text(encoding="utf-8"))["pieces"]
    held = structure(site / "nav", listed)
    runs = [(name, standing[~of_structure(held, standing)], seen) for name, standing, seen in runs]
    runs = [(name, standing, seen, nearest(listed, standing)) for name, standing, seen in runs]
    pieces = {}
    for k, p in enumerate(listed):
        most = MAX_BY_KIND.get(p.get("kind"), (MAX_M, MAX_M))
        saw = [{**got, "run": name} for name, standing, seen, whose in runs
               if (got := piece(p, standing[whose == k], seen))["found"] != "not seen"]
        if not saw:
            pieces[p["name"]] = {"found": "not seen"}
            continue
        pieces[p["name"]] = got = judged(saw, most)
        if got["found"] == "there":
            got["max_place_m"], got["max_size_m"] = most
            # against the structure (a desk left with the walls): the cells there are taken from it with the
            # structure's, so where it is and how large cannot be told, only that it stands there
            got["beside_structure"] = bool((away(lidar_sees(p), held) <= ROUND_M).sum() >= FEW)
    out = {"runs": [name for name, *_ in runs], "max_m": MAX_M, "pieces": pieces}
    (site / "measured.json").write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    return out
