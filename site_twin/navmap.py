"""The Nav2 map that goes with the structure layer (Site Scene Spec, Collision Completeness): occupied exactly where the scene has
something standing, free and unknown as on the robot's map, on the map's own grid and frame."""
from __future__ import annotations

from pathlib import Path

import numpy as np
import yaml
from PIL import Image

from .cells import CELL
from .occupancy import Occupancy
from .source import FREE, OCCUPIED, UNKNOWN, Map


ON_THE_LINE = 1e-6  # of a cell


def grid(m: Map, occ: Occupancy) -> np.ndarray:
    pgm = np.full(m.occupancy.shape, UNKNOWN, np.uint8)
    pgm[m.occupancy != 2] = FREE  # the map's occupied cells too: the patrols may have seen them clear
    h, w = pgm.shape
    # a box whose middle lies on the line between two of the map's cells (the runs' cells half a cell off the
    # map's, as in the garage) goes to the same side every time: left to rounding, every other row of a wall was
    # left free
    middles = np.vstack((occ.middles, occ.low[:, :2] + CELL / 2))  # what the lidar looks over stands in the way as well
    cols = np.floor((middles[:, 0] - m.origin_x) / m.resolution + ON_THE_LINE).astype(int)
    rows = h - 1 - np.floor((middles[:, 1] - m.origin_y) / m.resolution + ON_THE_LINE).astype(int)
    ok = (rows >= 0) & (rows < h) & (cols >= 0) & (cols < w)
    pgm[rows[ok], cols[ok]] = OCCUPIED
    return pgm


def write(m: Map, occ: Occupancy, out: Path) -> dict:
    out.mkdir(parents=True, exist_ok=True)
    pgm = grid(m, occ)
    Image.fromarray(pgm).save(out / "map.pgm")
    (out / "map.yaml").write_text(yaml.safe_dump(
        {"image": "map.pgm", "mode": "trinary", "resolution": float(m.resolution),
         "origin": [float(m.origin_x), float(m.origin_y), 0.0], "negate": 0, "occupied_thresh": 0.65,
         "free_thresh": 0.25}), encoding="utf-8")
    return {"free": int((pgm == FREE).sum()), "occupied": int((pgm == OCCUPIED).sum())}


def read(nav: Path) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """The map NAV holds, and the middle of each of its cells (x, y)."""
    pgm = np.array(Image.open(nav / "map.pgm"))
    meta = yaml.safe_load((nav / "map.yaml").read_text(encoding="utf-8"))
    res, (ox, oy, _) = meta["resolution"], meta["origin"]
    rows, cols = np.indices(pgm.shape)
    return pgm, ox + (cols + 0.5) * res, oy + (pgm.shape[0] - 1 - rows + 0.5) * res


def clear(nav: Path, x: float, y: float, radius: float) -> bool:
    """Whether the map NAV holds is free floor everywhere within RADIUS of (x, y)."""
    pgm, cx, cy = read(nav)
    near = np.hypot(cx - x, cy - y) <= radius
    return bool(near.any() and (pgm[near] == FREE).all())
