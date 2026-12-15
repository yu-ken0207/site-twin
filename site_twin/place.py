"""A source in a frame of its own (a phone's scan begins where the phone was) put into the frame of a site already
built: its poses turned and moved so that what it saw stands where the site's map has it.

That is what lets a scene built from a phone be judged like any other: driven along a real robot's run in the
site's frame, its lidar compared with the robot's.
"""
from __future__ import annotations

import csv
import math
import os
import shutil
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml

from . import cells, navmap, occupancy, source

COARSE_CELLS = 1024  # a map larger than this many cells across is searched first on cells pooled to it
COARSE_DEG = 1.0  # every such turn is tried, at every shift of a cell
FINE_DEG = ((0.5, 0.05), (0.05, 0.005))  # then the turn is searched round the best: span and step (deg), twice
FINE_TIMES, FINE_WITHIN_M = 20, 0.30  # ...the shift at each fitted by pulling every cell to the nearest on the map within this
OTHERWISE_DEG = 20  # a fit turned more than this from the best is another fit
NEAR_M = 0.10  # a cell stands where the map has it if something stands on the map within this
LAID_ALREADY = 0.8  # this share of the cells on the map as they come, the turn and shift round there only are looked for


KEPT = ".before-place"  # each file rewritten is kept beside itself under this ending


@dataclass
class Onto:
    """The map points are laid on: for every cell, which of its cells with something standing is nearest."""
    occ: np.ndarray
    resolution: float
    origin: tuple[float, float]
    label: np.ndarray
    stands: np.ndarray

    @staticmethod
    def of(pgm: np.ndarray, resolution: float, origin: tuple[float, float]) -> Onto:
        import cv2
        occ = (pgm == navmap.OCCUPIED).astype(np.uint8)
        _, label = cv2.distanceTransformWithLabels(1 - occ, cv2.DIST_L2, 5, labelType=cv2.DIST_LABEL_PIXEL)
        rows, cols = np.nonzero(occ)
        stands = np.zeros((label.max() + 1, 2))
        stands[label[rows, cols]] = np.column_stack((origin[0] + (cols + 0.5) * resolution,
                                                     origin[1] + (occ.shape[0] - 1 - rows + 0.5) * resolution))
        return Onto(occ, resolution, origin, label, stands)

    def nearest(self, q: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """How far each point is from the nearest cell with something standing, and where that is."""
        h, w = self.occ.shape
        col = np.floor((q[:, 0] - self.origin[0]) / self.resolution).astype(int)
        row = h - 1 - np.floor((q[:, 1] - self.origin[1]) / self.resolution).astype(int)
        ok = (row >= 0) & (row < h) & (col >= 0) & (col < w)
        to = np.zeros((len(q), 2))
        to[ok] = self.stands[self.label[row[ok], col[ok]]]
        return np.where(ok, np.hypot(q[:, 0] - to[:, 0], q[:, 1] - to[:, 1]), np.inf), to  # off the map: nowhere near


def _turned(p: np.ndarray, yaw: float) -> np.ndarray:
    return p @ cells.turn_z(yaw)[:2, :2].T


def _coarse(onto: Onto, centred: np.ndarray, clear: np.ndarray):
    """For a turn (deg), the shift of a whole cell that lands most of the cells within a cell of one of the map's,
    less the cells the source saw CLEAR that land on one (a room laid in another room of the same size has its
    floor across that room's walls and tables): that count, the turn and the shift (of the points centred and
    turned)."""
    import cv2
    occ = onto.occ
    k = max(1, math.ceil(max(occ.shape) / COARSE_CELLS))  # a large map searched on cells k times the size
    if k > 1:
        h, w = (-(-v // k) for v in occ.shape)
        occ = np.pad(occ, ((0, h * k - occ.shape[0]), (0, w * k - occ.shape[1]))).reshape(h, k, w, k).max(axis=(1, 3))
    res = onto.resolution * k
    h, w = occ.shape
    near = cv2.dilate(occ, np.ones((3, 3), np.uint8)).astype(np.float32)  # a wider band cannot tell one degree from the next
    n = 1 << int(math.ceil(math.log2(max(h, w) * 2)))
    target = np.fft.rfft2(near[::-1], (n, n))  # the map with its rows upwards, as the points are laid
    stands = np.fft.rfft2(occ[::-1].astype(np.float32), (n, n))

    def gridded(p: np.ndarray, lo: np.ndarray) -> np.ndarray:
        ij = np.unique(np.floor((p - lo) / res).astype(int), axis=0)
        ij = ij[(ij >= 0).all(axis=1) & (ij < n).all(axis=1)]
        grid = np.zeros((n, n), np.float32)
        grid[ij[:, 1], ij[:, 0]] = 1
        return np.fft.rfft2(grid)

    def laid(deg: float):
        p, q = _turned(centred, math.radians(deg)), _turned(clear, math.radians(deg))
        lo = np.minimum(p.min(axis=0), q.min(axis=0)) if len(q) else p.min(axis=0)
        score = np.fft.irfft2(target * np.conj(gridded(p, lo)), (n, n))  # for every shift, how many cells land near one
        if len(q):
            score -= np.fft.irfft2(stands * np.conj(gridded(q, lo)), (n, n))
        r, c = np.unravel_index(int(np.argmax(score)), score.shape)
        best = float(score[r, c])
        r, c = (r if r < n // 2 else r - n), (c if c < n // 2 else c - n)
        # the map's top row is at the same height pooled or not: counted from the bottom, the pooled one starts lower
        bottom = onto.origin[1] + (onto.occ.shape[0] - h * k) * onto.resolution
        return best, deg, np.array([onto.origin[0] + c * res, bottom + r * res]) - lo
    return laid


def _settled(onto: Onto, centred: np.ndarray, yaw: float, shift: np.ndarray):
    """At that turn, the shift that brings the cells nearest their nearest on the map, and how far they are left."""
    for _ in range(FINE_TIMES):
        d, to = onto.nearest(_turned(centred, yaw) + shift)
        ok = d <= FINE_WITHIN_M
        if not ok.any():
            break
        step = (to[ok] - _turned(centred[ok], yaw) - shift).mean(axis=0)
        shift = shift + step
        if np.abs(step).max() < 1e-5:
            break
    return float(np.minimum(onto.nearest(_turned(centred, yaw) + shift)[0], FINE_WITHIN_M).mean()), yaw, shift


def _fine(onto: Onto, centred: np.ndarray, laid, deg: float) -> tuple[float, np.ndarray, float]:
    """Round a coarse turn, the turn and shift that lay the cells best, and the share of them then within NEAR_M
    of something standing on the map. Nearest-cell fitting of turn and shift together settles a little off on
    straight walls (each cell is pulled to a cell, not to the wall): the turn is searched, the shift fitted at each."""
    _, deg, shift = max((laid(deg + d) for d in np.arange(-COARSE_DEG, COARSE_DEG + 1e-9, COARSE_DEG / 10)), key=lambda t: t[0])
    yaw = math.radians(deg)
    for span, step in FINE_DEG:
        _, yaw, shift = min((_settled(onto, centred, yaw + math.radians(a), shift) for a in np.arange(-span, span + 1e-9, step)),
                            key=lambda t: t[0])
    return yaw, shift, float((onto.nearest(_turned(centred, yaw) + shift)[0] <= NEAR_M).mean())


def fit(points: np.ndarray, pgm: np.ndarray, resolution: float, origin: tuple[float, float],
        clear: np.ndarray | None = None, as_they_are: bool = False) -> dict:
    """The turn and shift (yaw, x, y) that lay POINTS (x, y: where a source found something standing) on the map's
    occupied cells: as many as can be within NEAR_M of one, and as few as can be of CLEAR (where it saw the floor
    clear) on one. Also the share for the best fit turned otherwise,
    fitted as finely and counted the same way (a room alike both ways round fits as well turned 180 degrees: then
    the two shares are close, and the fit cannot be trusted)."""
    onto = Onto.of(pgm, resolution, origin)
    centre = points.mean(axis=0)
    centred = points - centre
    if as_they_are:  # AS_THEY_ARE: most likely laid already (a scene built on the robot's own map). Taken as they
        # are when most lie on the map so: pulled to the nearest, a long corridor slides them along its walls
        share = float((onto.nearest(points)[0] <= NEAR_M).mean())
        if share >= LAID_ALREADY:
            return {"yaw": 0.0, "x": 0.0, "y": 0.0, "share_on_the_map": round(share, 3), "share_turned_otherwise": None}
    laid = _coarse(onto, centred, (clear if clear is not None else np.zeros((0, 2))) - centre)
    tries = [laid(deg) for deg in np.arange(0.0, 360.0, COARSE_DEG)]
    best = max(tries, key=lambda t: t[0])
    others = [t for t in tries if abs((t[1] - best[1] + 180) % 360 - 180) > OTHERWISE_DEG]
    yaw, shift, share = _fine(onto, centred, laid, best[1])
    otherwise = _fine(onto, centred, laid, max(others, key=lambda t: t[0])[1])[2]
    move = shift - _turned(centre[None], yaw)[0]  # of the points as they came: p turned by yaw, then moved by this
    return {"yaw": math.remainder(yaw, math.tau), "x": float(move[0]), "y": float(move[1]),
            "share_on_the_map": round(share, 3), "share_turned_otherwise": round(otherwise, 3)}


def _moved(path: Path, turn: np.ndarray, at: np.ndarray):
    """A file of the source as it reads once turned and moved: the rows of photos.csv or depth.csv (each with its
    pose in space), or the points of depth.ply."""
    if path.suffix == ".ply":
        return source.read_ply(path) @ turn.T + at
    with path.open(newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    for n, row in enumerate(rows):
        pose = source.held(row)
        if pose is None:
            raise SystemExit(f"{path} row {n + 1} has no pose in space (x, y, z, qx, qy, qz, qw): only a source "
                             "whose sensors carry their own poses can be placed (docs/INPUT_SPEC.md 4.7)")
        R, t = pose
        x, y, _ = turn @ t + at
        row.update(x=round(float(x), 4), y=round(float(y), 4),
                   **{k: round(float(v), 6) for k, v in zip(("qx", "qy", "qz", "qw"), source.space_q(turn @ R))})
    return rows


def write(src: source.Source, runs: list[str], onto: Path) -> dict:
    """The source's poses and point clouds rewritten into the frame of the site ONTO (its nav map), fitted on what
    RUNS saw. Each file rewritten is kept as it was beside itself (KEPT); a rewriting that stopped halfway is
    undone from those before anything else."""
    if (src.site.get("from") or {}).get("placed_on"):
        raise SystemExit(f"{src.dir} is placed on {src.site['from']['placed_on']} already")
    if (src.dir / "map").is_dir():
        raise SystemExit(f"{src.dir} has a map of its own: its runs are in that map's frame")
    for kept in sorted(src.dir.glob(f"runs/*/*{KEPT}")):
        os.replace(kept, kept.with_name(kept.name[:-len(KEPT)]))
    box, occupied, clear = occupancy.agreed([(r, src.run(r).lidar()) for r in runs], src.body)

    def middles(which: np.ndarray) -> np.ndarray:
        i, j = np.nonzero(which)
        return np.column_stack(((i + box[0] + 0.5) * cells.CELL, (j + box[1] + 0.5) * cells.CELL))
    points = middles(occupied)
    meta = yaml.safe_load((onto / "nav" / "map.yaml").read_text(encoding="utf-8"))
    pgm, _, _ = navmap.read(onto / "nav")
    got = fit(points, pgm, float(meta["resolution"]), (float(meta["origin"][0]), float(meta["origin"][1])), middles(clear))
    turn, at = cells.turn_z(got["yaw"]), np.array([got["x"], got["y"], 0.0])
    files = [p for p in sorted(src.dir.glob("runs/*/*")) if p.name in ("photos.csv", "depth.csv", "depth.ply")]
    moved = {p: _moved(p, turn, at) for p in files}  # all worked out before any is written
    for path, new in moved.items():
        shutil.copy2(path, path.with_name(path.name + KEPT), follow_symlinks=True)
        if path.suffix == ".ply":
            path.unlink()  # a link to somebody else's cloud is not written through
            source.write_ply(path, new)
        elif new:
            source.write_csv(path, list(new[0]), [list(row.values()) for row in new])
    site = dict(src.site)
    if site.get("start"):
        x, y, yaw = site["start"]
        sx, sy, _ = turn @ np.array([x, y, 0.0]) + at
        site["start"] = [round(float(sx), 3), round(float(sy), 3), round(math.remainder(yaw + got["yaw"], math.tau), 3)]
    site["from"] = {**(site.get("from") or {}), "placed_on": str(onto), "placed": {k: round(got[k], 4) for k in ("x", "y", "yaw")}}
    (src.dir / "site.yaml").write_text(yaml.safe_dump(site, sort_keys=False, allow_unicode=True), encoding="utf-8")
    return {**got, "source": str(src.dir), "onto": str(onto), "cells": int(len(points))}
