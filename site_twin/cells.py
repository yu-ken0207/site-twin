"""Lidar as cells: a run's scans counted on a grid of CELL m in the map's frame, cell (i, j) holding the points
with i * CELL <= x < (i + 1) * CELL and the same for y, and what a run found standing and free on a box of them.

The counting and its numbers are amr-cockpit's (coverage.Scans, compare.Snapshot), so that a run binned here and
one the cockpit binned as it drove mean the same.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

CELL = 0.05  # m
MIN_HITS = 3  # a cell is solid once the lidar hit it in this many scans (a passer-by rarely is)
FREE_M = 5.0  # free space is traced this far along each lidar ray
FREE_MIN = 2  # a cell is seen free once rays crossed it in this many scans, far more often than they ended on it
TOL = 2  # cells (10 cm): runs are localised a few centimetres apart

Box = tuple[int, int, int, int]


@dataclass
class Snapshot:
    """One run's lidar on a box of cells: where it found something, and where its rays passed freely."""
    run: str
    occ: np.ndarray
    free: np.ndarray

    @staticmethod
    def of(run: str, rows: dict[str, np.ndarray], box: Box) -> Snapshot:
        i0, j0, i1, j1 = box
        shape = (i1 - i0 + 1, j1 - j0 + 1)
        counts = {}
        for name in ("hits", "free"):
            a = np.zeros(shape, dtype=np.int64)
            r = rows.get(name)
            if r is not None and len(r):
                i, j = r[:, 0] - i0, r[:, 1] - j0
                ok = (i >= 0) & (i < shape[0]) & (j >= 0) & (j < shape[1])
                a[i[ok], j[ok]] = r[ok, 2]
            counts[name] = a
        occ = counts["hits"] >= MIN_HITS
        free = ~occ & (counts["free"] >= FREE_MIN) & (counts["free"] >= 4 * counts["hits"])
        return Snapshot(run, occ, free)


def dilate(a: np.ndarray, r: int) -> np.ndarray:
    """Cells within r (square) of a set one."""
    out = a.copy()
    h, w = a.shape
    for di in range(-r, r + 1):
        for dj in range(-r, r + 1):
            if not (di or dj):
                continue
            out[max(di, 0):h + min(di, 0), max(dj, 0):w + min(dj, 0)] |= \
                a[max(-di, 0):h + min(-di, 0), max(-dj, 0):w + min(-dj, 0)]
    return out


BIAS = 1 << 30  # a cell's two numbers as one that sorts as they do: each put past zero, the first in the high half
# (1 << 31 overflowed the high half into the sign: unpacked, a cell was off by 2**32, which a cast to int32 hid on
# ARM and not on x86)


def _rows(counted: dict[tuple[int, int], int]) -> np.ndarray:
    return np.array([(i, j, n) for (i, j), n in sorted(counted.items())], np.int32).reshape(-1, 3)


class Counts:
    """Scans counted cell by cell, once a scan: how often a return landed in a cell (hits), and how often a ray
    crossed it on the way to its return (free)."""
    FOLD = 4_000_000  # cells waiting are added into the counts when there are this many of them
    MARKED = 1_000_000  # one scan's cells are told apart on a grid of their own where that has no more cells than this

    def __init__(self):
        self._counted = {name: (np.zeros(0, np.int64), np.zeros(0, np.int64)) for name in ("hits", "free")}
        self._waiting: dict[str, list[np.ndarray]] = {"hits": [], "free": []}

    def count(self, name: str, i: np.ndarray, j: np.ndarray) -> None:
        """One scan's cells (i, j) into NAME's counts (hits, free), each once however often it is among them."""
        if len(i):
            i, j = i.astype(np.int64), j.astype(np.int64)
            i0, j0 = i.min(), j.min()
            wide, high = int(i.max() - i0) + 1, int(j.max() - j0) + 1
            if wide * high <= self.MARKED:  # close together (a scan's free cells are within FREE_M of the lidar):
                marked = np.zeros((wide, high), bool)  # each marked on a grid of its own, which is quicker than sorting
                marked[i - i0, j - j0] = True
                i, j = (v + low for v, low in zip(np.nonzero(marked), (i0, j0)))
                self._waiting[name].append(((i + BIAS) << 32) | (j + BIAS))
            else:
                self._waiting[name].append(np.unique(((i + BIAS) << 32) | (j + BIAS)))
            if sum(len(w) for w in self._waiting[name]) >= self.FOLD:
                self._fold(name)

    def _fold(self, name: str) -> None:
        if self._waiting[name]:
            cell, n = self._counted[name]
            new, k = np.unique(np.concatenate(self._waiting[name]), return_counts=True)
            both, at = np.unique(np.concatenate((cell, new)), return_inverse=True)
            self._counted[name] = both, np.bincount(at, np.concatenate((n, k)), len(both)).astype(np.int64)
            self._waiting[name] = []

    def add(self, pts: np.ndarray, origin: tuple[float, float]) -> None:
        """One scan's returns in the map's frame, from a lidar at ORIGIN."""
        pts = np.asarray(pts, dtype=float).reshape(-1, 2)
        if not len(pts):
            return
        self.count("hits", *np.floor(pts / CELL).astype(np.int64).T)
        vec = pts - np.asarray(origin, dtype=float)
        dist = np.hypot(vec[:, 0], vec[:, 1])
        far = dist > CELL
        vec, dist = vec[far], dist[far]
        if len(dist):
            s = np.arange(CELL / 2, FREE_M, CELL / 2)
            ray, step = np.nonzero(s[None, :] < (np.minimum(dist, FREE_M) - CELL)[:, None])  # stop a cell short of the return
            x = origin[0] + (vec[:, 0] / dist)[ray] * s[step]
            y = origin[1] + (vec[:, 1] / dist)[ray] * s[step]
            self.count("free", np.floor(x / CELL), np.floor(y / CELL))

    def rows(self) -> dict[str, np.ndarray]:
        """The counts as rows of (i, j, n), as a run's scans.npz keeps them."""
        out = {}
        for name in ("hits", "free"):
            self._fold(name)
            cell, n = self._counted[name]
            out[name] = np.column_stack(((cell >> 32) - BIAS, (cell & 0xFFFFFFFF) - BIAS, n)).astype(np.int32).reshape(-1, 3)
        return out


def turn_z(yaw: float) -> np.ndarray:
    """The rotation by YAW about the z axis."""
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def _mounted(mount) -> tuple[np.ndarray, np.ndarray]:
    """A sensor's frame to the robot's, from how it is mounted: (R, t), or x, y and yaw alone."""
    if len(mount) == 2:
        return np.asarray(mount[0], float).reshape(3, 3), np.asarray(mount[1], float).reshape(3)
    return turn_z(mount[2]), np.array([mount[0], mount[1], 0.0])


def on_the_map(points: np.ndarray, pose, R: np.ndarray, t: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """A sensor's points and the sensor itself in the map's frame (x, y, z), the robot at POSE (x, y, yaw)."""
    turn, at = turn_z(pose[2]), np.array([pose[0], pose[1], 0.0])
    return (points @ R.T + t) @ turn.T + at, turn @ t + at


def planar(angle_min: float, angle_step: float, ranges: np.ndarray, poses: np.ndarray,
           mount=(0.0, 0.0, 0.0)) -> dict[str, np.ndarray]:
    """A planar lidar's scans (RANGES: a row a scan, a beam a column, 0 where nothing came back) as cells. POSES:
    the robot's x, y, yaw at each scan; MOUNT: the lidar's x, y, yaw on the robot, or (R, t), its frame to the
    robot's (one mounted upside down sweeps the other way round)."""
    counts, (R, t) = Counts(), _mounted(mount)
    beams = angle_min + angle_step * np.arange(ranges.shape[1])
    for r, pose in zip(np.asarray(ranges, float), poses):
        ok = np.isfinite(r) & (r > 0)
        pts, origin = on_the_map(np.column_stack((r[ok] * np.cos(beams[ok]), r[ok] * np.sin(beams[ok]), np.zeros(int(ok.sum())))), pose, R, t)
        counts.add(pts[:, :2], (origin[0], origin[1]))
    return counts.rows()


SLICE_M = 0.05  # of a 3D lidar's points, those within this of the height asked for are what a planar lidar there sees
TURN_MAX = 0.2  # rad/s: a sweep takes a tenth of a second and its points come without times of their own, so one
# taken turning faster than this is smeared (0.5 rad/s: a metre at 20 m) and is left out


def sliced(sweeps, poses: np.ndarray, mount, height: float, reach: float | None = None) -> dict[str, np.ndarray]:
    """A 3D lidar's sweeps (each its points in the lidar's own frame) as the cells a planar lidar at HEIGHT above
    the floor would give (band). POSES: the robot's x, y, yaw at each sweep; MOUNT: the lidar on the robot."""
    R, t = _mounted(mount)
    return band((on_the_map(np.asarray(pts, float), pose, R, t) for pts, pose in zip(sweeps, poses)), height, reach)


def band(seen, height: float, reach: float | None = None) -> dict[str, np.ndarray]:
    """What a sensor saw in space as the cells a planar lidar at HEIGHT above the floor would give. SEEN: for each
    sweep or depth frame, its points and the sensor itself in the map's frame. A point within SLICE_M of that
    height is a hit, and a cell is seen free where a ray passed through that band on its way (a ray from a sensor
    held higher only says so of where it comes down through the band, not of all the floor beneath it). REACH:
    points farther than this are not used."""
    counts = Counts()
    s = np.arange(CELL / 2, FREE_M, CELL / 2)
    for p, o in seen:
        d = p - o
        flat = np.hypot(d[:, 0], d[:, 1])
        ok = (flat > CELL) & ((flat <= reach) if reach else True)
        ok &= (np.minimum(p[:, 2], o[2]) <= height + SLICE_M) & (np.maximum(p[:, 2], o[2]) >= height - SLICE_M)  # the rest never meet the band
        p, d, flat = p[ok], d[ok], flat[ok]
        hit = np.abs(p[:, 2] - height) <= SLICE_M
        counts.count("hits", *np.floor(p[hit, :2] / CELL).astype(np.int64).T)
        # where along each ray (as a share of it) it is within the band: between the two heights' crossings
        with np.errstate(divide="ignore", invalid="ignore"):
            a, b = (height - SLICE_M - o[2]) / d[:, 2], (height + SLICE_M - o[2]) / d[:, 2]
        level = np.abs(d[:, 2]) < 1e-9
        lo = np.where(level, 0.0, np.minimum(a, b))
        hi = np.where(level, np.where(np.abs(o[2] - height) <= SLICE_M, 1.0, -1.0), np.maximum(a, b))
        lo, hi = np.clip(lo, 0.0, 1.0) * flat, np.clip(hi, 0.0, 1.0) * flat - np.where(hit, CELL, 0.0)  # a cell short of a hit
        first, last = np.searchsorted(s, lo, side="right"), np.searchsorted(s, np.minimum(hi, FREE_M), side="left")
        n = np.maximum(last - first, 0)  # how many of the steps along each ray are within the band
        ray = np.repeat(np.arange(len(n)), n)
        step = np.arange(int(n.sum())) - np.repeat(np.cumsum(n) - n, n) + np.repeat(first, n)
        x = o[0] + (d[:, 0] / flat)[ray] * s[step]
        y = o[1] + (d[:, 1] / flat)[ray] * s[step]
        counts.count("free", np.floor(x / CELL), np.floor(y / CELL))
    return counts.rows()


LOW_M = 0.1  # what stands this high or higher is in a robot's way, though its lidar may look over it


def low(seen, lo: float, hi: float, reach: float | None = None) -> dict[str, np.ndarray]:
    """What stands lower than the slice a planar lidar would see (band), from the same SEEN: a cell is hit where a
    sweep has a point between LO and HI above the floor, and free where it met the floor there (a point lower than
    LO); tops gives, for each cell hit, the highest such point any sweep met (i, j, millimetres). A cone or a kerb
    a lidar mounted higher looks over is found this way, and how high it stands. A cell met right up to HI (within
    SLICE_M of it) is of something that goes on up into the slice, a wall or a pillar: it is no hit here, the slice
    says where that stands. Counted as hits, such cells were built beside every wall the two layers did not place
    alike (the garage with cones, 2026-11-26: 169 of them to the cones' 130)."""
    counts, cell_of, top_of = Counts(), [], []
    for p, o in seen:
        if reach:
            p = p[np.hypot(p[:, 0] - o[0], p[:, 1] - o[1]) <= reach]
        cell = np.floor(p[:, :2] / CELL).astype(np.int64)
        up = (p[:, 2] >= lo) & (p[:, 2] <= hi)
        counts.count("hits", *cell[up].T)
        counts.count("free", *cell[p[:, 2] < lo].T)
        if up.any():
            packed, which = np.unique(((cell[up, 0] + BIAS) << 32) | (cell[up, 1] + BIAS), return_inverse=True)
            top = np.zeros(len(packed))
            np.maximum.at(top, which, p[up, 2])
            cell_of.append(packed)
            top_of.append(top)
    rows = counts.rows()
    if cell_of:
        packed, which = np.unique(np.concatenate(cell_of), return_inverse=True)
        top = np.zeros(len(packed))
        np.maximum.at(top, which, np.concatenate(top_of))
        under = top <= hi - SLICE_M
        rows["tops"] = np.column_stack(((packed >> 32) - BIAS, (packed & 0xFFFFFFFF) - BIAS, np.round(top * 1000))).astype(np.int32)[under]
        tall = packed[~under]
        hit = ((rows["hits"][:, 0].astype(np.int64) + BIAS) << 32) | (rows["hits"][:, 1].astype(np.int64) + BIAS)
        rows["hits"] = rows["hits"][~np.isin(hit, tall)]
    else:
        rows["tops"] = np.zeros((0, 3), np.int32)
    return rows


FLOOR_M = 0.03  # a point within this of z = 0 is the floor


def levelled(points: np.ndarray, height: float) -> dict[str, np.ndarray]:
    """A point cloud that came without where it was seen from (x, y, z in the map's frame) as the cells a planar
    lidar at HEIGHT would give. There are no rays to say where the lidar saw past, so a cell counts as hit as often
    as it has points within SLICE_M of that height, and as free where the cloud has the floor and nothing standing
    on it up to that height: a cloud with the floor cut out says of no cell that it is free."""
    cell = np.floor(points[:, :2] / CELL).astype(np.int64)
    def counted(which):
        ij, n = np.unique(cell[which], axis=0, return_counts=True)
        return {tuple(c): int(k) for c, k in zip(ij.tolist(), n.tolist())}
    hits = counted(np.abs(points[:, 2] - height) <= SLICE_M)
    stood = counted((points[:, 2] > FLOOR_M) & (points[:, 2] <= height + SLICE_M))
    floor = counted(np.abs(points[:, 2]) <= FLOOR_M)
    return {"hits": _rows(hits), "free": _rows({c: FREE_MIN for c, n in floor.items() if n >= MIN_HITS and c not in stood})}


def cloud(sweeps, poses: np.ndarray, mount, cube: float, z: tuple[float, float]) -> np.ndarray:
    """A 3D lidar's sweeps as points on the map (x, y, z), one for every cube of side CUBE, between the heights Z."""
    (R, t), kept = _mounted(mount), {}
    for pts, pose in zip(sweeps, poses):
        p, _ = on_the_map(np.asarray(pts, float), pose, R, t)
        p = p[(p[:, 2] > z[0]) & (p[:, 2] < z[1])]
        keys, first = np.unique(np.floor(p / cube).astype(np.int64), axis=0, return_index=True)
        for k, q in zip(map(tuple, keys.tolist()), p[first]):
            kept.setdefault(k, q)
    return np.array(list(kept.values()), float).reshape(-1, 3)
