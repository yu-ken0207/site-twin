"""What stands on the site's floor, on the map's frame: the robot's map brought up to date by its patrols' lidar.

The map is drawn once and the site changes after (chairs come, a shelf goes), so each run votes: a cell counts as
occupied when most of the runs that saw it found it occupied, and a map cell goes when most of those that saw it
saw it clear. One run's stray cells drop out. Cells are compared as the cockpit compares patrols
(cells.Snapshot), so the scene's lidar is judged on the same cells.

Where the robot's own body was during a run, that run saw the floor clear, whatever its lidar put there: hits land
a cell or two off (the pose they are placed with is a few centimetres out), and in the office that put a chair's
edge onto the very spot the robot stood at beside it, a patrol stop no route then led to (2026-11-20).
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from . import cells
from .source import Map

POST_M = 0.02  # a leg (chair, desk): a post this thick in the middle of its cell, so lidar sees past it as it does
LEG_NEIGHBOURS = 1  # a cell with at most this many occupied neighbours is a leg
PEAK_CELLS = 2  # a cell stands when the lidar hit it this share as often as the cell it hit most within this many
PEAK_SHARE = 0.3  # cells of it: a run that turns on the spot for half an hour smears a wall 0.4 m thick otherwise


@dataclass
class Occupancy:
    """Boxes standing on the floor: each one's lower corner (x, y) and the side of its square footprint, in metres."""
    corners: np.ndarray
    sides: np.ndarray
    runs: list[str]
    # what stands lower than the robot's lidar looks, a cell each: its lower corner (x, y) and how high it stands.
    # The boxes above are raised over the lidar and are what its slice met; these are not, and it looks over them
    low: np.ndarray = field(default_factory=lambda: np.zeros((0, 3)))

    @property
    def middles(self) -> np.ndarray:
        return self.corners + self.sides[:, None] / 2


BODY_STEP_M = 0.02  # the body is laid along the track every this far


def under_body(track: np.ndarray, body: tuple[float, float, float, float], box: cells.Box,
               shape: tuple[int, int]) -> np.ndarray:
    """The cells (as cells.Snapshot has them) whose middle the body (x0, x1, y0, y1 in the robot's frame) was
    over, somewhere along the track."""
    under = np.zeros(shape, bool)
    if len(track) == 0:
        return under
    poses = [track[:1]]
    for a, b in zip(track, track[1:]):  # the track is a point a second: filled in between
        n = max(1, int(np.ceil(np.hypot(b[0] - a[0], b[1] - a[1]) / BODY_STEP_M)))
        t = np.arange(1, n + 1)[:, None] / n
        turn = (b[2] - a[2] + np.pi) % (2 * np.pi) - np.pi
        poses.append(np.column_stack((a[:2] + t * (b[:2] - a[:2]), a[2] + t[:, 0] * turn)))
    poses = np.vstack(poses)
    reach = int(np.ceil(max(np.hypot(x, y) for x in body[:2] for y in body[2:]) / cells.CELL)) + 1
    di, dj = (o.ravel() for o in np.meshgrid(np.arange(-reach, reach + 1), np.arange(-reach, reach + 1), indexing="ij"))
    i = np.floor(poses[:, 0] / cells.CELL).astype(int)[:, None] + di
    j = np.floor(poses[:, 1] / cells.CELL).astype(int)[:, None] + dj
    dx, dy = (i + 0.5) * cells.CELL - poses[:, :1], (j + 0.5) * cells.CELL - poses[:, 1:2]
    c, s = np.cos(poses[:, 2:3]), np.sin(poses[:, 2:3])
    bx, by = c * dx + s * dy, -s * dx + c * dy
    over = (bx >= body[0]) & (bx <= body[1]) & (by >= body[2]) & (by <= body[3])
    i, j = i[over] - box[0], j[over] - box[1]
    ok = (i >= 0) & (i < shape[0]) & (j >= 0) & (j < shape[1])
    under[i[ok], j[ok]] = True
    return under


def off_the_peak(hits: np.ndarray, box: cells.Box, shape: tuple[int, int]) -> np.ndarray:
    """The cells (as cells.Snapshot has them) hit far less often than one close by: the fringe that poses a few
    centimetres out leave round a wall or a leg. In the office (2026-11-20) a capture of 38 minutes drew the walls
    of a room 0.4 m thick and its chairs into one mass; a share of hits against rays passing took the legs out
    with the fringe, a leg being passed far more often than hit."""
    n = np.zeros(shape, np.int64)
    i, j = hits[:, 0] - box[0], hits[:, 1] - box[1]
    ok = (i >= 0) & (i < shape[0]) & (j >= 0) & (j < shape[1])
    n[i[ok], j[ok]] = hits[ok, 2]
    padded = np.pad(n, PEAK_CELLS)
    most = n.copy()
    for di in range(2 * PEAK_CELLS + 1):
        for dj in range(2 * PEAK_CELLS + 1):
            most = np.maximum(most, padded[di:di + shape[0], dj:dj + shape[1]])
    return n < PEAK_SHARE * most


def map_cells(m: Map) -> np.ndarray:
    """The lower corners of the map's occupied cells (occupancy 1; row 0 is the top)."""
    rows, cols = np.nonzero(m.occupancy == 1)
    return np.column_stack((m.origin_x + cols * m.resolution,
                            m.origin_y + (m.occupancy.shape[0] - 1 - rows) * m.resolution))


def agreed(runs: list[tuple[str, dict[str, np.ndarray]]], body: tuple[float, float, float, float] | None = None):
    """What most of the runs that saw a cell say of it: the cells' box, and which are occupied and which clear."""
    both = np.vstack([rows[k][:, :2] for _, rows in runs for k in ("hits", "free")])
    box = (int(both[:, 0].min()), int(both[:, 1].min()), int(both[:, 0].max()), int(both[:, 1].max()))
    snaps = [cells.Snapshot.of(name, rows, box) for name, rows in runs]
    for snap, (_, rows) in zip(snaps, runs):
        snap.occ[off_the_peak(rows["hits"], box, snap.occ.shape)] = False
        if body is not None and "track" in rows:
            stood = under_body(rows["track"], body, box, snap.occ.shape)
            snap.occ[stood], snap.free[stood] = False, True
    n_occ = sum(s.occ.astype(int) for s in snaps)
    n_clear = sum((s.free & ~cells.dilate(s.occ, cells.TOL)).astype(int) for s in snaps)
    n_seen = sum((s.occ | s.free).astype(int) for s in snaps)
    return box, n_occ * 2 > n_seen, n_clear * 2 > n_seen


def drawn_from(runs: list[tuple[str, dict[str, np.ndarray]]], body: tuple[float, float, float, float] | None = None) -> Map:
    """The map of a source that came with none (a phone's scan): what its runs agree on, unknown where none saw."""
    box, occupied, clear = agreed(runs, body)
    grid = np.full(occupied.shape, 2, np.uint8)
    grid[clear], grid[occupied] = 0, 1
    return Map(np.flipud(grid.T).copy(), cells.CELL, box[0] * cells.CELL, box[1] * cells.CELL)


def lower(low: list[tuple[str, dict[str, np.ndarray]]], body: tuple[float, float, float, float] | None,
          standing: np.ndarray) -> np.ndarray:
    """What most of the runs that saw a cell found standing in it lower than the lidar's slice (Run.low), where
    nothing of STANDING (boxes' middles) is within cells.TOL: a wall is met at every height, and is there already."""
    box, occupied, _ = agreed(low, body)
    there = np.zeros(occupied.shape, bool)
    i, j = np.floor(standing[:, 0] / cells.CELL).astype(int) - box[0], np.floor(standing[:, 1] / cells.CELL).astype(int) - box[1]
    ok = (i >= 0) & (i < there.shape[0]) & (j >= 0) & (j < there.shape[1])
    there[i[ok], j[ok]] = True
    top = np.zeros(occupied.shape)
    for _, rows in low:
        i, j = rows["tops"][:, 0] - box[0], rows["tops"][:, 1] - box[1]
        ok = (i >= 0) & (i < top.shape[0]) & (j >= 0) & (j < top.shape[1])
        np.maximum.at(top, (i[ok], j[ok]), rows["tops"][ok, 2] / 1000)
    oi, oj = np.nonzero(occupied & ~cells.dilate(there, cells.TOL))
    return np.column_stack(((oi + box[0]) * cells.CELL, (oj + box[1]) * cells.CELL, top[oi, oj]))


def vote(m: Map, runs: list[tuple[str, dict[str, np.ndarray]]],
         body: tuple[float, float, float, float] | None = None,
         low: list[tuple[str, dict[str, np.ndarray]]] | None = None) -> Occupancy:
    """BODY: the robot's box (x0, x1, y0, y1 in its own frame), for runs that come with their track. LOW: what
    the runs with a lidar that sees in space met lower than its slice (Run.low)."""
    drawn = map_cells(m)
    if not runs:
        return Occupancy(drawn, np.full(len(drawn), m.resolution), [])
    box, occupied, clear = agreed(runs, body)
    ci = np.floor((drawn[:, 0] + m.resolution / 2) / cells.CELL).astype(int) - box[0]
    cj = np.floor((drawn[:, 1] + m.resolution / 2) / cells.CELL).astype(int) - box[1]
    inside = (ci >= 0) & (ci < clear.shape[0]) & (cj >= 0) & (cj < clear.shape[1])
    gone = np.zeros(len(drawn), bool)
    gone[inside] = clear[ci[inside], cj[inside]]
    # a map cell the runs found something standing in goes too: what they found stands there in its place. The two
    # lie on different lattices (the map's own, the runs' from the frame's origin), so both kept, one box stood
    # half inside the other, and a piece taking one of them out of the structure stood in the one left (the rest
    # test of 2026-11-20, a room both drawn on the map and captured)
    for di in (-1, 1):
        for dj in (-1, 1):
            ei = np.floor((drawn[:, 0] + m.resolution / 2 + di * m.resolution * 0.49) / cells.CELL).astype(int) - box[0]
            ej = np.floor((drawn[:, 1] + m.resolution / 2 + dj * m.resolution * 0.49) / cells.CELL).astype(int) - box[1]
            ok = (ei >= 0) & (ei < occupied.shape[0]) & (ej >= 0) & (ej < occupied.shape[1])
            gone[ok] |= occupied[ei[ok], ej[ok]]
    oi, oj = np.nonzero(occupied)
    occ = occupied.astype(int)
    around = sum(np.roll(np.roll(occ, di, 0), dj, 1) for di in (-1, 0, 1) for dj in (-1, 0, 1)) - occ
    leg = around[oi, oj] <= LEG_NEIGHBOURS
    found = np.column_stack(((oi + box[0]) * cells.CELL, (oj + box[1]) * cells.CELL))
    sides = np.where(leg, POST_M, cells.CELL)
    found = found + ((cells.CELL - sides) / 2)[:, None]
    occ = Occupancy(np.vstack((drawn[~gone], found)),
                    np.concatenate((np.full(int((~gone).sum()), m.resolution), sides)), [name for name, _ in runs])
    if low:
        occ.low = lower(low, body, occ.middles)
    return occ
