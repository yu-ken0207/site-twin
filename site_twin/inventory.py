"""The full grade's pieces: which of the candidates judged are pieces, each an asset of its own, and the structure
without them (Site Scene Spec, Object Separability).

  pieces    the candidates judged to be one thing each, with a height measured by the depth cloud, become pieces
            (pieces.json and pieces/<name>/), and the structure layer without them is written (shell.usda)
"""
from __future__ import annotations

import json
import math
import shutil
from pathlib import Path

import numpy as np
import yaml
from pxr import Usd, UsdGeom

from . import articulated, candidates, piece, structure
from .occupancy import Occupancy


def standing(site: Path) -> Occupancy:
    """What stands in the site's structure layer, as boxes again."""
    stage = Usd.Stage.Open(str(site / "structure.usda"))
    pts = np.array(UsdGeom.Mesh(stage.GetPrimAtPath("/Site/Structure/Standing")).GetPointsAttr().Get()).reshape(-1, 8, 3)
    occ = Occupancy(pts[:, 0, :2].astype(float), (pts[:, 1, 0] - pts[:, 0, 0]).astype(float), [])
    low = stage.GetPrimAtPath("/Site/Structure/Low")
    if low:
        pts = np.array(UsdGeom.Mesh(low).GetPointsAttr().Get()).reshape(-1, 8, 3)
        occ.low = np.column_stack((pts[:, 0, :2], pts[:, 4, 2])).astype(float)
    return occ


FRAME_IN_M, FRAME_MID_M = 0.06, 2.4  # a table's end frames stand this far in from its ends; a top longer than this has one more
LEG_SEEN_M, LEG_POST_M = 0.15, 0.05  # a cluster of cells under a top wider than the first is drawn as a leg this thick
MOVING = "_moving"  # pieces/_moving/<look>/: a look as a piece that moves in itself, shared by all the pieces of that look
TOP_SLAB_M = 0.03  # how thick a table top is made
FACES_M = 1.5  # a chair faces the table top it has within this of its seat's middle
BACK_AT_M = 0.22  # its back stands this far behind the seat's middle
FEET_M = 0.32  # what the lidar found within this of a seat's middle is that chair's feet
# ...and of a lump judged to be chairs (with a table), what lies this near a seat and not under the table: arms, the
# tips of a base, a chair seen askew. Left with the structure they stayed behind when the chair was moved, and no
# other run's lidar could tell the chair from them (the office, 2026-11-21: 302 cells of the meeting table's lump)
CHAIRS_M = 0.6
SMALL_M = 0.35  # what is left of a candidate narrower than this is no piece: a leg or two, not the chair beside them
FEW_CELLS = 3  # what is left of a candidate once a table took its legs: fewer cells than this is nothing of its own
LEGS_OUT_M = 0.3  # of a lump judged to hold a table, what stands this near its top and is no chair's is the table's too:
# the cloud sees a top from beneath and loses its rim, so the legs at its corners stand just outside what it found
WALL_LEGS_M = 0.5  # legs given a top along a wall stand this far apart at least


def on_its_feet(cells: list, seat: tuple[float, float]) -> tuple[float, float]:
    """Where a chair stands: the middle of the box round what the lidar found of its feet, or where its seat was seen
    when hardly any was found. The seat, seen by the depth camera from below and in front, lies off its feet by 11 cm
    in the median and up to 30 (the office's 24 chairs, 2026-12-04); a chair put there stood its base 18 cm out into
    an aisle the robot drives along, where the lidar had found nothing. Put on its feet, it is where the exam's runs
    find it to 3 cm in the median and 6 at the 90th percentile (12 at the seat)."""
    if len(cells) < FEW_CELLS:
        return seat
    box = candidates.boxed(np.array(cells, float))
    return round(box["x"], 3), round(box["y"], 3)


def _rects(cells: set[tuple[int, int]]) -> list[tuple[int, int, int, int]]:
    """Cells (i, j) as rectangles (i0, j0, i1, j1, the last ones not included): each row's runs, runs alike in
    rows one above the other put together."""
    open_, done = {}, []
    for j in sorted({j for _, j in cells}):
        row, runs = sorted(i for i, jj in cells if jj == j), []
        for i in row:
            if runs and runs[-1][1] == i:
                runs[-1][1] = i + 1
            else:
                runs.append([i, i + 1])
        runs = {(a, b) for a, b in runs}
        for run in list(open_):
            if run not in runs or open_[run][1] != j:
                done.append((run[0], open_[run][0], run[1], open_.pop(run)[1]))
        for run in runs:
            open_[run] = (open_[run][0] if run in open_ else j, j + 1)
    return done + [(run[0], j0, run[1], j1) for run, (j0, j1) in open_.items()]


TOP_FILL = 0.8  # a table top is made of rectangles: each the largest one its cells fill this much of,
TOP_EDGE = 0.5  # with every row of cells along its edge filled this much,
TOP_NARROW = 8  # this many cells (0.4 m) wide at least
TOP_SMALL = 200  # and this many cells (0.5 m2) large at least. What the cells leave over is not made top


def _tops(cells: set[tuple[int, int]], stays: set[tuple[int, int]],
          legs: set[tuple[int, int]] = frozenset()) -> list[tuple[int, int, int, int]]:
    """A table top's cells as the few rectangles a top is (i0, k0, i1, k1, the last ones not included), along the
    map's axes. What the cloud found of a top is ragged (seen from beneath, in patches) and a top is not: the
    largest rectangle the cells nearly fill is taken, then the largest of what is left, while one is large enough.
    None reaches over a cell of STAYS (what stays in the structure: a top does not reach into a wall). A rectangle
    is cut back to where the cells fill its edge, but not past one of the table's LEGS: a top reaches its legs.
    None, when the cells make no such rectangle (a small or a narrow top: it is then made of its cells)."""
    i0, k0 = min(i for i, _ in cells), min(k for _, k in cells)
    a = np.zeros((max(i for i, _ in cells) - i0 + 1, max(k for _, k in cells) - k0 + 1), int)
    for i, k in cells:
        a[i - i0, k - k0] = 1
    n, m = a.shape
    wall = np.zeros((n + 1, m + 1), int)
    wall[1:, 1:] = np.array([[(i + i0, k + k0) in stays for k in range(m)] for i in range(n)]).cumsum(0).cumsum(1)
    wide = np.arange(m + 1)[None, :] - np.arange(m + 1)[:, None]
    out = []
    while True:
        sums = np.zeros((n + 1, m + 1), int)
        sums[1:, 1:] = a.cumsum(0).cumsum(1)
        most, at = 0, None
        for a0 in range(n):
            for a1 in range(a0 + TOP_NARROW, n + 1):
                rows, walls = sums[a1] - sums[a0], wall[a1] - wall[a0]
                area = wide * (a1 - a0)
                fits = np.where((wide >= TOP_NARROW) & (rows[None, :] - rows[:, None] >= TOP_FILL * area)
                                & (walls[None, :] == walls[:, None]), area, 0)
                if fits.max() > most:
                    most, at = int(fits.max()), (a0, *divmod(int(fits.argmax()), m + 1), a1)
        if most < TOP_SMALL:
            return out
        a0, b0, b1, a1 = at
        stand = np.zeros_like(a)
        for i, k in legs:
            if 0 <= i - i0 < n and 0 <= k - k0 < m:
                stand[i - i0, k - k0] = 1
        while True:  # the largest such reaches a row past the top's edge, a row the cells only half fill: cut back
            edges = {"a0": np.s_[a0, b0:b1], "a1": np.s_[a1 - 1, b0:b1], "b0": np.s_[a0:a1, b0], "b1": np.s_[a0:a1, b1 - 1]}
            thin = [e for e, at in edges.items() if a[at].mean() < TOP_EDGE and not stand[at].any()]
            if not thin:
                break
            cut = min(thin, key=lambda e: a[edges[e]].mean())
            a0, a1, b0, b1 = a0 + (cut == "a0"), a1 - (cut == "a1"), b0 + (cut == "b0"), b1 - (cut == "b1")
        a[a0:a1, b0:b1] = 0
        out.append((a0 + i0, b0 + k0, a1 + i0, b1 + k0))


CLEAR_M = 0.005  # a leg is this much slimmer all round than the box the structure had there, not to press on the next
CLOSE_CELLS = 2  # holes and notches in a table top up to twice this many cells wide are closed: the camera missed them


def _closed(cells: set[tuple[int, int]]) -> set[tuple[int, int]]:
    """The cells with the small holes among them filled in (grown, then shrunk back)."""
    i0, k0 = min(i for i, _ in cells) - CLOSE_CELLS - 1, min(k for _, k in cells) - CLOSE_CELLS - 1
    a = np.zeros((max(i for i, _ in cells) - i0 + CLOSE_CELLS + 2, max(k for _, k in cells) - k0 + CLOSE_CELLS + 2), bool)
    for i, k in cells:
        a[i - i0, k - k0] = True
    a = ~candidates.grown(~candidates.grown(a, CLOSE_CELLS), CLOSE_CELLS)
    return {(int(i) + i0, int(k) + k0) for i, k in zip(*np.nonzero(a))}


# a bar stool, as a class: four thin legs, of which the lidar finds a lump for each pair, or one lump for the legs
# of two stools standing side by side: where the stools stand cannot be told from the lumps (cut by size, the
# office's 12 came out as 23, 2026-11-21), so a judgment marks each (stools_at, from the photos). The seat the depth
# cloud does not find (metal, small, beside a bar that has points at every height): how high is the class's. Nor do
# the lumps say how large one is: each is far wider than the legs it is of, and a stool boxed round its lumps came
# out 0.55 to 0.8 m long (the office's, 2026-11-21). The lumps of one stool's two pairs of legs stand 0.40 to 0.45 m
# apart there: a stool is made that large by its class, where it is marked. Its seat is smaller than where its feet
# stand, and its legs lean in to it (the office's, in its photos: stamped metal ones, a seat of 0.3 m by their make)
TINY_CELLS = 4  # a candidate of fewer cells (under 100 cm2 of floor) is a speck: nothing to judge, no piece
STOOL = {"seat_high_m": 0.76, "side_m": 0.4, "seat_m": 0.3, "leg_m": 0.03,  # side_m: its feet's square; seat_m: its seat's
         "half_m": 0.4}  # half_m: the lumps within this of its mark, along x and along y, are its legs'
SOLID_CELLS = 3  # of a lump judged a fixture with stools round it, what is solid this many cells deep is the fixture


def sizes(site: Path) -> dict:
    """The measures each class of piece is made by where it is not measured itself: an office chair, a bar stool, a
    door's leaf. Ours, unless the site says otherwise (classes.json: {"chair": {"seat_m": 0.45}, ...}; a class or a
    measure it does not name stays ours, one nobody knows is refused)."""
    ours = {"chair": piece.CHAIR, "stool": STOOL, "door": piece.DOOR}
    said = json.loads((site / "classes.json").read_text(encoding="utf-8")) if (site / "classes.json").exists() else {}
    odd = [f"{k}.{m}" for k, v in said.items() for m in v if m not in ours.get(k, {})]
    if odd:
        raise SystemExit(f"{site / 'classes.json'}: no such measure: {', '.join(odd)}")
    return {k: {**v, **said.get(k, {})} for k, v in ours.items()}


def _stools(middles: dict[tuple[int, int], tuple[float, float]], marks: list[list[float]],
            fixture: bool, half_m: float = STOOL["half_m"]) -> tuple[set[tuple[int, int]], list[set[tuple[int, int]]], int]:
    """A lump's cells (each with its middle) told apart: the stools marked, each the cells of its legs (those within
    STOOL half_m of its mark and nearer no other); the fixture, if there is one (the rest: the bar, its feet); and
    how many cells are neither. Each group of touching cells that is solid somewhere is the fixture's whole,
    however near a mark."""
    cells = set(middles)
    i0, k0 = min(i for i, _ in cells) - SOLID_CELLS - 1, min(k for _, k in cells) - SOLID_CELLS - 1
    a = np.zeros((max(i for i, _ in cells) - i0 + SOLID_CELLS + 2, max(k for _, k in cells) - k0 + SOLID_CELLS + 2), bool)
    for i, k in cells:
        a[i - i0, k - k0] = True
    groups = candidates.grouped(a)
    solid = np.isin(groups, np.unique(groups[~candidates.grown(~a, SOLID_CELLS)])) & a if fixture else np.zeros_like(a)
    rest = {(int(i) + i0, int(k) + k0) for i, k in np.argwhere(solid)}
    stools: list[set[tuple[int, int]]] = [set() for _ in marks]
    for c in sorted(cells - rest):
        x, y = middles[c]
        d, m = min((max(abs(x - mx), abs(y - my)), m) for m, (mx, my) in enumerate(marks))
        (stools[m] if d <= half_m else rest).add(c)
    return (rest, stools, 0) if fixture else (set(), stools, len(rest))


JUDGED_WITHIN_M = 0.15  # a judgment's place ("at") is on the thing it judges: one of its cells is this near


def at_what_stands_there(judged: dict, candidates: list[dict], tops: list[dict], walls: list[dict] = ()) -> dict:
    """The judgments by the id of what they judge now. A judgment that says where the thing stands ("at": x, y, a
    point on it; its key then says only whether it is a candidate, "c...", a table top, "t...", or a stretch of
    wall, "w...") is of whatever
    has a cell there: ids are given anew each time the site is built, and a judgment by id came to be of
    something at the other end of the office (2026-11-20)."""
    out = {}
    for key, j in judged.items():
        if "at" not in j:
            out[key] = j
            continue
        near = [(min(math.hypot(x - j["at"][0], y - j["at"][1]) for x, y in it["cell_middles"]), it["id"])
                for it in {"t": tops, "w": walls}.get(key[0], candidates) if it["cell_middles"]]
        if near and min(near)[0] <= JUDGED_WITHIN_M:
            out[min(near)[1]] = j
    return out


def _holds(legs: list[tuple[float, float]], middle: tuple[float, float]) -> bool:
    """Legs hold a top up when they stand all round its middle: no half-turn about it without one."""
    if len(legs) < 3:
        return False
    turns = sorted(math.atan2(y - middle[1], x - middle[0]) for x, y in legs)
    return max(b - a for a, b in zip(turns, turns[1:] + [turns[0] + 2 * math.pi])) < math.pi


class Inventory:
    """A site's pieces worked out in turn from what was judged: what each turn finds (the tables' legs, the chairs'
    feet, what stays of the building) the next ones build on."""

    def __init__(self, site: Path):
        self.site = site
        cut = json.loads((self.site / "candidates.json").read_text(encoding="utf-8"))
        self.found, self.stretches = {c["id"]: c for c in cut["candidates"]}, cut["walls"]
        judgments = json.loads((self.site / "judgments.json").read_text(encoding="utf-8"))
        self.judged, self.area = judgments["candidates"], judgments.get("area")  # area: x0, y0, x1, y1, the part asked the full grade of
        self.heights = json.loads((self.site / "cloud.json").read_text(encoding="utf-8"))["candidates"]
        seen = json.loads((self.site / "surfaces.json").read_text(encoding="utf-8")) if (self.site / "surfaces.json").exists() else {}
        self.tops, self.seats = seen.get("surfaces", []), seen.get("seats", [])
        self.outside = []  # what stands in the rest of the site stays in the structure and waits for nothing
        if self.area:
            within = lambda it: self.area[0] <= it["x"] <= self.area[2] and self.area[1] <= it["y"] <= self.area[3]
            self.outside = sorted(it["id"] for it in [*self.found.values(), *self.tops, *self.seats] if not within(it))
            self.found = {cid: c for cid, c in self.found.items() if within(c)}
            self.tops, self.seats = [t for t in self.tops if within(t)], [sd for sd in self.seats if within(sd)]
            told = {key for key, j in self.judged.items() if j["what"][0] in structure.DRAWN}  # a part of the building judged
            self.stretches = [w for w in self.stretches if within(w) or w["id"] in told]  # already stays told apart, wherever it is
        self.in_part = {key: j for key, j in self.judged.items() if j.get("part")}  # judgments of a part of a candidate, not of it all
        self.judged = at_what_stands_there({key: j for key, j in self.judged.items() if key not in self.in_part}, list(self.found.values()), self.tops, self.stretches)
        meta = yaml.safe_load((self.site / "nav" / "map.yaml").read_text(encoding="utf-8"))
        self.res, (self.ox, self.oy, _) = float(meta["resolution"]), meta["origin"]
        self.out, self.left, self.built = [], {}, {}  # built: candidates judged to be part of the building, and which part
        self.small = []  # candidates too small to be judged or made a piece of: a speck of the lidar's stays in the structure
        self.fixed = {}  # the building's parts by their cells
        self.shot = json.loads((self.site / "views.json").read_text(encoding="utf-8"))["views"] if (self.site / "views.json").exists() else None
        if (self.site / "pieces").exists():
            shutil.rmtree(self.site / "pieces")

        self.occ = standing(self.site)
        said = self.site / "looks" / "site.json"  # what the site says each class of piece is made of
        self.kinds = json.loads(said.read_text(encoding="utf-8")).get("kinds", {}) if said.exists() else {}
        self.sizes = sizes(self.site)
        self.doors = []

    def cell(self, xy) -> tuple[int, int]:
        """The map's cell a place lies in, counted from the map's corner: the candidates' and the tops' cells are the
        map's, and a box of the structure belongs to the cell its middle lies in. (Counted from the frame's origin
        instead, cells fell up to half a cell off the map's, and a table's legs stood 2 cm inside what was left
        beside them: the rest test of 2026-11-20.)"""
        return int(math.floor((xy[0] - self.ox) / self.res)), int(math.floor((xy[1] - self.oy) / self.res))

    def one(self, cid: str, kinds: list[str] | None, split: bool) -> str | None:
        if kinds is None:  # nobody judges what no photo shows: that waits for a capture, not for a judgment
            return "no photo of it" if self.shot is not None and not self.shot.get(cid) else "not judged"
        return "to be split" if split or len(kinds) != 1 else None

    def parts_of_candidates(self) -> None:
        """A part of a candidate or of a stretch of wall, told from the rest of it: of the building, a door's leaf, or
        furniture, which is a candidate of its own from here on."""
        for key, j in self.in_part.items():  # a part of a candidate or of a stretch of wall, told from the rest of it
            got = candidates.part(j, [*self.found.values(), *self.stretches], self.res)
            if got is None or len(j["what"]) != 1:
                self.left[key] = "a part judged where nothing stands, or to be more than one thing"
                continue
            group = {self.cell(xy) for xy in got["cell_middles"]}
            if j["what"][0] not in structure.DRAWN:  # furniture is the whole of what stands within its cells' bounds: of a
                # stretch of wall only what faces the floor is a candidate's, and a cabinet is deeper than that
                (i0, k0), (i1, k1) = np.array(sorted(group)).min(0), np.array(sorted(group)).max(0)
                # (by the boxes' own sides: they lie on the runs' lattice, half a cell off the map's, and one left
                # standing at the edge stood 2 cm inside the cabinet)
                x0, y0, x1, y1 = self.ox + i0 * self.res, self.oy + k0 * self.res, self.ox + (i1 + 1) * self.res, self.oy + (k1 + 1) * self.res
                lo, hi = self.occ.corners, self.occ.corners + self.occ.sides[:, None]
                if j["what"][0] == "door":  # a leaf is thinner than a cell: a box half in its bounds is the wall's beside it
                    lo = hi = self.occ.middles
                inside = self.occ.middles[(lo[:, 0] < x1 - 1e-3) & (hi[:, 0] > x0 + 1e-3) & (lo[:, 1] < y1 - 1e-3) & (hi[:, 1] > y0 + 1e-3)]
                group |= {self.cell(xy) for xy in inside}
                got = {**got, "cell_middles": [[round(float(x), 3), round(float(y), 3)] for x, y in inside]}
            rest = lambda t: {**t, "cell_middles": [xy for xy in t["cell_middles"] if self.cell(xy) not in group]}
            self.found = {cid: rest(c) if cid in got["of"] else c for cid, c in self.found.items()}
            self.stretches = [rest(w) if w["id"] in got["of"] else w for w in self.stretches]
            if j["what"][0] in structure.DRAWN:
                self.fixed[j["what"][0]] = self.fixed.get(j["what"][0], set()) | group
                self.built[key] = j["what"][0]
            elif j["what"][0] == "door":  # a leaf: what the lidar found of it is where it stood, the judgment says how
                d = j.get("door") or {}  # it hangs (its hinge, how wide it is, which way it lies open and closed, how it was found)
                if not all(k in d for k in ("hinge", "width_m", "open_yaw", "closed_yaw")) or d.get("found") not in ("open", "closed"):
                    self.left[key] = "its hinge, its width and how it lies open and closed are not said"
                    continue
                name, high, thick = f"door_{key}", self.sizes["door"]["high_m"], self.sizes["door"]["thick_m"]
                states = {st: piece.door_at(d["hinge"], d["width_m"], d[f"{st}_yaw"], self.sizes["door"]["clear_m"]) for st in ("open", "closed")}
                x, y, yaw = states[d["found"]]
                kg = piece.mass("door", d["width_m"], thick, high)
                piece.write(self.site / "pieces", name, "door", d["width_m"], thick, high, source=f"part {key} of site {self.site.name}",
                            made_of=d.get("made_of"), held=True, stuff=self.kinds.get("door"), textures=self.site / "looks")
                self.doors.append({"name": name, "kind": "door", "candidate": key, "x": x, "y": y, "yaw": yaw, "length": d["width_m"],
                              "width": thick, "height": high, "mass_kg": kg, "mass_from": "estimate by class and volume",
                              "look": "box", "move": j.get("move", "ok"), "asset": f"pieces/{name}/usd/{name}.usda",
                              "cells": got["cell_middles"], "door": {"found": d["found"], **states}})
            else:  # furniture: a candidate of its own from here on (its height: cloud.json, by this key)
                self.found[key] = {**got, "id": key}
                self.judged[key] = {k: v for k, v in j.items() if k != "part"}

    def stretches_of_wall(self) -> None:
        """The stretches of wall judged: a part of the building is told apart under its label."""
        self.against = {}  # stretches of wall judged to hold something that is no part of the building: no piece yet
        for w in self.stretches:  # a stretch of wall judged a part of the building is told apart under its label, as a candidate is
            j = self.judged.get(w["id"])
            if j and len(j["what"]) == 1 and j["what"][0] in structure.DRAWN:
                self.built[w["id"]] = j["what"][0]
                self.fixed[j["what"][0]] = self.fixed.get(j["what"][0], set()) | {self.cell(xy) for xy in w["cell_middles"]}
            elif j:
                self.against[w["id"]] = j["what"]

    def table_tops(self) -> None:
        """The tops judged to be one thing each, and which cells lie beneath each."""
        self.beneath, self.tables = {}, []  # a cell under a table top (or beside its edge): which top
        for t in self.tops:
            j = self.judged.get(t["id"])
            why = self.one(t["id"], j and j["what"], bool(j and j.get("split")))
            if why:
                self.left[t["id"]] = why
                continue
            self.tables.append((t, j["what"][0]))
            for i, k in map(self.cell, t["cell_middles"]):
                for di in (-1, 0, 1):
                    for dk in (-1, 0, 1):
                        self.beneath.setdefault((i + di, k + dk), t["id"])
        self.legs = {t["id"]: [] for t, _ in self.tables}

    def chairs_at_seats(self) -> None:
        """A chair at each seat judged, facing its table, with what the lidar found beneath as its feet."""
        # seats: each a chair where the judgments say what seats are (judgments.json "seats": every seat alike, a
        # site's chairs being of one make) or what this one is; what the lidar found within reach of its middle is its feet
        on_top = {self.cell(xy) for t, _ in self.tables for xy in t["cell_middles"]}
        self.chairs = []
        whole = [(self.ox + (i + 0.5) * self.res, self.oy + (k + 0.5) * self.res)  # the tops with their holes closed: a chair faces the table,
                 for t, _ in self.tables for i, k in _closed({self.cell(xy) for xy in t["cell_middles"]})]  # not the part of it seen
        for sd in self.seats:
            j = self.judged.get(sd["id"]) or self.judged.get("seats")
            why = self.one(sd["id"], j and j["what"], False)
            if why:
                self.left[sd["id"]] = why
                continue
            near = np.array([xy for xy in whole if math.hypot(xy[0] - sd["x"], xy[1] - sd["y"]) < FACES_M], float).reshape(-1, 2)
            yaw = math.atan2(sd["y"] - near[:, 1].mean(), sd["x"] - near[:, 0].mean()) if len(near) else sd["yaw"]
            self.chairs.append({"seat": sd, "kind": j["what"][0], "yaw": yaw, "cells": [], "look": j.get("look")})
        for a, b in ((a, b) for n, a in enumerate(self.chairs) for b in self.chairs[n + 1:]):  # two side by side face one way: how
            apart = math.hypot(a["seat"]["x"] - b["seat"]["x"], a["seat"]["y"] - b["seat"]["y"])  # a seat is turned is
            if apart < self.sizes["chair"]["seat_m"] * math.sqrt(2):  # known to 20 degrees or so, and turned apart, two seats
                both = math.atan2(math.sin(a["yaw"]) + math.sin(b["yaw"]), math.cos(a["yaw"]) + math.cos(b["yaw"]))
                a["yaw"] = b["yaw"] = both  # this near stand in each other (the rest test of 2026-11-20)
        sat = {ch["kind"] for ch in self.chairs}
        for c in self.found.values():  # a candidate's cells within a chair's reach are that chair's feet
            j = self.judged.get(c["id"])
            of_chairs = bool(j) and any(w in sat for w in j["what"])
            for xy in c["cell_middles"]:
                reach = [(math.hypot(xy[0] - ch["seat"]["x"], xy[1] - ch["seat"]["y"]), n) for n, ch in enumerate(self.chairs)]
                if reach and min(reach)[0] <= (CHAIRS_M if of_chairs and self.cell(xy) not in self.beneath else FEET_M):
                    self.chairs[min(reach)[1]]["cells"].append(xy)
        self.half = max(self.sizes["chair"]["seat_m"] / 2, BACK_AT_M + self.sizes["chair"]["back_thick_m"] / 2) + self.res / 2  # the back overhangs it
        for ch in self.chairs:  # and whatever of the structure stands within its seat's square: a chair is not in a wall,
            sd, cs, sn = ch["seat"], math.cos(ch["yaw"]), math.sin(ch["yaw"])  # so what the lidar found there is the chair
            dx, dy = self.occ.middles[:, 0] - sd["x"], self.occ.middles[:, 1] - sd["y"]
            near = self.half + self.res / 2 * (abs(cs) + abs(sn) - 1)  # turned, the square cuts cells whose middles lie outside it
            inside = (np.abs(cs * dx + sn * dy) <= near) & (np.abs(-sn * dx + cs * dy) <= near)
            inside |= (self.occ.sides < self.res / 2) & (np.hypot(dx, dy) <= FEET_M)  # and the posts within its feet's reach
            have = {self.cell(xy) for xy in ch["cells"]}
            ch["cells"] += [[round(float(x), 3), round(float(y), 3)] for x, y in self.occ.middles[inside] if self.cell((x, y)) not in have]
        self.footed = {self.cell(xy) for ch in self.chairs for xy in ch["cells"]}
        stood = {self.cell(xy) for xy in self.occ.middles} - self.footed
        for ch in self.chairs:  # a chair stands where the lidar found its feet (what then stands in it is put clear in the scene)
            ch["at"] = on_its_feet(ch["cells"], (ch["seat"]["x"], ch["seat"]["y"]))
        for ch in self.chairs:  # its back stands neither in its table's top nor in a wall (a chair a step from one, turned away)
            cs, sn = math.cos(ch["yaw"]), math.sin(ch["yaw"])
            across = [(ch["at"][0] + BACK_AT_M * cs - w * sn, ch["at"][1] + BACK_AT_M * sn + w * cs) for w in (-0.2, 0.0, 0.2)]
            if any((i + di, k + dk) in on_top for i, k in map(self.cell, across) for di in (-1, 0, 1) for dk in (-1, 0, 1)):
                ch["back"], ch["in"] = False, "the table"
            elif any(self.cell(xy) in stood for xy in across):
                ch["back"], ch["in"] = False, "the structure"
            else:
                ch["back"] = True
        for ch in self.chairs:
            sd = ch["seat"]
            parts, high = piece.chair_parts(sd["height_m"], ch["back"], self.sizes["chair"])
            name = f"{ch['kind']}_{sd['id']}"
            side = self.sizes["chair"]["seat_m"]
            look = self.site / "looks" / ch["look"] / ch["look"] if ch["look"] else None  # judged to look like this (looks/)
            piece.write(self.site / "pieces", name, ch["kind"], side, side, high, source=f"seat {sd['id']} of site {self.site.name}",
                        parts=parts, kg=self.sizes["chair"]["kg"], look=look, stuff=self.kinds.get(ch["kind"]), textures=self.site / "looks")
            if look is not None and (look.parent / f"{look.name}_bodies.json").exists() and not (self.site / "pieces" / MOVING / look.name).exists():
                # the look also comes cut into bodies with joints: the chair that moves in itself, once for all that look so
                articulated.write(self.site / "pieces" / MOVING, look.name, ch["kind"], look, source=f"look {look.name} of site {self.site.name}")
            self.out.append({"name": name, "kind": ch["kind"], "candidate": sd["id"], "x": ch["at"][0], "y": ch["at"][1],
                        "seat_seen_at": [sd["x"], sd["y"]],
                        "yaw": round(ch["yaw"], 4), "length": side, "width": side, "height": high, "mass_kg": self.sizes["chair"]["kg"],
                        "mass_from": "estimate by class", "look": f"from a photo: {ch['look']}" if ch["look"] else "boxes by class",
                        "collides_as": "base, seat and back by class" if ch["back"]
                        else f"base and seat by class: its back would stand in {ch['in']}", "move": "ok",
                        "asset": f"pieces/{name}/usd/{name}.usda", "cells": ch["cells"] or [[sd["x"], sd["y"]]],
                        "stands_on_legs": True})

    def rims_of_tops(self) -> None:
        """The cells a top is grown by: out to the legs found just outside it."""
        self.rims = {t["id"]: set() for t, _ in self.tables}  # cells a top is grown by: out to the legs found just outside it
        for cid, c in self.found.items():
            j = self.judged.get(cid)
            if not (j and any(w in ("desk", "table") for w in j["what"])):
                continue
            for xy in c["cell_middles"]:
                if self.cell(xy) in self.footed or self.cell(xy) in self.beneath:
                    continue
                d, tid, near = min((math.hypot(xy[0] - x, xy[1] - y), t["id"], (x, y)) for t, _ in self.tables for x, y in t["cell_middles"]) \
                    if self.tables else (math.inf, None, None)
                if d <= LEGS_OUT_M:
                    self.beneath[self.cell(xy)] = tid
                    steps = int(d / (self.res / 2)) + 1
                    self.rims[tid] |= {self.cell((xy[0] + (near[0] - xy[0]) * n / steps, xy[1] + (near[1] - xy[1]) * n / steps)) for n in range(steps + 1)}

    def the_candidates(self) -> None:
        """Each candidate: of the building, stools round a fixture, a table's legs, or a piece of what is left of it."""
        for cid, c in self.found.items():
            j = self.judged.get(cid)
            if j and not j.get("split") and len(j["what"]) == 1 and j["what"][0] in structure.DRAWN:
                self.built[cid] = j["what"][0]
                self.fixed[j["what"][0]] = self.fixed.get(j["what"][0], set()) | {self.cell(xy) for xy in c["cell_middles"]}
                continue
            if j and "stool" in j["what"] and all(w in ("stool", "fixture") for w in j["what"]):
                if not j.get("stools_at"):
                    self.left[cid] = "its stools are not marked"
                    continue
                solid, each, odd = _stools({self.cell(xy): tuple(xy) for xy in c["cell_middles"]}, j["stools_at"], "fixture" in j["what"], self.sizes["stool"]["half_m"])
                if solid:
                    self.built[cid] = "fixture"
                    self.fixed["fixture"] = self.fixed.get("fixture", set()) | solid
                looks = j.get("look")  # one look for them all, or one for each as they are marked (they are not all one colour)
                looks = looks if isinstance(looks, list) else [looks] * len(j["stools_at"])
                for (mx, my), st, its_look in zip(j["stools_at"], each, looks):  # a stool by its class where it is marked: the lumps there
                    if not st:                                   # are its legs', and leave the structure with it
                        continue
                    side, seat, high, leg = (self.sizes["stool"][m] for m in ("side_m", "seat_m", "seat_high_m", "leg_m"))
                    parts = [(-seat / 2, -seat / 2, seat / 2, seat / 2, high - TOP_SLAB_M, high)]
                    at, lean = side / 2 - leg / 2, (seat - side) / 2  # a foot at each corner, its leg leaning in to the seat's
                    parts += [(a * at - leg / 2, b * at - leg / 2, a * at + leg / 2, b * at + leg / 2, 0.0, high - TOP_SLAB_M,
                               a * lean, b * lean) for a in (-1, 1) for b in (-1, 1)]
                    name = f"stool_b{round(mx * 10)}_{round(my * 10)}"
                    kg = round(piece.CLASSES["stool"][1] * side * side * high, 2)
                    look = self.site / "looks" / its_look / its_look if its_look else None  # judged to look like this
                    piece.write(self.site / "pieces", name, "stool", side, side, high, source=f"candidate {cid} of site {self.site.name}",
                                parts=parts, kg=kg, look=look, stuff=self.kinds.get("stool"), textures=self.site / "looks")
                    self.out.append({"name": name, "kind": "stool", "candidate": cid, "x": round(mx, 3), "y": round(my, 3), "yaw": 0.0,
                                "length": side, "width": side, "height": high, "mass_kg": kg,
                                "mass_from": "estimate by class", "look": f"from a photo: {its_look}" if its_look else "top and legs",
                                "collides_as": "seat and legs by class",
                                "move": "ok", "asset": f"pieces/{name}/usd/{name}.usda",
                                "cells": [[round(self.ox + (i + 0.5) * self.res, 3), round(self.oy + (k + 0.5) * self.res, 3)] for i, k in sorted(st)],
                                "stands_on_legs": True})
                if not all(each):
                    self.left[cid] = "a stool is marked where nothing stands"
                elif odd:
                    self.left[cid] = "part of it is neither the fixture nor a stool"
                continue
            cells = [xy for xy in c["cell_middles"] if self.cell(xy) not in self.footed]
            if not cells:
                continue
            seated = len(cells) < len(c["cell_middles"])
            took = [self.beneath[self.cell(xy)] for xy in cells if self.cell(xy) in self.beneath]
            own = [xy for xy in cells if self.cell(xy) not in self.beneath]
            if took and len(own) < FEW_CELLS:  # a cell or two left beside a table's legs: theirs too
                self.legs[max(set(took), key=took.count)] += cells
                continue
            for xy in cells:
                if self.cell(xy) in self.beneath:
                    self.legs[self.beneath[self.cell(xy)]].append(xy)
            j, h = self.judged.get(cid), self.heights.get(cid, {})
            if not j and len(own) < TINY_CELLS:
                self.small.append(cid)
                continue
            shared = len(own) < len(c["cell_middles"])
            kinds = j and [w for w in j["what"] if not (took and w in ("desk", "table")) and not (seated and w == "chair")]
            if j and shared and not kinds:
                self.left[cid] = "the rest of it belongs to nothing that was judged"
                continue
            why = self.one(cid, kinds, bool(j and j.get("split") and not shared)) or (None if h.get("enough") else "no height measured")
            if why:
                self.left[cid] = why
                continue
            box = c
            if shared:  # what is left beside the table, boxed as the map's axes run so that it keeps out of the table
                mine = np.array([self.cell(xy) for xy in own])
                (i0, k0), (i1, k1) = mine.min(0), mine.max(0) + 1
                box = {"x": round(self.ox + (i0 + i1) / 2 * self.res, 3), "y": round(self.oy + (k0 + k1) / 2 * self.res, 3), "yaw": 0.0,
                       "length": round((i1 - i0) * self.res, 3), "width": round((k1 - k0) * self.res, 3)}
                if min(box["length"], box["width"]) < SMALL_M:
                    self.left[cid] = "too little left of it beside the table"
                    continue
                if any(i0 <= i < i1 and k0 <= k < k1 for i, k in self.beneath):
                    self.left[cid] = "what is left of it cannot be boxed apart from the table"
                    continue
            name = f"{kinds[0]}_{cid}"
            piece.write(self.site / "pieces", name, kinds[0], box["length"], box["width"], h["height_m"],
                        source=f"candidate {cid} of site {self.site.name}", stuff=self.kinds.get(kinds[0]), textures=self.site / "looks")
            self.out.append({"name": name, "kind": kinds[0], "candidate": cid, "x": box["x"], "y": box["y"], "yaw": box["yaw"],
                        "length": box["length"], "width": box["width"], "height": h["height_m"],
                        "mass_kg": piece.mass(kinds[0], box["length"], box["width"], h["height_m"]),
                        "mass_from": "estimate by class and volume", "look": "box",
                        "move": "not advised: nobody knows what it is" if kinds[0] == "unknown" else "ok",
                        "asset": f"pieces/{name}/usd/{name}.usda", "cells": own})

    def tables_on_their_legs(self) -> None:
        """Each top a piece on the legs found beneath it, those against a wall too; a top on too few is none."""
        self.by_wall = {t["id"]: [] for t, _ in self.tables}  # legs the lidar cannot tell from the wall a top stands against
        mine = {self.cell(xy) for p in self.out for xy in p["cells"]} | {self.cell(xy) for ls in self.legs.values() for xy in ls}
        walls = {self.cell(xy) for xy in self.occ.middles} - mine
        ring = {(i + di, k + dk) for i, k in walls for di in (-1, 0, 1) for dk in (-1, 0, 1)}
        for t, kind in self.tables:  # where its top comes up to the structure: a desk end-on to a wall has its legs there, in the
            own = _closed({self.cell(xy) for xy in t["cell_middles"]}) - ring  # wall's cells (the office's desk by the window)
            for i, k in sorted(own):
                xy = (self.ox + (i + 0.5) * self.res, self.oy + (k + 0.5) * self.res)
                if (any((i + di, k + dk) in ring for di in (-1, 0, 1) for dk in (-1, 0, 1))
                        and all(math.hypot(xy[0] - ch["seat"]["x"], xy[1] - ch["seat"]["y"]) > self.half * math.sqrt(2) for ch in self.chairs)
                        and all(math.hypot(xy[0] - x, xy[1] - y) >= WALL_LEGS_M for x, y in self.by_wall[t["id"]] + self.legs[t["id"]])):
                    self.by_wall[t["id"]].append([round(xy[0], 3), round(xy[1], 3)])
        for t, kind in list(self.tables):  # a top on too few legs to hold it up is no piece: it would fall over, and legs put
            mid = np.mean(t["cell_middles"], axis=0)  # where a table's are by its class stood where the robot had stood
            self.legs[t["id"]] += self.by_wall[t["id"]]
            if not _holds(self.legs[t["id"]], mid):  # (the office's desk by the window, a chair pushed under it, 2026-11-20)
                self.left[t["id"]] = "the lidar found too few legs to hold its top up"
                self.tables.remove((t, kind))
                del self.legs[t["id"]]
        taken = {self.cell(xy) for p in self.out for xy in p["cells"]} | {self.cell(xy) for ls in self.legs.values() for xy in ls}
        stays = {(i + di, k + dk) for i, k in {self.cell(xy) for xy in self.occ.middles} - taken
                 for di in (-1, 0, 1) for dk in (-1, 0, 1)}  # what stays in the structure, and a cell round it
        for t, kind in self.tables:
            own = _closed({self.cell(xy) for xy in t["cell_middles"]} | self.rims[t["id"]]) - stays  # a top does not reach into a wall
            flat = _tops(own, stays, {self.cell(xy) for xy in self.legs[t["id"]]}) or _rects(own)  # it stands as the map's axes run
            i0, k0 = min(r[0] for r in flat), min(r[1] for r in flat)
            i1, k1 = max(r[2] for r in flat), max(r[3] for r in flat)
            x, y = self.ox + (i0 + i1) / 2 * self.res, self.oy + (k0 + k1) / 2 * self.res
            high = t["height_m"]
            parts = [(self.ox + a * self.res - x, self.oy + b * self.res - y, self.ox + c * self.res - x, self.oy + d * self.res - y, high - TOP_SLAB_M, high)
                     for a, b, c, d in flat]
            under = {self.cell(xy) for xy in self.legs[t["id"]]}
            for (cx, cy), side, mid in zip(self.occ.corners, self.occ.sides, self.occ.middles):  # its legs: the structure's own boxes there
                if self.cell(mid) in under:
                    slim = min(CLEAR_M, side / 4)
                    parts.append((cx - x + slim, cy - y + slim, cx + side - x - slim, cy + side - y - slim, 0.0, high - TOP_SLAB_M))
            for lx, ly in self.by_wall[t["id"]]:  # a cell each, slimmer as the others are
                parts.append((lx - self.res / 2 + CLEAR_M - x, ly - self.res / 2 + CLEAR_M - y, lx + self.res / 2 - CLEAR_M - x,
                              ly + self.res / 2 - CLEAR_M - y, 0.0, high - TOP_SLAB_M))
            drawn = parts[:len(flat)]  # what is seen of it: its top, and a leg for each cluster of the cells beneath it
            under |= {self.cell(xy) for xy in self.by_wall[t["id"]]}  # (the cells themselves collide: the map has each of them)
            if (self.kinds.get(kind, {}).get("legs") or {}).get("at") == "ends":
                # the site says how this class's tables stand: a frame at each end (two posts and a bar under the
                # top between them), one more in the middle of a long one. Seen so; what collides is as found
                lo2 = (self.ox + i0 * self.res - x, self.oy + k0 * self.res - y)  # the top's box round the piece's own middle
                hi2 = (self.ox + i1 * self.res - x, self.oy + k1 * self.res - y)
                along = 0 if hi2[0] - lo2[0] >= hi2[1] - lo2[1] else 1  # the way the top is long
                ends = [lo2[along] + FRAME_IN_M, hi2[along] - FRAME_IN_M] + ([(lo2[along] + hi2[along]) / 2] if hi2[along] - lo2[along] > FRAME_MID_M else [])
                a0, a1 = lo2[1 - along] + FRAME_IN_M, hi2[1 - along] - FRAME_IN_M
                under_top, thin = high - TOP_SLAB_M, LEG_POST_M / 2
                for e in ends:
                    bars = [(e - thin, a0 - thin, e + thin, a0 + thin, 0.0, under_top), (e - thin, a1 - thin, e + thin, a1 + thin, 0.0, under_top),
                            (e - thin, a0 - thin, e + thin, a1 + thin, under_top - LEG_POST_M, under_top)]
                    drawn += [b if along == 0 else (b[1], b[0], b[3], b[2], b[4], b[5]) for b in bars]
            elif under:
                lo = np.array(list(under)).min(0) - 1
                a = np.zeros(tuple(np.array(list(under)).max(0) - lo + 2), bool)
                a[tuple((np.array(list(under)) - lo).T)] = True
                groups = candidates.grouped(a)
                corners = np.array([(i, k) for i in (i0, i1) for k in (k0, k1)], float)
                for g in range(1, int(groups.max()) + 1):
                    held = np.argwhere(groups == g) + lo
                    (a0, b0), (a1, b1) = held.min(0), held.max(0) + 1
                    if max(a1 - a0, b1 - b0) * self.res > LEG_SEEN_M:
                        # too wide for a leg: the feet of chairs pushed under the top, as the lidar saw them over an
                        # evening (they collide, as found). What is seen of it is a leg where it comes nearest a
                        # corner of the top, where a table's legs stand
                        near = held[np.argmin(np.linalg.norm(held[:, None, :] + 0.5 - corners[None], axis=2).min(axis=1))]
                        px, py = self.ox + (near[0] + 0.5) * self.res - x, self.oy + (near[1] + 0.5) * self.res - y
                        drawn.append((px - LEG_POST_M / 2, py - LEG_POST_M / 2, px + LEG_POST_M / 2, py + LEG_POST_M / 2, 0.0, high - TOP_SLAB_M))
                        continue
                    drawn.append((self.ox + a0 * self.res - x + CLEAR_M, self.oy + b0 * self.res - y + CLEAR_M, self.ox + a1 * self.res - x - CLEAR_M,
                                  self.oy + b1 * self.res - y - CLEAR_M, 0.0, high - TOP_SLAB_M))
            length, width = (i1 - i0) * self.res, (k1 - k0) * self.res
            kg = round(piece.CLASSES[kind][1] * t["area_m2"] * high, 2)
            name = f"{kind}_{t['id']}"
            its_look = (self.judged.get(t["id"]) or {}).get("look")  # judged to look like this (looks/): seen so, its boxes only collide
            look = self.site / "looks" / its_look / its_look if its_look else None
            piece.write(self.site / "pieces", name, kind, length, width, high, source=f"{'candidate ' + t['of'] if 'of' in t else 'table top ' + t['id']} of site {self.site.name}",
                        parts=parts, kg=kg, drawn=drawn, look=look, stuff=self.kinds.get(kind), textures=self.site / "looks")
            self.out.append({"name": name, "kind": kind, "candidate": t.get("of", t["id"]), "x": round(x, 3), "y": round(y, 3), "yaw": 0.0,
                        "length": round(length, 3), "width": round(width, 3), "height": high, "mass_kg": kg,
                        "mass_from": "estimate by class, the top's area and its height",
                             "look": f"from a photo: {its_look}" if its_look else "top and legs",
                        "move": "ok", "asset": f"pieces/{name}/usd/{name}.usda", "cells": self.legs[t["id"]],
                        "stands_on_legs": True})

    def written(self) -> dict:
        """The pieces listed (pieces.json) and the structure without them (shell.usda)."""
        self.out += self.doors
        own = np.array([xy for p in self.out for xy in p["cells"]], float).reshape(-1, 2)
        keep = np.ones(len(self.occ.sides), bool)
        if len(own):  # a box of the structure goes with the piece whose cell it stands in
            taken = {self.cell(xy) for xy in own}
            keep = np.array([self.cell(xy) not in taken for xy in self.occ.middles])
        apart = {}  # the building's parts that were told apart, each under its own label in the shell
        for part, theirs in self.fixed.items():
            apart[part] = np.array([self.cell(xy) in theirs for xy in self.occ.middles[keep]])
        structure.write(Occupancy(self.occ.corners[keep], self.occ.sides[keep], [], self.occ.low), self.site / "shell.usda", apart,
                        height=structure.raised_in(self.site))
        (self.site / "pieces.json").write_text(json.dumps({"pieces": self.out, "left_in_the_structure": self.left, "of_the_building": self.built,
                                                      "area": self.area, "outside_the_area": self.outside, "too_small": self.small,
                                                      "against_the_wall": self.against,
                                                      "walls_not_judged": [w["id"] for w in self.stretches if w["id"] not in self.judged],
                                                      "walls": len(self.stretches)},
                                                     ensure_ascii=False, indent=1), encoding="utf-8")
        return {"pieces": len(self.out), "left_in_the_structure": len(self.left), "boxes_moved_out_of_the_structure": int((~keep).sum())}


def pieces(site: Path) -> dict:
    """The site's pieces, from what was judged (judgments.json). A table top (surfaces.json) judged to be one thing
    is a piece of its top, as the cloud shows it, on the legs the lidar found beneath; a candidate judged to be
    one thing besides the table that took some of its cells is a piece of the cells left to it."""
    it = Inventory(site)
    for turn in (it.parts_of_candidates, it.stretches_of_wall, it.table_tops, it.chairs_at_seats, it.rims_of_tops,
                 it.the_candidates, it.tables_on_their_legs):
        turn()
    return it.written()
