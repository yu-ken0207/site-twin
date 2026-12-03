"""Which pieces of a scene stand in something: their collision boxes against each other's and the structure's.

A scene whose pieces start inside one another fails the rest test (Site Scene Spec, Physical Plausibility) only after half a minute of
Isaac, and the test says who moved, not whom it stood in. This reads it off the scene's file.
"""
from __future__ import annotations

from pathlib import Path

import numpy as np
from pxr import Usd, UsdGeom, UsdPhysics

TOUCH_M = 1e-4  # closer than this is touching, not standing in


def _boxes(flat: Path) -> list[tuple[str, np.ndarray]]:
    """Every collision box of the scene (its eight corners, in the scene's frame) with whose it is: a piece's name
    or "structure". Colliders are meshes of boxes, eight points each."""
    return [(owner, box) for owner, box, _ in _boxes_at(flat)]


def _boxes_at(flat: Path) -> list[tuple[str, np.ndarray, str]]:
    """...and the prim each is of."""
    out = []
    stage = Usd.Stage.Open(str(flat))
    for prim in stage.Traverse():
        if not prim.HasAPI(UsdPhysics.CollisionAPI) or not (prim.IsA(UsdGeom.Mesh) or prim.IsA(UsdGeom.Sphere)):
            continue
        if prim.IsA(UsdGeom.Sphere):  # a ball (a caster's wheel): the box round it
            r = float(UsdGeom.Sphere(prim).GetRadiusAttr().Get())
            points = np.array([[x, y, z] for z in (-r, r) for x, y in ((-r, -r), (r, -r), (r, r), (-r, r))])
        else:
            points = np.array(UsdGeom.Mesh(prim).GetPointsAttr().Get())
        if len(points) % 8:  # the floor
            continue
        parts = str(prim.GetPath()).split("/")
        owner = parts[parts.index("Pieces") + 1] if "Pieces" in parts else "structure"
        world = (np.c_[points, np.ones(len(points))] @ np.array(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(0)))[:, :3]
        out += [(owner, b, str(prim.GetPath())) for b in world.reshape(-1, 8, 3)]
    return out


def _outline(box: np.ndarray) -> np.ndarray:
    pts = np.unique(np.round(box[:, :2], 4), axis=0)
    c = pts.mean(0)
    return pts[np.argsort(np.arctan2(pts[:, 1] - c[1], pts[:, 0] - c[0]))]


def _cross(a: np.ndarray, b: np.ndarray) -> bool:
    """Two upright boxes' outlines on the floor overlap (no line between them)."""
    for poly in (a, b):
        for k in range(len(poly)):
            e = poly[(k + 1) % len(poly)] - poly[k]
            n = np.array([-e[1], e[0]]) / (np.hypot(*e) + 1e-12)
            pa, pb = a @ n, b @ n
            if min(pa.max() - pb.min(), pb.max() - pa.min()) <= TOUCH_M:
                return False
    return True


def find(flat: Path) -> dict[str, list[str]]:
    """Each piece that stands in something, with what it stands in."""
    boxes = _boxes(flat)
    own = np.array([o for o, _ in boxes])
    lo, hi = np.array([b.min(0) for _, b in boxes]), np.array([b.max(0) for _, b in boxes])
    out: dict[str, set[str]] = {}
    for i in np.nonzero(own != "structure")[0]:
        near = np.all((lo < hi[i] - TOUCH_M) & (hi > lo[i] + TOUCH_M), axis=1) & (own != own[i])
        for j in np.nonzero(near)[0]:
            if _cross(_outline(boxes[i][1]), _outline(boxes[j][1])):
                out.setdefault(str(own[i]), set()).add(str(own[j]))
                if own[j] != "structure":
                    out.setdefault(str(own[j]), set()).add(str(own[i]))
    return {k: sorted(v) for k, v in sorted(out.items())}


CLEAR_REACH_M, CLEAR_STEP_M = 1.0, 0.02  # how far a piece is looked a place for, and how finely


def clear(flat: Path, names: list[str], tables: set[str]) -> tuple[dict[str, list[float]], list[str]]:
    """For each of the pieces NAMES that stands in something, the shortest way (dx, dy) to where it stands in
    nothing, the others where they are (those moved before it where they were moved to). A piece measured by its
    seat alone and put in at its true size (a chair with its arms and its casters) starts inside the table it was
    pushed under or the chair beside it; a body that starts inside another is thrown out of it. None is given
    for a piece no place within CLEAR_REACH_M is clear for.

    The legs of TABLES do not stand in its way: beneath a table's top the lidar finds the feet of every chair
    pushed under it, and the build, which knows a chair only where the depth camera found its seat, gave the top
    all of them as legs (the office's long table: 137 cells). Where a chair then stands, those cells were a
    chair's feet; the prims they are of are returned too, to be left out of the scene."""
    boxes = _boxes_at(flat)
    own = np.array([o for o, _, _ in boxes])
    pts = np.array([b for _, b, _ in boxes])
    paths = np.array([p for _, _, p in boxes])
    leg = np.isin(own, sorted(tables)) & (pts[:, :, 2].min(axis=1) < 1e-3)
    steps = np.arange(-CLEAR_REACH_M, CLEAR_REACH_M + 1e-9, CLEAR_STEP_M)
    ways = sorted(((float(np.hypot(dx, dy)), float(dx), float(dy)) for dx in steps for dy in steps if np.hypot(dx, dy) <= CLEAR_REACH_M))
    out, feet = {}, np.zeros(len(pts), bool)

    def crossed(mine: np.ndarray, which: np.ndarray) -> np.ndarray:
        """Which of the boxes WHICH (a mask) any of MINE stands in."""
        hit = np.zeros(len(pts), bool)
        lo, hi = pts.min(axis=1), pts.max(axis=1)
        for b in mine:
            near = which & np.all((lo < b.max(0) - TOUCH_M) & (hi > b.min(0) + TOUCH_M), axis=1)
            for k in np.flatnonzero(near):
                hit[k] = hit[k] or _cross(_outline(b), _outline(pts[k]))
        return hit
    for name in names:
        mine, solid = pts[own == name], (own != name) & ~leg
        way = next(((dx, dy) for _, dx, dy in ways if not crossed(mine + (dx, dy, 0.0), solid).any()), None)
        if way is None:
            out[name] = None
            continue
        if way != (0.0, 0.0):
            out[name] = [round(way[0], 3), round(way[1], 3)]
            pts[own == name] += (way[0], way[1], 0.0)
        feet |= crossed(pts[own == name], leg)
    return out, sorted(set(paths[feet].tolist()))
