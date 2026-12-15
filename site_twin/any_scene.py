"""A scene made by other means, measured as a site's twin is: what it says of itself, and how far what a robot's
lidar would find in it is from what the robot found on the spot (Site Scene Spec, Format Conformance, Collision Completeness, Scene Fidelity).

Nothing here needs the scene to have been built by this project. What it does need: a source folder (docs/INPUT_SPEC.md)
with two real runs of the same place, and the scene standing where the robot's map has it (PLACED says so when it
does not). What cannot be known of a scene made elsewhere is said, not assumed: whether it was built from the very
run it is measured on (a scene is no test of the run it was made of).
"""
from __future__ import annotations

from pathlib import Path

from . import lidar
from .source import Source

SEEN_AT_M, NEAR_M = 0.2, 0.1  # what is drawn is cut at this height and has to have a collider within this of it
THROUGH_MAX = 0.05  # this much of what is drawn may stand where nothing collides (a look reaches a little past its colliders)


def says(usd: Path) -> dict:
    """What the scene says of itself, and which of the spec's conditions on a scene's form that meets."""
    from pxr import Usd, UsdGeom, UsdPhysics, UsdSemantics
    stage = Usd.Stage.Open(str(usd))
    meshes = [p for p in stage.Traverse() if p.IsA(UsdGeom.Mesh)]
    shapes = (UsdGeom.Cube, UsdGeom.Cylinder, UsdGeom.Capsule, UsdGeom.Cone, UsdGeom.Sphere)  # scanned as the faces that stand for them
    other = [p for p in stage.Traverse() if p.IsA(UsdGeom.Gprim) and not p.IsA(UsdGeom.Mesh) and not any(p.IsA(k) for k in shapes)]

    def labelled(p) -> bool:  # on itself or on what it is a part of
        while p and p.IsValid() and not p.IsPseudoRoot():
            if UsdSemantics.LabelsAPI(p, "class").GetLabelsAttr().Get():
                return True
            p = p.GetParent()
        return False
    with_collider = sum(p.HasAPI(UsdPhysics.CollisionAPI) for p in meshes)
    # what is drawn without colliding itself (a piece's look beside its collider boxes) is no fault where something
    # that collides stands in its place: its cut at SEEN_AT_M lies within NEAR_M of a collider's
    through = 0.0
    if with_collider and with_collider < len(meshes):
        import numpy as np
        drawn, solid = lidar.sections(usd, SEEN_AT_M, seen_only=True), lidar.sections(usd, SEEN_AT_M)
        if len(drawn):
            ends = lambda seg: np.vstack([seg[:, 0] + (seg[:, 1] - seg[:, 0]) * k for k in np.linspace(0, 1, 5)])
            a, b = ends(drawn), ends(solid) if len(solid) else np.zeros((0, 2))
            lo = np.floor(np.vstack((a, b)).min(axis=0) / NEAR_M).astype(int) - 1
            has = {tuple(c) for c in np.unique(np.floor(b / NEAR_M).astype(int) - lo, axis=0).tolist()}
            near = lambda c: any((c[0] + i, c[1] + k) in has for i in (-1, 0, 1) for k in (-1, 0, 1))
            cells_ = np.unique(np.floor(a / NEAR_M).astype(int) - lo, axis=0).tolist()
            through = sum(not near(c) for c in cells_) / max(len(cells_), 1)
    found = {"metres_per_unit": UsdGeom.GetStageMetersPerUnit(stage), "up_axis": str(UsdGeom.GetStageUpAxis(stage)),
             "default_prim": str(stage.GetDefaultPrim().GetPath()) if stage.GetDefaultPrim() else None,
             "meshes": len(meshes), "with_collider": with_collider, "drawn_where_nothing_collides": round(through, 3),
             "with_label": sum(labelled(p) for p in meshes),
             "bodies": sum(p.HasAPI(UsdPhysics.RigidBodyAPI) for p in stage.Traverse()),
             "shapes_not_meshes": len(other)}
    formed = found["metres_per_unit"] == 1.0 and found["up_axis"] == "Z" and found["default_prim"] is not None
    collides = found["meshes"] > 0 and found["with_collider"] > 0 and through <= THROUGH_MAX and found["with_label"] == found["meshes"]
    return {"found": found,
            "format_conformance": {"result": "pass" if formed else "fail", "asks": "metres, z up, a default prim"},
            "collision_completeness": {"result": "pass" if collides else "fail", "asks": "what is drawn collides, itself or by a collider standing where it is, and is labelled, itself or by what it is part of",
                   "pending": ["that the navigation map is occupied exactly under what stands is not checked: no map was built with this scene"]}}


def placed_by_fit(usd: Path, src: Source, run: str) -> dict:
    """Where the scene stands on the robot's map, found by laying what the real run's lidar found standing on what
    stands in the scene (cut at the lidar's height): the turn and shift (x, y, yaw) to give as PLACED, with how
    much of what the robot found then lies on the scene, and how much it would turned otherwise (close together:
    a place alike both ways round, and the fit is not to be trusted). The robot's cells are laid on the scene and
    not the other way: all the robot found is in a true scene, while much of a scene (the far side of every wall,
    the rooms the run never entered) is nothing the robot found."""
    import math

    import numpy as np

    from . import cells, place
    real = src.run(run)
    _, _, _, _, height, _ = lidar.beams(real)
    seg = lidar.sections(usd, height)
    if not len(seg):
        raise SystemExit(f"nothing of {usd} stands at {height} m, the height of the robot's lidar")
    long = np.linalg.norm(seg[:, 1] - seg[:, 0], axis=1)
    pts = np.vstack([a + (b - a) * np.linspace(0, 1, max(2, int(n / cells.CELL * 4) + 1))[:, None] for a, b, n in zip(seg[:, 0], seg[:, 1], long)])
    fine = cells.CELL / 2  # the scene drawn finer than the robot's cells: laid cell on cell, the fit is half a cell off
    lo = np.floor(pts.min(axis=0) / fine).astype(int) - 2
    ij = np.unique(np.floor(pts / fine).astype(int) - lo, axis=0)
    w, h = ij.max(axis=0) + 3
    pgm = np.full((h, w), 254, np.uint8)  # the scene as a map place reads: rows from the top, occupied where something stands
    pgm[h - 1 - ij[:, 1], ij[:, 0]] = 0
    path = real.poses()[:, 1:3]
    box = tuple(math.floor(v / cells.CELL) for v in (*(path.min(axis=0) - lidar.REACH_M - 0.5), *(path.max(axis=0) + lidar.REACH_M + 0.5)))
    occ = cells.Snapshot.of(run, real.lidar(), box).occ  # [i along x, j along y]
    found = (np.argwhere(occ) + (box[0], box[1]) + 0.5) * cells.CELL
    if len(found) < 50:
        raise SystemExit(f"the run {run} found too little standing to lay a scene by ({len(found)} cells)")
    got = place.fit(found, pgm, fine, (float(lo[0] * fine), float(lo[1] * fine)), as_they_are=True)  # the map's frame into the scene's
    back = -got["yaw"]  # and the scene's into the map's: q = R p + t gives p = R' (q - t)
    c, sn = math.cos(back), math.sin(back)
    return {"placed": [round(-(c * got["x"] - sn * got["y"]), 4), round(-(sn * got["x"] + c * got["y"]), 4), round(math.remainder(back, math.tau), 5)],
            "share_of_what_the_robot_found_on_the_scene": got["share_on_the_map"], "share_turned_otherwise": got["share_turned_otherwise"]}


def measure(usd: Path, src: Source, replayed: str, other: str, area: tuple[float, float, float, float] | None = None,
            placed: tuple[float, float, float] | None = None, picture: Path | None = None) -> dict:
    said = says(usd)
    f = said["found"]
    r = lidar.report(usd, src, replayed, other, area, picture, placed)
    ratio = r["twin"][0]["ratio"]
    notes = ["whether the scene was built from the run it is measured on is not known here: measure it on a run it was not made of"]
    if f["with_collider"] == 0:
        notes.append("nothing in the scene is a collider: every mesh was taken to stand")
    if f["shapes_not_meshes"]:
        notes.append(f"{f['shapes_not_meshes']} shapes that are neither meshes nor cubes, cylinders, capsules, cones or spheres were not scanned")
    if r["twin"][0]["occupied"] == 0:
        notes.append("the lidar found nothing of the scene along the run: it does not stand where the robot drove (see PLACED)")
    return {"scene": str(usd), **said,
            "scene_fidelity": {"result": "pass" if lidar.within(r["twin"][0]["deviation"]) else "fail",
                   "found": {"lidar_gap": {"deviation_cm": r["twin"][0]["deviation"], "deviation_max_cm": lidar.DEVIATION_MAX_CM,
                                           "yardstick_deviation_cm": r["yardstick"]["deviation"],
                                           "ratio": round(ratio, 3), "share": round(r["twin"][0]["share"], 4),
                                           "tested_on": [replayed], "yardstick": r["yardstick"]["runs"],
                                           "yardstick_share": round(r["yardstick"]["share"], 4),
                                           "scene_only_cells": r["twin"][0]["twin_only"], "real_only_cells": r["twin"][0]["real_only"],
                                           **({"area": list(area)} if area else {}), **({"placed": list(placed)} if placed else {})}},
                   "pending": ["a route driven in the scene is not part of this measure"]},
            "notes": notes}
