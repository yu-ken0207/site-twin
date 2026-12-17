"""The lidar a robot would have in a scene, against the lidar a real robot had on the site (Site Scene Spec, Scene Fidelity).

The scene's colliders are cut at the height of the lidar and rays cast in that plane from where a real run's scans
were taken; the returns are counted on the same 5 cm cells as the real run's (cells.Counts), and the two compared
as the cockpit compares patrols: the cells one found occupied where the other saw the floor clear with nothing
occupied within 10 cm, both ways round, as a share of all the cells either found occupied within REACH_M of the
path. That share, divided by the same share between two real runs, is the lidar gap ratio.

No simulator is run. The office's scene replayed in Isaac Sim with a PhysX lidar (novacarter-agent-sim
office_twin.py REPLAY, 2026-11-20) gave a ratio of 0.919; cast here, 0.903.
"""
from __future__ import annotations

import math
from pathlib import Path

import numpy as np

from . import cells, occupancy
from .source import Run, Source, at

HALVES_MAX_CM = 20.0  # a run's halves further apart than this on average: its pose drifted. Garage runs: 5-9 cm
# localised or on the simulator's odometry, 40-50 cm with odometry drifting 0.3 or 1 degree a metre (2026-12-15)
HALVES_CELLS = 200  # a run's two halves both found this many boundary cells where both went: it came back where it had been
REACH_M = 3.0  # cells within this of where the robot went are compared (a patrol's reach in amr-cockpit)
PIXEL_M = 0.01  # the cut is drawn this fine: a chair leg is a post of 2 cm
STEP_RAD = math.radians(0.5)  # between a lidar's beams, where neither its scans nor site.yaml say


ROUND = 24  # a round shape is cut as a prism of this many sides


def _faces(prim) -> tuple[np.ndarray, np.ndarray, np.ndarray] | None:
    """A shape's own points, and its faces (how many corners each, which points): a mesh as it is, a cube, cylinder,
    capsule, cone or sphere as the faces that stand for it. Nothing for what is no such shape."""
    from pxr import UsdGeom
    if prim.IsA(UsdGeom.Mesh):
        m = UsdGeom.Mesh(prim)
        return (np.array(m.GetPointsAttr().Get() or [], float).reshape(-1, 3), np.array(m.GetFaceVertexCountsAttr().Get() or [], int),
                np.array(m.GetFaceVertexIndicesAttr().Get() or [], int))
    if prim.IsA(UsdGeom.Cube):
        h = (UsdGeom.Cube(prim).GetSizeAttr().Get() or 2.0) / 2
        pts = np.array([[x, y, z] for z in (-h, h) for x, y in ((-h, -h), (h, -h), (h, h), (-h, h))], float)
        return pts, np.full(6, 4), np.array([0, 3, 2, 1, 4, 5, 6, 7, 0, 1, 5, 4, 1, 2, 6, 5, 2, 3, 7, 6, 3, 0, 4, 7])
    turn = np.linspace(0, 2 * np.pi, ROUND, endpoint=False)
    ring = np.column_stack((np.cos(turn), np.sin(turn)))
    if prim.IsA(UsdGeom.Sphere):
        r = UsdGeom.Sphere(prim).GetRadiusAttr().Get() or 1.0
        lat = np.linspace(-np.pi / 2, np.pi / 2, ROUND // 2 + 1)
        pts = np.vstack([np.column_stack((r * np.cos(a) * ring, np.full(ROUND, r * np.sin(a)))) for a in lat])
        rings = len(lat)
    else:
        for kind in (UsdGeom.Cylinder, UsdGeom.Capsule, UsdGeom.Cone):
            if prim.IsA(kind):
                g = kind(prim)
                break
        else:
            return None
        r, high, axis = g.GetRadiusAttr().Get() or 1.0, g.GetHeightAttr().Get() or 2.0, g.GetAxisAttr().Get() or "Z"
        if prim.IsA(UsdGeom.Capsule):  # its round ends as a ring half way out: near enough for a cut across it
            levels = [(-high / 2 - r, 0.0), (-high / 2 - r / 2, 0.87 * r), (-high / 2, r), (high / 2, r), (high / 2 + r / 2, 0.87 * r), (high / 2 + r, 0.0)]
        elif prim.IsA(UsdGeom.Cone):
            levels = [(-high / 2, r), (high / 2, 0.0)]
        else:
            levels = [(-high / 2, r), (high / 2, r)]
        pts = np.vstack([np.column_stack((rr * ring, np.full(ROUND, z))) for z, rr in levels])
        pts = pts[:, {"X": [2, 0, 1], "Y": [1, 2, 0], "Z": [0, 1, 2]}[str(axis)]]
        rings = len(levels)
    k = np.arange(ROUND)
    quads = np.concatenate([np.column_stack((a * ROUND + k, a * ROUND + (k + 1) % ROUND, (a + 1) * ROUND + (k + 1) % ROUND, (a + 1) * ROUND + k))
                            for a in range(rings - 1)])
    return pts, np.full(len(quads), 4), quads.reshape(-1)


def sections(usd: Path, height: float, placed: tuple[float, float, float] | None = None, seen_only: bool = False) -> np.ndarray:
    """The scene's colliders cut at HEIGHT above the floor: the segments (N x 2 x 2, metres) where the plane meets
    their faces. A scene made elsewhere is taken as it says it is: in its own unit, with its own axis up, and, where
    nothing in it is a collider, by every shape it has (meshes, and cubes, cylinders, capsules, cones and spheres). PLACED: where its origin stands on the robot's map and how it is
    turned there (x, y, yaw), when it was not made on that map."""
    from pxr import Usd, UsdGeom, UsdPhysics
    stage, cache, out = Usd.Stage.Open(str(usd)), UsdGeom.XformCache(), []
    unit, y_up = UsdGeom.GetStageMetersPerUnit(stage), UsdGeom.GetStageUpAxis(stage) == UsdGeom.Tokens.y
    meshes = [p for p in stage.Traverse() if p.IsA(UsdGeom.Gprim) and UsdGeom.Imageable(p).ComputeVisibility() != UsdGeom.Tokens.invisible]
    if seen_only:  # what is drawn and does not collide itself: to ask whether something that does stands where it is
        meshes = [p for p in meshes if not p.HasAPI(UsdPhysics.CollisionAPI)]
    elif any(p.HasAPI(UsdPhysics.CollisionAPI) for p in meshes):
        meshes = [p for p in meshes if p.HasAPI(UsdPhysics.CollisionAPI) and UsdPhysics.CollisionAPI(p).GetCollisionEnabledAttr().Get() is not False]
    for prim in meshes:
        shape, to_world = _faces(prim), np.array(cache.GetLocalToWorldTransform(prim), float)
        if shape is None or len(shape[0]) == 0:
            continue
        points = (shape[0] @ to_world[:3, :3] + to_world[3, :3]) * unit
        if y_up:  # y up, z towards the viewer: x stays, the floor's other axis is -z
            points = np.column_stack((points[:, 0], -points[:, 2], points[:, 1]))
        if placed is not None:
            points = points @ cells.turn_z(placed[2]).T + (placed[0], placed[1], 0.0)
        corners, index = shape[1], shape[2]
        first = np.cumsum(corners) - corners
        for k in np.unique(corners):
            faces = index[first[corners == k][:, None] + np.arange(k)]
            a, b = points[faces], points[np.roll(faces, -1, axis=1)]  # each face's edges
            through = (a[..., 2] - height) * (b[..., 2] - height) < 0
            share = (height - a[..., 2]) / np.where(through, b[..., 2] - a[..., 2], 1.0)
            where = a[..., :2] + share[..., None] * (b[..., :2] - a[..., :2])
            cut = through.sum(axis=1) == 2  # a face the plane passes through is cut along one segment
            out.append(where[cut][through[cut]].reshape(-1, 2, 2))
    return np.concatenate(out) if out else np.zeros((0, 2, 2))


def cast(segments: np.ndarray, origins: np.ndarray, angles: np.ndarray, reach: float) -> np.ndarray:
    """How far each ray goes before it meets a segment (inf: nothing within REACH). ORIGINS: where each scan was
    taken (N x 2); ANGLES: its beams' directions on the map (N x B). The segments are drawn PIXEL_M fine and each
    ray stepped by how far the nearest of them is from where it has got to."""
    import cv2
    lo = np.minimum(segments.reshape(-1, 2).min(axis=0), origins.min(axis=0)) - 0.5
    hi = np.maximum(segments.reshape(-1, 2).max(axis=0), origins.max(axis=0)) + 0.5
    w, h = np.ceil((hi - lo) / PIXEL_M).astype(int)
    drawn = np.full((h, w), 255, np.uint8)
    cv2.polylines(drawn, list(np.round((segments - lo) / PIXEL_M).astype(np.int32)), False, 0, 1)
    away = cv2.distanceTransform(drawn, cv2.DIST_L2, 5) * PIXEL_M
    start = np.repeat(origins, angles.shape[1], axis=0)
    along = np.column_stack((np.cos(angles.ravel()), np.sin(angles.ravel())))
    gone, going = np.zeros(len(start)), np.arange(len(start))
    while len(going):
        ij = np.floor((start[going] + gone[going, None] * along[going] - lo) / PIXEL_M).astype(int)
        inside = (ij[:, 0] >= 0) & (ij[:, 0] < w) & (ij[:, 1] >= 0) & (ij[:, 1] < h)
        clear = np.where(inside, away[np.clip(ij[:, 1], 0, h - 1), np.clip(ij[:, 0], 0, w - 1)], np.inf)
        met = clear < 1.5 * PIXEL_M
        gone[going[~met]] += np.maximum(clear[~met], PIXEL_M)
        past = ~met & (gone[going] > reach)
        gone[going[past]] = np.inf
        going = going[~met & ~past]
    return gone.reshape(angles.shape)


def beams(run: Run) -> tuple[np.ndarray, np.ndarray, np.ndarray, float, tuple[float, float | None]]:
    """How the run's lidar scanned: the robot's pose at each scan (N x 3), its beams' directions in its own frame,
    how it is mounted (R, t) and at what height it is cast, and its range. A 3D lidar is cast as the planar one
    its sweeps are cut to (robot.lidar_height); a planar one where it is mounted."""
    lidar, poses = run._sensor("lidar"), run.poses()
    near, far = lidar.get("range") or (0.0, None)
    R, t = (np.asarray(v, float) for v in run._lidar_mount())
    scans = run.dir / "scans.npz"
    if not scans.exists():
        raise SystemExit(f"{run.name} kept no lidar's scans (scans.npz): a scene's lidar is compared with a lidar's")
    with np.load(scans) as z:
        if "ranges" in z.files:
            return at(poses, z["t"]), float(z["angle_min"]) + float(z["angle_step"]) * np.arange(z["ranges"].shape[1]), R, t, float(t[2]), (near, far)
        if "points" in z.files:
            every = at(poses, z["t"][run._still(poses, z["t"])])
            return every, np.arange(-math.pi, math.pi, lidar.get("step", STEP_RAD)), np.eye(3), np.array([t[0], t[1], 0.0]), run._lidar_height(), (near, far)
    # counted into cells as it drove: the scans themselves are gone, so site.yaml says how they were taken
    if "sees" not in lidar or "every" not in lidar:
        raise SystemExit(f"{run.name} kept its lidar as cells: site.yaml's sensors.lidar has to say which way it sees "
                         "(sees: [from, to], radians), how far apart its beams are (step) and how often a scan was "
                         "counted (every, seconds) (docs/INPUT_SPEC.md 4.4)")
    times = np.arange(poses[0, 0], poses[-1, 0] + 1e-9, float(lidar["every"]))
    return at(poses, times), np.arange(lidar["sees"][0], lidar["sees"][1] + 1e-9, lidar.get("step", STEP_RAD)), R, t, float(t[2]), (near, far)


def scanned(usd: Path, run: Run, placed: tuple[float, float, float] | None = None) -> dict[str, np.ndarray]:
    """What the run's lidar would have counted (cells: hits, free) had the robot driven the same way in the scene."""
    poses, own, R, t, height, (near, far) = beams(run)
    far = far or cells.FREE_M  # as the real run's returns are used (source.Run.lidar)
    turn = np.stack([cells.turn_z(yaw)[:2, :2] for yaw in poses[:, 2]])
    origins = poses[:, :2] + turn @ t[:2]
    ahead = (R @ np.column_stack((np.cos(own), np.sin(own), np.zeros(len(own)))).T).T[:, :2]  # the beams on the robot
    angles = poses[:, 2:3] + np.arctan2(ahead[:, 1], ahead[:, 0])[None, :]
    went = cast(sections(usd, height, placed), origins, angles, far)
    counts = cells.Counts()
    for origin, angle, r in zip(origins, angles, went):
        back = (r > near) & (r < far)
        counts.add(origin + r[back, None] * np.column_stack((np.cos(angle[back]), np.sin(angle[back]))), (origin[0], origin[1]))
    return counts.rows()


def near_path(box: cells.Box, path: np.ndarray, reach: float) -> np.ndarray:
    """The cells of BOX whose middle is within REACH of the path (K x 2)."""
    import cv2
    i0, j0, i1, j1 = box
    x, y = (np.arange(i0, i1 + 1) + 0.5) * cells.CELL, (np.arange(j0, j1 + 1) + 0.5) * cells.CELL
    if len(path) == 1:
        return np.hypot(x[:, None] - path[0, 0], y[None, :] - path[0, 1]) <= reach
    # the path drawn on the cells says of most how far they are from it, near enough: only those within two cells
    # of REACH are measured against the path itself
    drawn = np.ones((len(x), len(y)), np.uint8)
    on = np.floor(path / cells.CELL).astype(np.int32) - (i0, j0)
    cv2.polylines(drawn, [on[:, ::-1].reshape(-1, 1, 2)], False, 0, 1)
    rough = cv2.distanceTransform(drawn, cv2.DIST_L2, cv2.DIST_MASK_PRECISE) * cells.CELL
    out = rough <= reach - 2 * cells.CELL
    edge = np.argwhere(~out & (rough <= reach + 2 * cells.CELL))
    p = np.column_stack((x[edge[:, 0]], y[edge[:, 1]]))
    a, ab = path[:-1], path[1:] - path[:-1]
    long2 = np.maximum((ab * ab).sum(axis=1), 1e-12)
    for k in range(0, len(p), 2048):  # in chunks: cells by segments is large
        q = p[k:k + 2048]
        s = np.clip(((q[:, None, :] - a[None]) * ab[None]).sum(axis=2) / long2[None], 0.0, 1.0)
        near = np.linalg.norm(q[:, None, :] - (a[None] + s[..., None] * ab[None]), axis=2).min(axis=1) <= reach
        out[edge[k:k + 2048, 0], edge[k:k + 2048, 1]] = near
    return out


def apart(a: cells.Snapshot, b: cells.Snapshot, near_a: np.ndarray, near_b: np.ndarray) -> dict:
    """How far apart two runs' lidar is: the cells each found occupied where the other saw the floor clear with
    nothing occupied within cells.TOL, as a share of the cells either found occupied, each within its own reach."""
    only_a = a.occ & near_a & b.free & ~cells.dilate(b.occ, cells.TOL)
    only_b = b.occ & near_b & a.free & ~cells.dilate(a.occ, cells.TOL)
    occupied = int((a.occ & near_a).sum() + (b.occ & near_b).sum())
    return {"share": float((only_a.sum() + only_b.sum()) / max(occupied, 1)), "occupied": occupied,
            "only_first": only_a, "only_second": only_b}


DEVIATION_MAX_CM = {"mean_cm": 5.0, "p95_cm": 15.0}  # Site Scene Spec, Scene Fidelity: what the boundary deviation may be


def within(found: dict) -> bool:
    """Whether a boundary deviation (deviation's) is within what the spec allows."""
    return found["mean_cm"] is not None and all(found[k] <= most for k, most in DEVIATION_MAX_CM.items())


DEVIATION_CAP_M = 0.5  # a cell with nothing of the other's within this counts as this far off: something missing, not misplaced


def deviation(a: cells.Snapshot, b: cells.Snapshot, near_a: np.ndarray, near_b: np.ndarray) -> dict:
    """How far apart the boundaries two runs' lidar found are, as a distance: from each cell one found occupied
    (within its reach, where the other looked at all) to the nearest cell the other found occupied, both ways;
    the mean and the 95th percentile, in centimetres."""
    import cv2
    far = []
    for one, near, other in ((a, near_a, b), (b, near_b, a)):
        looked = cells.dilate(other.occ | other.free, cells.TOL)
        to_other = cv2.distanceTransform((~other.occ).astype(np.uint8), cv2.DIST_L2, cv2.DIST_MASK_PRECISE) * cells.CELL
        far.append(np.minimum(to_other[one.occ & near & looked], DEVIATION_CAP_M))
    d = np.concatenate(far)
    if not len(d):
        return {"mean_cm": None, "p95_cm": None, "cells": 0}
    return {"mean_cm": round(float(d.mean()) * 100, 2), "p95_cm": round(float(np.percentile(d, 95)) * 100, 1), "cells": int(len(d))}


def halves(run: Run, box: cells.Box) -> dict | None:
    """How far apart a planar lidar's run finds the boundaries in its first half and in its second, where both
    went (deviation): a robot whose pose drifts finds the same wall in two places when it comes back past it,
    though two runs drifting alike agree with each other. None for a run that never came back where it had been,
    or whose lidar is not a planar one."""
    with np.load(run.dir / "scans.npz") as z:
        if "ranges" not in z.files:
            return None
        t, r = np.asarray(z["t"], float), np.asarray(z["ranges"], float)
        lo, step = float(z["angle_min"]), float(z["angle_step"])
    near, far = run._sensor("lidar").get("range") or (0.0, None)
    r = np.where((r >= near) & (r <= (far or cells.FREE_M)), r, 0.0)
    poses = run.poses()
    mid = (t[0] + t[-1]) / 2
    got = []
    for half in (t < mid, t >= mid):
        p = at(poses, t[half])
        got.append((cells.Snapshot.of(run.name, cells.planar(lo, step, r[half], p, run._lidar_mount()), box),
                    near_path(box, p[:, :2], REACH_M)))
    (a, near_a), (b, near_b) = got
    both = near_a & near_b
    found = deviation(a, b, both, both)
    return found if found["cells"] >= HALVES_CELLS else None


def _low_found(src: Source, name: str) -> np.ndarray | None:
    """What one real run found standing lower than the lidar's slice, as the builder would from that run alone
    (x, y of each cell's lower corner, how high): what it met low in most sweeps, less what its slice met within
    cells.TOL. None for a run whose lidar says nothing of it (Run.low)."""
    run = src.run(name)
    low = run.low()
    if low is None:
        return None
    box, standing, _ = occupancy.agreed([(name, run.lidar())], src.body)
    i, j = np.nonzero(standing)
    middles = np.column_stack(((i + box[0] + 0.5) * cells.CELL, (j + box[1] + 0.5) * cells.CELL))
    return occupancy.lower([(name, low)], src.body, middles)


def _low_built(usd: Path) -> np.ndarray:
    """The boxes a scene has for what stands lower than the lidar (the structure's Low mesh): x, y, how high."""
    from pxr import Usd, UsdGeom
    stage, cache = Usd.Stage.Open(str(usd)), UsdGeom.XformCache()
    out = [np.zeros((0, 3))]
    for prim in stage.Traverse():
        if prim.GetName() == "Low" and prim.IsA(UsdGeom.Mesh):
            to_world = np.array(cache.GetLocalToWorldTransform(prim), float)
            pts = (np.array(UsdGeom.Mesh(prim).GetPointsAttr().Get(), float) @ to_world[:3, :3] + to_world[3, :3]).reshape(-1, 8, 3)
            out.append(np.column_stack((pts[:, :, :2].min(axis=1), pts[:, :, 2].max(axis=1))))
    return np.vstack(out)


def low_report(usd: Path, src: Source, replayed: str, other: str,
               area: tuple[float, float, float, float] | None = None) -> dict | None:
    """What stands lower than the lidar looks, in the scene against the real run REPLAYED: the boundary deviation
    between the cells the scene has built low and those the run found low (within REACH_M of its path, as
    deviation's), how far their heights are apart where both have one, and the same deviation between REPLAYED
    and OTHER. The slice at the lidar's height says nothing of these: a scene without a cone the robot goes round
    has the same boundary deviation there. None where the runs' lidar says nothing of what is low."""
    import cv2
    found = {name: _low_found(src, name) for name in (replayed, other)}
    if found[replayed] is None or found[other] is None:
        return None
    built = _low_built(usd)
    paths = {name: src.run(name).poses()[:, 1:3] for name in found}
    lo = np.vstack(list(paths.values())).min(axis=0) - REACH_M - 0.5
    hi = np.vstack(list(paths.values())).max(axis=0) + REACH_M + 0.5
    box = (math.floor(lo[0] / cells.CELL), math.floor(lo[1] / cells.CELL), math.floor(hi[0] / cells.CELL), math.floor(hi[1] / cells.CELL))
    near = near_path(box, paths[replayed], REACH_M) & near_path(box, paths[other], REACH_M)
    if area:
        x = (np.arange(box[0], box[2] + 1)[:, None] + 0.5) * cells.CELL
        y = (np.arange(box[1], box[3] + 1)[None, :] + 0.5) * cells.CELL
        near &= (x >= area[0]) & (x <= area[2]) & (y >= area[1]) & (y <= area[3])

    def laid(boxes: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        occ, top = np.zeros(near.shape, bool), np.zeros(near.shape)
        i = np.floor((boxes[:, 0] + cells.CELL / 2) / cells.CELL).astype(int) - box[0]
        j = np.floor((boxes[:, 1] + cells.CELL / 2) / cells.CELL).astype(int) - box[1]
        ok = (i >= 0) & (i < occ.shape[0]) & (j >= 0) & (j < occ.shape[1])
        occ[i[ok], j[ok]], top[i[ok], j[ok]] = True, boxes[ok, 2]
        return occ & near, top

    def apart(a: np.ndarray, b: np.ndarray) -> dict:
        far = [np.minimum(cv2.distanceTransform((~other_).astype(np.uint8), cv2.DIST_L2, cv2.DIST_MASK_PRECISE) * cells.CELL,
                          DEVIATION_CAP_M)[one] for one, other_ in ((a, b), (b, a))]
        d = np.concatenate(far)
        if not len(d):
            return {"mean_cm": None, "p95_cm": None, "cells": 0}
        return {"mean_cm": round(float(d.mean()) * 100, 2), "p95_cm": round(float(np.percentile(d, 95)) * 100, 1), "cells": int(len(d))}
    (real, real_top), (again, _), (scene, scene_top) = laid(found[replayed]), laid(found[other]), laid(built)
    both = real & scene
    return {"run": replayed, "deviation": apart(scene, real), "baseline": {"runs": [replayed, other], "deviation": apart(real, again)},
            "found_cells": int(real.sum()), "built_cells": int(scene.sum()),
            "height_apart_cm": round(float(np.abs(real_top[both] - scene_top[both]).mean()) * 100, 1) if both.any() else None}


def laid(usd: Path, src: Source, replayed: str, other: str | None, area: tuple[float, float, float, float] | None = None,
         placed: tuple[float, float, float] | None = None) -> dict:
    """The scene USD and the real run REPLAYED on the same cells, and OTHER (a second real run of SRC, or None): each
    one's cells, which are within reach of its way, and how the scene and REPLAYED, and REPLAYED and OTHER, are apart.
    AREA: only the cells within x0, y0, x1, y1 are compared."""
    names = [replayed, *([other] if other else [])]
    real = {name: src.run(name) for name in names}
    rows = {name: run.lidar() for name, run in real.items()}
    paths = {name: run.poses()[:, 1:3] for name, run in real.items()}
    lo = np.vstack(list(paths.values())).min(axis=0) - REACH_M - 0.5
    hi = np.vstack(list(paths.values())).max(axis=0) + REACH_M + 0.5
    box = (math.floor(lo[0] / cells.CELL), math.floor(lo[1] / cells.CELL), math.floor(hi[0] / cells.CELL), math.floor(hi[1] / cells.CELL))
    near = {name: near_path(box, paths[name], REACH_M) for name in real}
    if area:
        x = (np.arange(box[0], box[2] + 1)[:, None] + 0.5) * cells.CELL
        y = (np.arange(box[1], box[3] + 1)[None, :] + 0.5) * cells.CELL
        within = (x >= area[0]) & (x <= area[2]) & (y >= area[1]) & (y <= area[3])
        near = {name: n & within for name, n in near.items()}
    snap = {name: cells.Snapshot.of(name, rows[name], box) for name in real}
    twin = cells.Snapshot.of("scene", scanned(usd, real[replayed], placed), box)
    return {"box": box, "near": near, "snap": snap, "twin": twin, "path": paths[replayed],
            "got": apart(twin, snap[replayed], near[replayed], near[replayed]),
            "yard": apart(snap[replayed], snap[other], near[replayed], near[other]) if other else None}


def report(usd: Path, src: Source, replayed: str, other: str, area: tuple[float, float, float, float] | None = None,
           picture: Path | None = None, placed: tuple[float, float, float] | None = None) -> dict:
    """The scene USD against the real run REPLAYED, measured against how far REPLAYED and OTHER (two real runs of
    SRC) are from each other. AREA: only the cells within x0, y0, x1, y1 are compared. PICTURE: where the three
    stand, drawn as compare's report draws them (grey both, red the real robot only, blue the scene only)."""
    L = laid(usd, src, replayed, other, area, placed)
    snap, near, twin, got, yard = L["snap"], L["near"], L["twin"], L["got"], L["yard"]
    if picture is not None:
        from PIL import Image
        img = np.full((*twin.occ.shape, 3), 255, np.uint8)
        img[twin.occ | snap[replayed].occ] = (215, 215, 225)
        img[twin.occ & snap[replayed].occ] = (150, 150, 150)
        img[got["only_first"]], img[got["only_second"]] = (23, 100, 214), (209, 36, 47)  # compare.html's --extra, --missing
        picture.parent.mkdir(parents=True, exist_ok=True)
        Image.fromarray(np.flipud(img.transpose(1, 0, 2))).resize((img.shape[0] * 2, img.shape[1] * 2), Image.NEAREST).save(picture)
    return {"yardstick": {"runs": [replayed, other], "share": yard["share"], "occupied": yard["occupied"],
                          "deviation": deviation(snap[replayed], snap[other], near[replayed], near[other])},
            "twin": [{"run": replayed, "ratio": got["share"] / max(yard["share"], 1e-9), "share": got["share"],
                      "deviation": deviation(twin, snap[replayed], near[replayed], near[replayed]),
                      "occupied": got["occupied"], "twin_only": int(got["only_first"].sum()), "real_only": int(got["only_second"].sum())}],
            **({"area": list(area)} if area else {})}
