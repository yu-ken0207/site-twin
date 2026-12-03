"""The scene's structure layer (structure.usda): the floor and what stands on it, each with a collider and a label.

For the navigation grade everything standing is one mesh of boxes labelled "structure": walls and furniture are
told apart later, for the full grade. Metres, Z up, the frame of the robot's map (Site Scene Spec, Format Conformance, Collision Completeness).

What was told apart as part of the building is drawn flat: the lidar's cells are a wall smeared a cell or two
either way, a row of posts to look at, so each straight run of them is drawn as one slab, as long as the run and
as thick as its cells make it, as high as its class is. The cells themselves still collide (the lidar and the
robot meet what the map has) and are kept out of the picture.
"""
from __future__ import annotations

import json
from pathlib import Path

import cv2
import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdSemantics, UsdShade, Vt

from .cells import CELL
from .occupancy import Occupancy

HEIGHT_M = 1.0  # what stands is raised at least this high
OVER_LIDAR_M = 0.3  # and this far over the robot's lidar, where that is mounted higher


def raised(lidar_height: float | None) -> float:
    """How high what stands is raised for a robot whose lidar is at LIDAR_HEIGHT: its beams must meet it."""
    return max(HEIGHT_M, (lidar_height or 0.0) + OVER_LIDAR_M)


def raised_in(site: Path) -> float:
    """How high the site's structure was raised (site.json says)."""
    said = site / "site.json"
    return json.loads(said.read_text(encoding="utf-8"))["structure"]["height_m"] if said.exists() else HEIGHT_M

# what a candidate may be judged to be that is no piece: part of the building, which stays in the structure under
# this label (a glass wall is one the lidar finds only by its frame; a fixture is built in, like a bar; a shut door
# is one nobody saw open: which way it swings is not known, so it is no leaf a scene could set open); and how each
# is drawn: how high (estimates, not measured: the robot's cameras do not see a
# wall's top), its colour, and how much of what is behind shows through
DRAWN = {"wall": (2.6, (0.90, 0.90, 0.87), 1.0), "column": (2.6, (0.90, 0.90, 0.87), 1.0),
         "glass_wall": (2.6, (0.75, 0.88, 0.92), 0.25), "shut_door": (2.1, (0.72, 0.60, 0.45), 1.0),
         "fixture": (HEIGHT_M, (0.25, 0.27, 0.30), 1.0)}
SLAB_FEW = 4  # cells: a run of fewer is drawn as the cells it is
SLAB_SMEAR = 2  # cells: a short run or a speck all within this of a long run is the lidar's smear of it, not drawn
WALL_SMEAR = 6  # cells: what stands unjudged this near a part told apart is taken for that part's own, and not drawn
SLAB_SHORT = 12  # cells: a run shorter than this lies as the map's axes run (too few cells to say how it is turned)
FLOOR_MARGIN_M = 1.0
FLOOR_ZONE_M = 0.002  # a part of the floor that is of something else lies this much above it: seen, and nothing to meet
_CUBE = np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0], [0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1]], float)
_TRIS = np.array([[0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7], [0, 1, 5], [0, 5, 4], [1, 2, 6], [1, 6, 5],
                  [2, 3, 7], [2, 7, 6], [3, 0, 4], [3, 4, 7]])


def _label(prim: Usd.Prim, label: str) -> None:
    UsdSemantics.LabelsAPI.Apply(prim, "class").CreateLabelsAttr(Vt.TokenArray([label]))


def _material(stage: Usd.Stage, path: str, rgb: tuple[float, float, float], shows: float = 1.0,
              stuff: dict | None = None, folder: str = "./looks") -> UsdShade.Material:
    """STUFF: what it is made of, when the site says (looks/site.json): a texture repeated every so many metres
    (the mesh's st), darker or lighter by "shade", how rough it is, and "normal": a normal map laid as the texture
    is, for a surface that is not flat to the light (paint rolled on a wall)."""
    mat = UsdShade.Material.Define(stage, path)
    sh = UsdShade.Shader.Define(stage, path + "/Surface")
    sh.CreateIdAttr("UsdPreviewSurface")

    def image(name: str, file: str, space: str) -> UsdShade.Shader:
        st = UsdShade.Shader.Define(stage, path + "/st")
        st.CreateIdAttr("UsdPrimvarReader_float2")
        st.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
        tex = UsdShade.Shader.Define(stage, f"{path}/{name}")
        tex.CreateIdAttr("UsdUVTexture")
        tex.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(f"{folder}/{file}")
        tex.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set(space)
        tex.CreateInput("wrapS", Sdf.ValueTypeNames.Token).Set("repeat")
        tex.CreateInput("wrapT", Sdf.ValueTypeNames.Token).Set("repeat")
        tex.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(st.CreateOutput("result", Sdf.ValueTypeNames.Float2))
        return tex

    if stuff and stuff.get("texture"):
        tex = image("Colour", stuff["texture"], "sRGB")
        tex.CreateInput("scale", Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(*stuff.get("shade", (1.0, 1.0, 1.0)), 1.0))
        sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(tex.CreateOutput("rgb", Sdf.ValueTypeNames.Float3))
    else:
        sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*(stuff or {}).get("rgb", rgb)))
    if stuff and stuff.get("normal"):
        tex = image("Normal", stuff["normal"], "raw")
        tex.CreateInput("scale", Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(2.0, 2.0, 2.0, 1.0))
        tex.CreateInput("bias", Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(-1.0, -1.0, -1.0, 0.0))
        sh.CreateInput("normal", Sdf.ValueTypeNames.Normal3f).ConnectToSource(tex.CreateOutput("rgb", Sdf.ValueTypeNames.Float3))
    shows = float((stuff or {}).get("opacity", shows))
    sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float((stuff or {}).get("roughness", 0.8 if shows == 1.0 else 0.1)))
    sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(float((stuff or {}).get("metallic", 0.0)))
    if shows < 1.0:
        sh.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(shows)
    mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
    return mat


def _runs(m: np.ndarray) -> np.ndarray:
    """For each set cell, how many set cells its run along the row is."""
    out = np.zeros(m.shape, int)
    for r, row in enumerate(m):
        edges = np.flatnonzero(np.diff(np.concatenate(([0], row, [0]))))
        for a, b in zip(edges[::2], edges[1::2]):
            out[r, a:b] = b - a
    return out


def slabs(cells: np.ndarray) -> tuple[list[np.ndarray], np.ndarray]:
    """Cells (i, k) drawn flat: the corners (4 x 2, in cells) of a slab for each straight run of them, and the
    cells left to be drawn as they are (specks apart from any run). A cell is of the run along the axis it has
    more neighbours along; a run lies as a line through its cells does, as long as they reach and as thick as they
    are on average; a short one lies along its axis, and is left out where it only thickens a long one."""
    lo = cells.min(0) - 2
    m = np.zeros(tuple((cells.max(0) - lo + 3)[::-1]), np.uint8)
    m[cells[:, 1] - lo[1], cells[:, 0] - lo[0]] = 1
    closed = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    along_x, along_y = _runs(closed), _runs(closed.T).T
    runs = []  # each straight run: its cells, the axis it runs along, whether it is long enough to say how it lies
    for axis, part in enumerate(((m > 0) & (along_x >= along_y), (m > 0) & (along_x < along_y))):
        n, lab = cv2.connectedComponents(part.astype(np.uint8), connectivity=8)
        for c in range(1, n):
            ks, is_ = np.nonzero(lab == c)
            runs.append((np.column_stack((is_, ks)), axis, np.ptp((is_, ks)[axis]) + 1 >= SLAB_SHORT))
    long = np.zeros_like(m)
    for cells_, _, is_long in runs:
        if is_long:
            long[cells_[:, 1], cells_[:, 0]] = 1
    smear = cv2.dilate(long, np.ones((2 * SLAB_SMEAR + 1, 2 * SLAB_SMEAR + 1), np.uint8))
    out, specks = [], []
    for cells_, axis, is_long in runs:
        if not is_long and smear[cells_[:, 1], cells_[:, 0]].all():
            continue  # the lidar's smear of the long run it lies along: not drawn
        if len(cells_) < SLAB_FEW:
            specks.append(cells_)
            continue
        pts = cells_ + 0.5
        u, at = np.eye(2)[axis], pts.mean(0)
        if is_long:
            along = np.unique(pts[:, axis])  # its middle at each step along it, so that a thicker stretch does not turn it
            mids = np.column_stack((along, [np.median(pts[pts[:, axis] == a, 1 - axis]) for a in along]))[:, ::1 if axis == 0 else -1]
            vx, vy, px, py = cv2.fitLine(mids.astype(np.float32), cv2.DIST_L1, 0, 0.01, 0.01).ravel()
            u, at = np.array([vx, vy], float), np.array([px, py], float)
        t = (pts - at) @ u
        reach = np.ptp(t) + 1
        mid, thick, v = at + u * (t.max() + t.min()) / 2, max(1.0, len(pts) / reach), np.array([-u[1], u[0]])
        out.append(np.array([mid + a * u * reach / 2 + b * v * thick / 2 for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1))]) + lo)
    return out, (np.vstack(specks) + lo if specks else np.zeros((0, 2), int))


def _mesh(stage: Usd.Stage, path: str, verts: np.ndarray, faces: np.ndarray, label: str,
          mat: UsdShade.Material, collides: bool = True) -> UsdGeom.Mesh:
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(verts.astype(np.float32)))
    mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(faces), 3, np.int32)))
    mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(faces.astype(np.int32).ravel()))
    mesh.CreateSubdivisionSchemeAttr("none")
    mesh.CreateExtentAttr(Vt.Vec3fArray.FromNumpy(np.array([verts.min(0), verts.max(0)], np.float32)))
    if collides:
        UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
        UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr("none")
    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mat)
    _label(mesh.GetPrim(), label)
    return mesh


PROUD_M = 0.004  # what is fixed to a slab stands this far out of it, to be seen and not to flicker in its face


def _lie(foot: np.ndarray) -> tuple[np.ndarray, np.ndarray, float, float]:
    """A slab's footprint (four corners): its middle, the way it runs, and half its length and half its width."""
    c = foot.mean(axis=0)
    edges = [(foot[(k + 1) % 4] - foot[k]) for k in range(4)]
    long = max(edges, key=lambda e: float(np.hypot(*e)))
    d = long / np.hypot(*long)
    n = np.array([-d[1], d[0]])
    return c, d, float(np.abs((foot - c) @ d).max()), float(np.abs((foot - c) @ n).max())


def _bar(c: np.ndarray, d: np.ndarray, half_long: float, half_wide: float, z0: float, z1: float) -> np.ndarray:
    """A box lying along D about C: its eight corners, the lower four first (as _TRIS takes them)."""
    n = np.array([-d[1], d[0]])
    foot = [c - d * half_long - n * half_wide, c + d * half_long - n * half_wide, c + d * half_long + n * half_wide, c - d * half_long + n * half_wide]
    return np.array([(x, y, z) for z in (z0, z1) for x, y in foot])


_SIDES = ((0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7), (4, 5, 6, 7), (3, 2, 1, 0))  # a box's faces, each seen from outside
_QUADS = np.array([[4 * k, 4 * k + 1, 4 * k + 2] for k in range(6)] + [[4 * k, 4 * k + 2, 4 * k + 3] for k in range(6)])


def _faced(box: np.ndarray, metres: float) -> tuple[np.ndarray, np.ndarray]:
    """A box (eight corners, the lower four first) as six faces with corners of their own (_QUADS takes them), and
    where a texture repeated every METRES lies on each: along a side and up it, and as the floor's on its top
    and under it. Corners shared between faces would smear it along the box's ends."""
    verts = box[np.array(_SIDES).ravel()]
    st = []
    for k, side in enumerate(_SIDES):
        q = box[list(side)]
        if k < 4:
            along = q[1, :2] - q[0, :2]
            st += [(float((v[:2] - q[0, :2]) @ along) / max(float(np.hypot(*along)), 1e-9) / metres, v[2] / metres) for v in q]
        else:
            st += [(v[0] / metres, v[1] / metres) for v in q]
    return verts, np.array(st)


def _fittings(said: dict, feet: list) -> dict[str, list[np.ndarray]]:
    """The boxes fixed to the slabs FEET (footprint, height) as the site says of their class (looks/site.json):
    "skirting" {high}, "frame" {rail, post, every}, "band" {from, to}."""
    out = {k: [] for k in ("skirting", "frame", "band") if k in said}
    for foot, top in feet:
        c, d, half, wide = _lie(np.asarray(foot, float))
        if "skirting" in said:
            out["skirting"].append(_bar(c, d, half + PROUD_M, wide + PROUD_M, 0.0, float(said["skirting"]["high"])))
        if "frame" in said:
            rail, post = float(said["frame"]["rail"]), float(said["frame"]["post"])
            out["frame"] += [_bar(c, d, half + PROUD_M, wide + PROUD_M, 0.0, rail), _bar(c, d, half + PROUD_M, wide + PROUD_M, top - rail, top)]
            n = max(1, int(round(2 * half / float(said["frame"]["every"]))))  # a post at each end and every so far between
            for k in range(n + 1):
                at = c + d * (-half + post / 2 + (2 * half - post) * k / n)
                out["frame"].append(_bar(at, d, post / 2, wide + PROUD_M, rail, top - rail))
        if "band" in said:
            out["band"].append(_bar(c, d, half, wide + PROUD_M / 2, float(said["band"]["from"]), float(said["band"]["to"])))
    return out


def write(occ: Occupancy, path: Path, apart: dict[str, np.ndarray] | None = None, height: float = HEIGHT_M) -> dict:
    """Writes the layer; returns what it holds (for the manifest). apart: boxes told apart from the rest, label by
    label (which of occ's boxes), each label a mesh of its own beside Standing. What the site's floor is made of
    is read from looks/site.json beside the layer, where there is one."""
    said = path.parent / "looks" / "site.json"
    stuff = json.loads(said.read_text(encoding="utf-8")) if said.exists() else {}
    stage = Usd.Stage.CreateNew(str(path))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    root = UsdGeom.Xform.Define(stage, "/Site")
    stage.SetDefaultPrim(root.GetPrim())
    UsdGeom.Xform.Define(stage, "/Site/Structure")
    UsdGeom.Scope.Define(stage, "/Site/Looks")
    scale = np.column_stack((occ.sides, occ.sides, np.full(len(occ.sides), height)))
    at = np.column_stack((occ.corners, np.zeros(len(occ.corners))))
    verts = (_CUBE[None] * scale[:, None] + at[:, None]).reshape(-1, 3)
    rest = np.ones(len(at), bool)
    for label, which in sorted((apart or {}).items()):
        rest &= ~which
        name = "".join(w.capitalize() for w in label.split("_"))
        high, rgb, shows = DRAWN[label]
        said = stuff.get(label) or {}
        mat = _material(stage, f"/Site/Looks/{name}", rgb, shows, said)
        met = _mesh(stage, f"/Site/Structure/{name}", verts.reshape(-1, 8, 3)[which].reshape(-1, 3),
                    (_TRIS[None] + 8 * np.arange(int(which.sum()))[:, None, None]).reshape(-1, 3), label, mat)
        UsdGeom.Imageable(met.GetPrim()).CreatePurposeAttr(UsdGeom.Tokens.guide)  # what collides; the slabs are seen
        flat, _ = slabs(np.unique(np.floor(occ.middles[which] / CELL).astype(int), axis=0))
        feet = [(c * CELL, high) for c in flat]  # a speck is no wall: it collides, and is not drawn
        seen, laid = zip(*(_faced(np.array([(x, y, z) for z in (0.0, top) for x, y in foot]), float(said.get("metres", 1.0)))
                           for foot, top in feet)) if feet else ((), ())
        drawn = _mesh(stage, f"/Site/Structure/{name}Seen", np.vstack(seen) if seen else np.zeros((0, 3)),
                      (_QUADS[None] + 24 * np.arange(len(feet))[:, None, None]).reshape(-1, 3), label, mat, collides=False)
        if feet and (said.get("texture") or said.get("normal")):  # laid on each face at the room's own size
            UsdGeom.PrimvarsAPI(drawn.GetPrim()).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex).Set(
                Vt.Vec2fArray.FromNumpy(np.vstack(laid).astype(np.float32)))
        # what is fixed to a slab and seen with it: a skirting along a wall's foot; a glass wall's frame (rails at
        # its foot and its head, posts at its ends and between) and the frosted band across it
        for extra, bars in _fittings(said, feet).items():
            if bars:
                _mesh(stage, f"/Site/Structure/{name}{extra.capitalize()}", np.vstack(bars),
                      (_TRIS[None] + 8 * np.arange(len(bars))[:, None, None]).reshape(-1, 3), label,
                      _material(stage, f"/Site/Looks/{name}{extra.capitalize()}", (0.1, 0.1, 0.1), stuff=said[extra]), collides=False)
    cells = np.floor(occ.middles / CELL).astype(int)
    behind = np.zeros(len(at), bool)  # what stands unjudged right by a part told apart is the lidar's smear of it, or
    if (~rest).any():                 # its far face: it collides as the rest does, and is not drawn beside the slab
        lo = cells.min(0) - WALL_SMEAR
        told = np.zeros(tuple(cells.max(0) - lo + WALL_SMEAR + 1), np.uint8)
        told[tuple((cells[~rest] - lo).T)] = 1
        near = cv2.dilate(told, np.ones((2 * WALL_SMEAR + 1, 2 * WALL_SMEAR + 1), np.uint8))
        behind = rest & (near[tuple((cells - lo).T)] > 0)
    mat = _material(stage, "/Site/Looks/Standing", (0.72, 0.72, 0.70))
    for name, which in (("Standing", rest & ~behind), ("StandingByAWall", behind)):
        if name == "Standing" or which.any():
            met = _mesh(stage, f"/Site/Structure/{name}", verts.reshape(-1, 8, 3)[which].reshape(-1, 3),
                        (_TRIS[None] + 8 * np.arange(int(which.sum()))[:, None, None]).reshape(-1, 3), "structure", mat)
            if name != "Standing":
                UsdGeom.Imageable(met.GetPrim()).CreatePurposeAttr(UsdGeom.Tokens.guide)
    if len(occ.low):  # what the lidar looks over: a cell each, as high as it was found to stand
        size = np.column_stack((np.full((len(occ.low), 2), CELL), occ.low[:, 2]))
        under = np.column_stack((occ.low[:, :2], np.zeros(len(occ.low))))
        _mesh(stage, "/Site/Structure/Low", (_CUBE[None] * size[:, None] + under[:, None]).reshape(-1, 3),
              (_TRIS[None] + 8 * np.arange(len(occ.low))[:, None, None]).reshape(-1, 3), "structure", mat)
    lo, hi = occ.corners.min(0) - FLOOR_MARGIN_M, (occ.corners + occ.sides[:, None]).max(0) + FLOOR_MARGIN_M
    floor = np.array([[lo[0], lo[1], 0], [hi[0], lo[1], 0], [hi[0], hi[1], 0], [lo[0], hi[1], 0]], float)
    laid = _mesh(stage, "/Site/Structure/Floor", floor, np.array([[0, 1, 2], [0, 2, 3]]), "floor",
                 _material(stage, "/Site/Looks/Floor", (0.72, 0.66, 0.58), stuff=stuff.get("floor")))
    if stuff.get("floor"):  # its texture laid at the room's own size, from the frame's origin
        UsdGeom.PrimvarsAPI(laid.GetPrim()).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex).Set(
            Vt.Vec2fArray.FromNumpy((floor[:, :2] / float(stuff["floor"].get("metres", 1.0))).astype(np.float32)))
    for k, zone in enumerate(stuff.get("floors") or []):  # where the floor is of something else: laid over it there
        zx0, zy0, zx1, zy1 = (float(v) for v in zone["within"])
        patch = np.array([[zx0, zy0, FLOOR_ZONE_M], [zx1, zy0, FLOOR_ZONE_M], [zx1, zy1, FLOOR_ZONE_M], [zx0, zy1, FLOOR_ZONE_M]])
        over = _mesh(stage, f"/Site/Structure/Floor{k + 1}", patch, np.array([[0, 1, 2], [0, 2, 3]]), "floor",
                     _material(stage, f"/Site/Looks/Floor{k + 1}", (0.7, 0.7, 0.7), stuff=zone), collides=False)
        UsdGeom.PrimvarsAPI(over.GetPrim()).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex).Set(
            Vt.Vec2fArray.FromNumpy((patch[:, :2] / float(zone.get("metres", 1.0))).astype(np.float32)))
    stage.GetRootLayer().Save()
    return {"boxes": int(len(at)), "posts": int((occ.sides < 0.05).sum()), "height_m": height, "low": int(len(occ.low)),
            "bounds": [float(lo[0]), float(lo[1]), float(hi[0]), float(hi[1])]}
