"""A piece as an asset of its own (Site Scene Spec, Object Separability, Asset Conformance): one rigid body with a collision box as measured, a
plain look, a label and a mass, laid out as NVIDIA's Robotics-Prop profile asks so that simready-validate passes it.

The asset stands at its own origin, the middle of its footprint on the floor; the scene places it. Its look is the
collision box itself in one colour until an appearance mesh is made for it (nothing unseen
is left in a scene).
"""
from __future__ import annotations

import json
import shutil
import time
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdSemantics, UsdShade, Vt

from . import structure

# our classes: the Wikidata item each stands for (looked up on wikidata.org, 2026-11-20), what a cubic metre of its
# box weighs (furniture is mostly air), what it is mostly made of (the material label, until a photo says
# otherwise) and how it grips the floor. The weight and the grip are estimates by class, not measured.
CLASSES = {
    "chair": ("Q15026", 25.0, "fabric", 0.3),  # an office chair stands on casters
    "desk": ("Q1064858", 60.0, "wood", 0.5),
    "table": ("Q14748", 60.0, "wood", 0.5),
    "cabinet": ("Q2741056", 120.0, "metal", 0.5),  # "cabinetry": a box with doors or drawers for storage
    "shelf": ("Q2637814", 80.0, "metal", 0.5),
    "stool": ("Q376339", 40.0, "metal", 0.5),  # "bar stool": a metal one weighs about 5 kg
    "door": ("Q36794", 400.0, "wood", 0.5),  # a leaf: of wood about 30 kg; the judgment says when it is of glass
    "unknown": ("Q488383", 50.0, "unknown", 0.5),  # "object"
}
# how a piece is drawn until a photo gives it a look, by class: its colour, the colour of what it stands on (a
# table's legs) when that is another, and whether it is of bare metal (it shines; painted metal does not). Estimates
# by class, as the office's are (wooden tops on white legs, stools of bare metal). Glass is drawn as glass whatever
# its class: most of what is behind it shows through
LOOKS = {"chair": ((0.15, 0.15, 0.16), None, False), "desk": ((0.70, 0.56, 0.40), (0.92, 0.92, 0.92), False),
         "table": ((0.70, 0.56, 0.40), (0.92, 0.92, 0.92), False), "cabinet": ((0.88, 0.88, 0.86), None, False),
         "shelf": ((0.80, 0.80, 0.80), None, False), "stool": ((0.72, 0.74, 0.76), None, True),
         "door": ((0.72, 0.60, 0.45), None, False), "unknown": ((0.6, 0.6, 0.6), None, False)}
GLASS = ((0.75, 0.88, 0.92), 0.25)  # its colour, and how much of it is seen
AUTHOR, LICENSE = "site-twin", "proprietary"
THUMB = 256
_CUBE = np.array([[-1, -1, 0], [1, -1, 0], [1, 1, 0], [-1, 1, 0], [-1, -1, 1], [1, -1, 1], [1, 1, 1], [-1, 1, 1]], float)
_QUADS = np.array([[0, 3, 2, 1], [4, 5, 6, 7], [0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]])  # outward


def thumbnail(path: Path, length: float, width: float, height: float, rgb: tuple[float, float, float]) -> None:
    """The asset's picture (where the profile looks for it): its box seen from above one corner, in its colour."""
    def at(x, y, z):  # an isometric view
        return (x - y) * 0.866, -(x + y) * 0.5 - z
    c = [at(sx * length / 2, sy * width / 2, z) for z in (0, height) for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
    xs, ys = [p[0] for p in c], [p[1] for p in c]
    k = (THUMB - 40) / max(max(xs) - min(xs), max(ys) - min(ys))

    def px(p):
        return (THUMB / 2 + (p[0] - (min(xs) + max(xs)) / 2) * k, THUMB / 2 + (p[1] - (min(ys) + max(ys)) / 2) * k)
    im = Image.new("RGB", (THUMB, THUMB), (245, 245, 245))
    d = ImageDraw.Draw(im)
    for face, shade in (((4, 5, 6, 7), 1.0), ((0, 1, 5, 4), 0.8), ((3, 0, 4, 7), 0.6)):  # top and the two sides seen
        d.polygon([px(c[i]) for i in face], fill=tuple(int(255 * v * shade) for v in rgb), outline=(40, 40, 40))
    path.parent.mkdir(parents=True, exist_ok=True)
    im.save(path)


# an office chair, as a class: none of this is measured on the chair itself, only where its seat is and how high
CHAIR = {"base_m": 0.36, "base_high_m": 0.06, "column_m": 0.06, "seat_m": 0.48, "seat_thick_m": 0.07,
         "back_thick_m": 0.05, "back_high_m": 0.50, "kg": 14.0}


def chair_parts(seat_under_m: float, back: bool = True, c: dict = None) -> tuple[list[tuple[float, float, float, float, float, float]], float]:
    """An office chair's boxes round the middle of its seat, facing -x (its back at +x), and how high it stands:
    a low base, the column, the seat (its underside as high as measured) and, unless left out, the back. In
    parts, so that the seat goes under a table top and only the base and the column stand beneath."""
    c = c or CHAIR
    b, k, s = c["base_m"] / 2, c["column_m"] / 2, c["seat_m"] / 2
    top = seat_under_m + c["seat_thick_m"]
    parts = [(-b, -b, b, b, 0.0, c["base_high_m"]), (-k, -k, k, k, c["base_high_m"], seat_under_m),
             (-s, -s, s, s, seat_under_m, top)]
    if back:
        parts.append((s - c["back_thick_m"], -s, s, s, top, top + c["back_high_m"]))
    return parts, round(top + (c["back_high_m"] if back else 0.0), 2)


# a door's leaf, as a class: how thick and how high it is made, and how far from its hinge's pin its edge is
DOOR = {"thick_m": 0.04, "high_m": 2.1, "clear_m": 0.02}


def door_at(hinge: list[float], width_m: float, yaw: float, clear_m: float = DOOR["clear_m"]) -> list[float]:
    """Where a leaf's middle is (x, y, yaw) with it turned to YAW about its hinge: the way from hinge to latch."""
    reach = clear_m + width_m / 2
    return [round(hinge[0] + reach * np.cos(yaw), 3), round(hinge[1] + reach * np.sin(yaw), 3), round(float(yaw), 4)]


def mass(kind: str, length: float, width: float, height: float) -> float:
    return round(CLASSES[kind][1] * length * width * height, 2)


def write(root: Path, name: str, kind: str, length: float, width: float, height: float,
          rgb: tuple[float, float, float] | None = None, source: str = "",
          parts: list[tuple] | None = None, kg: float | None = None,
          look: Path | None = None, made_of: str | None = None, held: bool = False,
          drawn: list[tuple] | None = None, stuff: dict | None = None, textures: Path | None = None) -> Path:
    """Writes ROOT/NAME/usd/NAME.usda: a KIND of this size (metres). Returns the file. PARTS: the boxes it is made
    of (x0, y0, x1, y1, z0, z1 round its origin), when it is not one box: a table's top and its legs. A part with two
    numbers more (dx, dy) leans: its top stands that far from over its foot (a stool's leg). KG: its mass,
    when the box's volume says nothing of it. LOOK: what it looks like, made from a photo (LOOK.npz and LOOK.png, as
    tools/look_from_glb.py writes them): the piece is then drawn as that, and its boxes only collide. MADE_OF: its
    material, when it is not its class's usual one. DRAWN: boxes, as PARTS has them, that are seen in place of
    those: PARTS then only collide (a table's legs: every cell the lidar found beneath it collides, and a leg is
    drawn for each cluster of them). RGB: its colour, when it is not its class's. HELD: it stays where the scene puts it whatever pushes it (a
    door's leaf on its hinges): a body the physics moves only as it is told. STUFF: what the site says this class is
    made of (looks/site.json "kinds"): "top" for the piece itself, "legs" for what it stands on, "glass" where it is
    of glass, each a colour or a texture (in TEXTURES) repeated every so many metres, how rough, how see-through."""
    stuff = stuff or {}
    qcode, _, usual, grip = CLASSES[kind]
    made_of = made_of or usual
    rgb = rgb or (GLASS[0] if made_of == "glass" else LOOKS[kind][0])
    kg = mass(kind, length, width, height) if kg is None else kg
    path = root / name / "usd" / f"{name}.usda"
    path.parent.mkdir(parents=True, exist_ok=True)
    stage = Usd.Stage.CreateNew(str(path))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    identity = {"asset_name": name, "asset_type": "prop", "source_file": source or "site-twin",
                "usd_date_generated": time.strftime("%Y-%m-%d")}
    stage.GetRootLayer().customLayerData = {**identity, "SimReady_Metadata": {
        **identity, "author": AUTHOR, "asset_license": LICENSE, "category": "furniture", "qcode": qcode,
        "rigid_body_count": 1, "asset_extents": Gf.Vec3f(length, width, height), "mass": float(kg)}}
    piece = UsdGeom.Xform.Define(stage, f"/{name}")
    stage.SetDefaultPrim(piece.GetPrim())
    body_api = UsdPhysics.RigidBodyAPI.Apply(piece.GetPrim())
    if held:
        body_api.CreateKinematicEnabledAttr(True)
    UsdPhysics.MassAPI.Apply(piece.GetPrim()).CreateMassAttr(kg)
    labels = UsdSemantics.LabelsAPI.Apply(piece.GetPrim(), "class")
    labels.CreateLabelsAttr(Vt.TokenArray([kind]))
    UsdSemantics.LabelsAPI.Apply(piece.GetPrim(), "wikidata_qcode").CreateLabelsAttr(Vt.TokenArray([qcode]))

    tile = float((stuff.get("glass" if made_of == "glass" else "top") or {}).get("metres", 1.0))

    def box(at: str, part: tuple, collides: bool) -> UsdGeom.Mesh:
        x0, y0, x1, y1, z0, z1, *lean = part
        verts = _CUBE * ((x1 - x0) / 2, (y1 - y0) / 2, z1 - z0) + ((x0 + x1) / 2, (y0 + y1) / 2, z0)
        if lean:
            verts[:, :2] += _CUBE[:, 2:] * lean
        normals = np.cross(verts[_QUADS[:, 1]] - verts[_QUADS[:, 0]], verts[_QUADS[:, 3]] - verts[_QUADS[:, 0]])
        normals /= np.linalg.norm(normals, axis=1, keepdims=True)
        body = UsdGeom.Mesh.Define(stage, at)
        body.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(verts.astype(np.float32)))
        body.CreateFaceVertexCountsAttr(Vt.IntArray([4] * 6))
        body.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(_QUADS.astype(np.int32).ravel()))
        body.CreateSubdivisionSchemeAttr("none")
        body.CreateExtentAttr(Vt.Vec3fArray.FromNumpy(np.array([verts.min(0), verts.max(0)], np.float32)))
        body.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(np.repeat(normals, 4, axis=0).astype(np.float32)))
        body.SetNormalsInterpolation(UsdGeom.Tokens.faceVarying)
        # a texture lies on each face at the room's own size: along the two ways the face runs (the longer first)
        st = []
        for quad, n in zip(_QUADS, normals):
            u, v = sorted((k for k in range(3) if k != int(np.abs(n).argmax())), key=lambda k: -np.ptp(verts[quad][:, k]))
            st += (verts[quad][:, [u, v]] / tile).tolist()
        UsdGeom.PrimvarsAPI(body.GetPrim()).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.faceVarying).Set(
            Vt.Vec2fArray.FromNumpy(np.array(st, np.float32)))
        if collides:
            UsdPhysics.CollisionAPI.Apply(body.GetPrim())
            UsdPhysics.MeshCollisionAPI.Apply(body.GetPrim()).CreateApproximationAttr("convexHull")
        return body

    bodies = [box(f"/{name}/body" + (f"_{i}" if i else ""), part, True)
              for i, part in enumerate(parts or [(-length / 2, -width / 2, length / 2, width / 2, 0.0, height)])]
    def same(part: tuple) -> tuple:  # to a tenth of a millimetre: the same box reckoned two ways is one box
        return tuple(round(float(v), 4) for v in part)

    whole, shown = [same(p) for p in parts or []], [same(p) for p in drawn or []]
    seen = [box(f"/{name}/seen" + (f"_{i}" if i else ""), part, False)  # a part drawn as it collides is the one mesh
            for i, part in enumerate(p for p in drawn or [] if same(p) not in whole)]

    UsdGeom.Scope.Define(stage, f"/{name}/Looks")
    shows = GLASS[1] if made_of == "glass" else 1.0
    metal, rough = (1.0, 0.4) if LOOKS[kind][2] else (0.0, 0.1 if made_of == "glass" else 0.8)
    mats = []
    for which, colour in (("plain", rgb), ("legs", LOOKS[kind][1])):
        if colour is None:
            continue
        said = stuff.get("legs" if which == "legs" else "glass" if made_of == "glass" else "top") or {}
        if said.get("texture"):
            (path.parent / "textures").mkdir(exist_ok=True)
            shutil.copyfile(textures / said["texture"], path.parent / "textures" / said["texture"])
        mat = structure._material(stage, f"/{name}/Looks/{which}", colour, shows, {"roughness": rough, "metallic": metal, **said}, "./textures")
        friction = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
        friction.CreateStaticFrictionAttr(grip)
        friction.CreateDynamicFrictionAttr(grip)
        UsdSemantics.LabelsAPI.Apply(mat.GetPrim(), "material").CreateLabelsAttr(Vt.TokenArray([made_of]))
        mats.append(mat)
    for body in bodies + seen:  # what stands on the floor beneath the rest is its legs
        on_floor = float(np.array(body.GetPointsAttr().Get())[:, 2].min()) == 0.0
        UsdShade.MaterialBindingAPI.Apply(body.GetPrim()).Bind(mats[-1] if on_floor and len(bodies) > 1 else mats[0])
    for body, part in zip(bodies, whole or [None]):  # the boxes collide and are not drawn: the look is what is seen
        if look is not None or (drawn and part not in shown):
            UsdGeom.Imageable(body.GetPrim()).CreatePurposeAttr(UsdGeom.Tokens.guide)
    if look is not None:
        seen = np.load(look.with_suffix(".npz"))
        # a look told into parts (tools/look_parts.py) has a material for each, in LOOK.json; one that is not has
        # the one picture of its photo
        of_parts = json.loads(look.with_suffix(".json").read_text(encoding="utf-8")) if "part" in seen.files else None
        (path.parent / "textures").mkdir(exist_ok=True)
        if of_parts:
            for texture in {m["texture"] for m in of_parts.values() if m["texture"]}:
                shutil.copyfile(look.parent / texture, path.parent / "textures" / texture)
        else:
            shutil.copyfile(look.with_suffix(".png"), path.parent / "textures" / f"{name}.png")
        (path.parent / "geometry").mkdir(exist_ok=True)  # its many points in a file of their own, a folder down:
        geo = Usd.Stage.CreateNew(str(path.parent / "geometry" / f"{name}_look.usdc"))  # usd/ holds the asset alone
        UsdGeom.SetStageUpAxis(geo, UsdGeom.Tokens.z)
        UsdGeom.SetStageMetersPerUnit(geo, 1.0)
        m = UsdGeom.Mesh.Define(geo, "/look")
        geo.SetDefaultPrim(m.GetPrim())
        m.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(seen["points"]))
        m.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(seen["faces"]), 3, np.int32)))
        m.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(seen["faces"].astype(np.int32).ravel()))
        m.CreateSubdivisionSchemeAttr("none")
        m.CreateExtentAttr(Vt.Vec3fArray.FromNumpy(np.array([seen["points"].min(0), seen["points"].max(0)], np.float32)))
        tri = seen["points"][seen["faces"]]
        face = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        normal = np.zeros_like(seen["points"])
        for corner in range(3):  # each point's normal: its faces', by their area
            np.add.at(normal, seen["faces"][:, corner], face)
        normal /= np.maximum(np.linalg.norm(normal, axis=1, keepdims=True), 1e-12)
        m.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(normal.astype(np.float32)))
        m.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
        UsdGeom.PrimvarsAPI(m.GetPrim()).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray,
                                                       UsdGeom.Tokens.faceVarying).Set(Vt.Vec2fArray.FromNumpy(seen["uvs"]))
        for k, part in enumerate(seen["parts"].tolist() if of_parts else []):  # each part's faces, to bind its material to
            UsdGeom.Subset.CreateGeomSubset(m, part, UsdGeom.Tokens.face, Vt.IntArray.FromNumpy(
                np.flatnonzero(seen["part"] == k).astype(np.int32)), UsdShade.Tokens.materialBind)
        geo.GetRootLayer().Save()
        drawn = stage.DefinePrim(f"/{name}/look")
        drawn.GetReferences().AddReference(f"./geometry/{name}_look.usdc")

        def skin(which: str, texture: str | None, rgb=(1.0, 1.0, 1.0), shade=(1.0, 1.0, 1.0), rough: float = 0.7,
                 metal: float = 0.0, stuff: str = made_of) -> UsdShade.Material:
            """A material of the look: a texture (repeated: its UVs are laid at the room's own size) or a colour."""
            mat = UsdShade.Material.Define(stage, f"/{name}/Looks/{which}")
            surface = UsdShade.Shader.Define(stage, f"/{name}/Looks/{which}/surface")
            surface.CreateIdAttr("UsdPreviewSurface")
            surface.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(rough))
            surface.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(float(metal))
            if texture:
                st = UsdShade.Shader.Define(stage, f"/{name}/Looks/{which}/st")
                st.CreateIdAttr("UsdPrimvarReader_float2")
                st.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
                tex = UsdShade.Shader.Define(stage, f"/{name}/Looks/{which}/colour")
                tex.CreateIdAttr("UsdUVTexture")
                tex.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(f"./textures/{texture}")
                tex.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("sRGB")
                tex.CreateInput("wrapS", Sdf.ValueTypeNames.Token).Set("repeat")
                tex.CreateInput("wrapT", Sdf.ValueTypeNames.Token).Set("repeat")
                tex.CreateInput("scale", Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(*shade, 1.0))
                tex.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(st.CreateOutput("result", Sdf.ValueTypeNames.Float2))
                surface.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(
                    tex.CreateOutput("rgb", Sdf.ValueTypeNames.Float3))
            else:
                surface.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
            mat.CreateSurfaceOutput().ConnectToSource(surface.ConnectableAPI(), "surface")
            UsdSemantics.LabelsAPI.Apply(mat.GetPrim(), "material").CreateLabelsAttr(Vt.TokenArray([stuff]))
            return mat
        if of_parts:
            for part, m in of_parts.items():
                mat = skin(part, m["texture"], m["rgb"] or (1.0, 1.0, 1.0), m["shade"], m["roughness"], m["metallic"], m.get("made_of", made_of))
                UsdShade.MaterialBindingAPI.Apply(stage.OverridePrim(f"/{name}/look/{part}")).Bind(mat)
        else:
            UsdShade.MaterialBindingAPI.Apply(drawn).Bind(skin("photo", f"{name}.png"))
    stage.GetRootLayer().Save()
    thumbnail(path.parent / ".thumbs" / f"{THUMB}x{THUMB}" / f"{path.name}.png", length, width, height, rgb)
    return path
