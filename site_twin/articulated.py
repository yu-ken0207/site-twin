"""A piece that moves in itself: a look cut into bodies with joints between them (an office chair on its casters,
its seat turning, its back tilting), written as one USD asset.

The look says it all (LOOK_DIR/NAME.npz with NAME.json: its parts and their materials, tools/look_parts.py; and
NAME_bodies.npz with NAME_bodies.json: which body each face is of, what each body weighs and collides as, and the
joints, tools/chair_bodies.py). A body's frame is the asset's own, moved to the body's middle where the look says so (a
caster, a wheel): how far it has gone is then told of the body, not of a point it swings about.
"""
from __future__ import annotations

import json
import math
import shutil
import time
from pathlib import Path

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdSemantics, UsdShade, Vt

from . import piece

_CUBE = np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0], [0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1]], float)
_QUADS = np.array([[0, 3, 2, 1], [4, 5, 6, 7], [0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]])
GRIP = {"ball": 0.9, "box": 0.5}  # a wheel grips the floor (it rolls, it does not slide); the rest slides as plastic does


def _quat_x_to(axis) -> Gf.Quatf:
    """The turn that takes the x axis to AXIS: a joint's own axis is its frame's x."""
    a = np.asarray(axis, float) / np.linalg.norm(axis)
    c = float(a[0])
    if c > 1 - 1e-9:
        return Gf.Quatf(1.0, 0.0, 0.0, 0.0)
    if c < -1 + 1e-9:
        return Gf.Quatf(0.0, 0.0, 0.0, 1.0)
    v = np.cross([1.0, 0.0, 0.0], a)
    q = np.array([1 + c, *v]) / math.sqrt(2 * (1 + c))
    return Gf.Quatf(float(q[0]), float(q[1]), float(q[2]), float(q[3]))


def write(root: Path, name: str, kind: str, look: Path, source: str = "") -> Path:
    """Writes ROOT/NAME/usd/NAME.usda: the look LOOK (a path without its ending) as bodies and joints. Returns the file."""
    seen, cut = np.load(look.with_suffix(".npz")), np.load(look.parent / f"{look.name}_bodies.npz")
    stuff = json.loads(look.with_suffix(".json").read_text(encoding="utf-8"))
    said = json.loads((look.parent / f"{look.name}_bodies.json").read_text(encoding="utf-8"))
    P, F, UV = seen["points"], seen["faces"], seen["uvs"].reshape(-1, 3, 2)
    parts, names = seen["parts"].tolist(), cut["bodies"].tolist()
    of_part, of_body = seen["part"], cut["body"]
    if "cap_faces" in cut.files and len(cut["cap_faces"]):  # the faces that close each body where it was cut from the next
        P, F = np.vstack((P, cut["cap_points"])), np.vstack((F, cut["cap_faces"]))
        UV = np.vstack((UV, np.zeros((len(cut["cap_faces"]), 3, 2), UV.dtype)))
        of_part, of_body = np.concatenate((of_part, cut["cap_part"])), np.concatenate((of_body, cut["cap_body"]))
    path = root / name / "usd" / f"{name}.usda"
    (path.parent / "textures").mkdir(parents=True, exist_ok=True)
    for texture in {m["texture"] for m in stuff.values() if m["texture"]}:
        shutil.copyfile(look.parent / texture, path.parent / "textures" / texture)
    stage = Usd.Stage.CreateNew(str(path))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    lo, hi = P.min(axis=0), P.max(axis=0)
    kg = float(sum(b["kg"] for b in said["bodies"].values()))
    identity = {"asset_name": name, "asset_type": "prop", "source_file": source or "site-twin", "usd_date_generated": time.strftime("%Y-%m-%d")}
    stage.GetRootLayer().customLayerData = {**identity, "SimReady_Metadata": {
        **identity, "author": piece.AUTHOR, "asset_license": piece.LICENSE, "category": "furniture", "qcode": piece.CLASSES[kind][0],
        "rigid_body_count": len(said["bodies"]), "asset_extents": Gf.Vec3f(*(hi - lo).tolist()), "mass": kg}}
    top = UsdGeom.Xform.Define(stage, f"/{name}")
    stage.SetDefaultPrim(top.GetPrim())
    UsdSemantics.LabelsAPI.Apply(top.GetPrim(), "class").CreateLabelsAttr(Vt.TokenArray([kind]))
    UsdGeom.Scope.Define(stage, f"/{name}/Looks")
    mats = {}
    for part, m in stuff.items():
        mat = UsdShade.Material.Define(stage, f"/{name}/Looks/{part}")
        surface = UsdShade.Shader.Define(stage, f"/{name}/Looks/{part}/surface")
        surface.CreateIdAttr("UsdPreviewSurface")
        surface.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(m["roughness"]))
        surface.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(float(m["metallic"]))
        if m["texture"]:
            st = UsdShade.Shader.Define(stage, f"/{name}/Looks/{part}/st")
            st.CreateIdAttr("UsdPrimvarReader_float2")
            st.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
            tex = UsdShade.Shader.Define(stage, f"/{name}/Looks/{part}/colour")
            tex.CreateIdAttr("UsdUVTexture")
            tex.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(f"./textures/{m['texture']}")
            tex.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("sRGB")
            tex.CreateInput("wrapS", Sdf.ValueTypeNames.Token).Set("repeat")
            tex.CreateInput("wrapT", Sdf.ValueTypeNames.Token).Set("repeat")
            tex.CreateInput("scale", Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(*m["shade"], 1.0))
            tex.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(st.CreateOutput("result", Sdf.ValueTypeNames.Float2))
            surface.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(tex.CreateOutput("rgb", Sdf.ValueTypeNames.Float3))
        else:
            surface.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*m["rgb"]))
        mat.CreateSurfaceOutput().ConnectToSource(surface.ConnectableAPI(), "surface")
        UsdSemantics.LabelsAPI.Apply(mat.GetPrim(), "material").CreateLabelsAttr(Vt.TokenArray([m.get("made_of", "unknown")]))
        mats[part] = mat
    grips = {}
    for what, grip in GRIP.items():  # how each kind of collider grips
        g = UsdShade.Material.Define(stage, f"/{name}/Looks/grip_{what}")
        api = UsdPhysics.MaterialAPI.Apply(g.GetPrim())
        api.CreateStaticFrictionAttr(grip)
        api.CreateDynamicFrictionAttr(grip)
        grips[what] = g
    tri = P[F]
    face = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    normal = np.zeros_like(P)
    for corner in range(3):
        np.add.at(normal, F[:, corner], face)
    normal /= np.maximum(np.linalg.norm(normal, axis=1, keepdims=True), 1e-12)

    def collider(at: str, shape: dict, origin: np.ndarray) -> None:
        if "ball" in shape:
            x, y, zc, r = shape["ball"]
            ball = UsdGeom.Sphere.Define(stage, at)
            ball.CreateRadiusAttr(float(r))
            ball.CreateExtentAttr(Vt.Vec3fArray([Gf.Vec3f(-r, -r, -r), Gf.Vec3f(r, r, r)]))
            ball.AddTranslateOp().Set(Gf.Vec3d(*(np.array([x, y, zc]) - origin).tolist()))
            prim, grip = ball.GetPrim(), grips["ball"]
        else:
            if "bar" in shape:  # a bar from one end to the other, so wide and so high
                a, b = np.array(shape["bar"][:3]), np.array(shape["bar"][3:])
                along = (b - a) / np.linalg.norm(b - a)
                across = np.cross([0, 0, 1.0], along) * shape["thick"][0] / 2
                up = np.array([0, 0, shape["thick"][1] / 2])
                verts = np.array([p + s * across + t * up for t in (-1, 1) for p, s in ((a, -1), (b, -1), (b, 1), (a, 1))])
            else:
                x0, y0, z0, x1, y1, z1 = shape["box"]
                verts = _CUBE * (x1 - x0, y1 - y0, z1 - z0) + (x0, y0, z0)
            mesh = UsdGeom.Mesh.Define(stage, at)
            mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy((verts - origin).astype(np.float32)))
            mesh.CreateFaceVertexCountsAttr(Vt.IntArray([4] * 6))
            mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(_QUADS.astype(np.int32).ravel()))
            mesh.CreateSubdivisionSchemeAttr("none")
            local = (verts - origin).astype(np.float32)
            mesh.CreateExtentAttr(Vt.Vec3fArray.FromNumpy(np.array([local.min(0), local.max(0)], np.float32)))
            flat = np.cross(local[_QUADS[:, 1]] - local[_QUADS[:, 0]], local[_QUADS[:, 3]] - local[_QUADS[:, 0]])
            flat /= np.maximum(np.linalg.norm(flat, axis=1, keepdims=True), 1e-12)
            mesh.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(np.repeat(flat, 4, axis=0).astype(np.float32)))
            mesh.SetNormalsInterpolation(UsdGeom.Tokens.faceVarying)
            UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr("convexHull")
            prim, grip = mesh.GetPrim(), grips["box"]
        UsdPhysics.CollisionAPI.Apply(prim)
        UsdGeom.Imageable(prim).CreatePurposeAttr(UsdGeom.Tokens.guide)  # it collides; the look is what is seen
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(grip, materialPurpose="physics")

    origins = {body: np.array(b.get("at", (0.0, 0.0, 0.0)), float) for body, b in said["bodies"].items()}
    for body, b in said["bodies"].items():
        xf, origin = UsdGeom.Xform.Define(stage, f"/{name}/{body}"), origins[body]
        xf.AddTranslateOp().Set(Gf.Vec3d(*origin.tolist()))  # a body's frame is at its own middle where the look says so
        UsdPhysics.RigidBodyAPI.Apply(xf.GetPrim())
        UsdPhysics.MassAPI.Apply(xf.GetPrim()).CreateMassAttr(float(b["kg"]))
        # a body that starts a little inside another is eased out of it, not thrown (PhysX's own setting)
        xf.GetPrim().AddAppliedSchema("PhysxRigidBodyAPI")
        xf.GetPrim().CreateAttribute("physxRigidBody:maxDepenetrationVelocity", Sdf.ValueTypeNames.Float).Set(0.5)
        if body == said["root"]:
            UsdPhysics.ArticulationRootAPI.Apply(xf.GetPrim())
            # its own bodies do not collide with one another: the joints' limits say how far each goes, and the
            # boxes they collide as are rougher than the gaps between them (an arm's pad lay inside the back's box)
            xf.GetPrim().AddAppliedSchema("PhysxArticulationAPI")
            xf.GetPrim().CreateAttribute("physxArticulation:enabledSelfCollisions", Sdf.ValueTypeNames.Bool).Set(False)
        for n, shape in enumerate(b["collides"]):
            collider(f"/{name}/{body}/collides_{n}", shape, origin)
        if body not in names:
            continue
        mine = of_body == names.index(body)
        for k, part in enumerate(parts):  # what is seen of it: its faces, a mesh for each material they are of
            which = mine & (of_part == k)
            if not which.any():
                continue
            used, index = np.unique(F[which], return_inverse=True)
            mesh = UsdGeom.Mesh.Define(stage, f"/{name}/{body}/{part}")
            mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy((P[used] - origin).astype(np.float32)))
            mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(int(which.sum()), 3, np.int32)))
            mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(index.reshape(-1).astype(np.int32)))
            mesh.CreateSubdivisionSchemeAttr("none")
            mesh.CreateExtentAttr(Vt.Vec3fArray.FromNumpy(np.array([P[used].min(0) - origin, P[used].max(0) - origin], np.float32)))
            mesh.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(normal[used].astype(np.float32)))
            mesh.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
            UsdGeom.PrimvarsAPI(mesh.GetPrim()).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.faceVarying).Set(
                Vt.Vec2fArray.FromNumpy(UV[which].reshape(-1, 2).astype(np.float32)))
            UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mats[part])
    UsdGeom.Scope.Define(stage, f"/{name}/Joints")
    for j in said["joints"]:
        slide = j["kind"] == "slide"
        joint = (UsdPhysics.PrismaticJoint if slide else UsdPhysics.RevoluteJoint).Define(stage, f"/{name}/Joints/{j['name']}")
        joint.CreateBody0Rel().SetTargets([f"/{name}/{j['of'][0]}"])
        joint.CreateBody1Rel().SetTargets([f"/{name}/{j['of'][1]}"])
        joint.CreateAxisAttr("X")
        turn = _quat_x_to(j["axis"])
        for pos, rot, body in ((joint.CreateLocalPos0Attr, joint.CreateLocalRot0Attr, j["of"][0]),
                               (joint.CreateLocalPos1Attr, joint.CreateLocalRot1Attr, j["of"][1])):
            pos().Set(Gf.Vec3f(*(np.array(j["at"], float) - origins[body]).tolist()))
            rot().Set(turn)
        if "from" in j:
            joint.CreateLowerLimitAttr(float(j["from"]))
            joint.CreateUpperLimitAttr(float(j["to"]))
        holds = j.get("holds") or {}
        drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), "linear" if slide else "angular")
        drive.CreateStiffnessAttr(float(holds.get("stiff", 0.0)))
        drive.CreateDampingAttr(float(holds.get("damp", 0.0)))
        if "at" in holds:
            drive.CreateTargetPositionAttr(float(holds["at"]))
    stage.GetRootLayer().Save()
    piece.thumbnail(path.parent / ".thumbs" / f"{piece.THUMB}x{piece.THUMB}" / f"{path.name}.png", float(hi[0] - lo[0]), float(hi[1] - lo[1]), float(hi[2]),
                    piece.LOOKS[kind][0])
    (path.parent.parent / "bodies.json").write_text(json.dumps(  # for what judges how it rests: which bodies turn freely
        {"turn_freely": [body for body, b in said["bodies"].items() if b.get("turns_freely")]}, indent=1), encoding="utf-8")
    return path
