"""A generated chair's look (tools/look_from_glb.py: one mesh, one picture with the light of its photo in it) told
into its parts, each given a material of its own: cloth and mesh a texture of the stuff laid by the part's box at
the room's own size, plastic and chrome numbers alone.

  blender -b -P tools/look_parts.py -- LOOK_DIR NAME TEXTURES_DIR OUT_DIR

The shape stays as generated (it came from a photo of the chair itself). A face is of a part by how light its
picture is there and where it is: light low down is the chromed base, black is plastic (casters, pads) but at the
seat's height, where it is the seat's cloth (the mechanism beneath it plastic again), light higher up is the
back: its mesh where the picture is greyer, its frame where it is white, as the arms' posts at its sides are. A face takes the
part most of the faces round it are of, so that a part has no speckles of another in it.

Writes OUT_DIR/NAME.blend, NAME_parts.npz (points, faces, uvs per face corner, part per face, the parts' names and
materials) and renders: the parts in false colours, and the chair on carpet from where the robot's camera is, from
standing and close.
"""
import math
import sys
from pathlib import Path

import bpy
import numpy as np
from mathutils import Vector

look, name, TEX, OUT = sys.argv[sys.argv.index("--") + 1:][:4]
look, TEX, OUT = Path(look), Path(TEX), Path(OUT)
OUT.mkdir(parents=True, exist_ok=True)
TEXEL_M = {"seat": 0.12, "mesh": 0.10, "carpet": 1.0}  # the carpet's: four tiles of half a metre  # how much of the room one texture covers
DARK, LIGHT, WHITE = 0.25, 0.55, 0.90  # of the picture's lightness: black parts, light parts, the white plastic
BASE_M, SEAT_M = 0.40, (0.30, 0.56)  # heights: the base below, the seat between
SEAT_TOP_M, FOOT_M = 0.53, 0.05  # the seat's cloth ends below this; the back's foot is this far behind the column
BACK_M, ARMS_M = 0.15, 0.24  # the back is this far behind the column; the arms' posts this far to its sides
PARTS = ["seat", "mesh", "white", "black", "chrome"]
STUFF = {"seat": "fabric", "mesh": "fabric", "white": "plastic", "black": "plastic", "chrome": "metal"}  # what each is made of
FALSE = {"seat": (0.1, 0.1, 0.8), "mesh": (0.1, 0.7, 0.2), "white": (0.95, 0.95, 0.95), "black": (0.8, 0.1, 0.1), "chrome": (0.9, 0.8, 0.1)}

bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
z = np.load(look / f"{name}.npz")
P, F, UV = z["points"].astype(float), z["faces"], z["uvs"].reshape(-1, 3, 2)
img = bpy.data.images.load(str(look / f"{name}.png"))
w, h = img.size
pix = np.array(img.pixels[:], np.float32).reshape(h, w, 4)[..., :3]  # row 0 is the picture's bottom, as v runs
mid_uv = UV.mean(axis=1)
light = pix[np.clip((mid_uv[:, 1] * h).astype(int), 0, h - 1), np.clip((mid_uv[:, 0] * w).astype(int), 0, w - 1)].mean(axis=1)
tri = P[F]
mid = tri.mean(axis=1)
normal = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
down = normal[:, 2] < -0.5 * np.linalg.norm(normal, axis=1)

dark, bright = light < DARK, light >= LIGHT
part = np.full(len(F), PARTS.index("white"))
part[bright & (mid[:, 2] < BASE_M)] = PARTS.index("chrome")
of_the_back = (mid[:, 0] > BACK_M) | (np.abs(mid[:, 1]) < ARMS_M)  # the arms' posts stand at its sides, ahead of it
part[bright & (mid[:, 2] >= BASE_M) & (light < WHITE) & of_the_back] = PARTS.index("mesh")
part[dark] = PARTS.index("black")
seat = dark & (mid[:, 2] >= SEAT_M[0]) & (mid[:, 2] < SEAT_M[1]) & ~(down & (mid[:, 2] < SEAT_M[0] + 0.1))
part[seat] = PARTS.index("seat")
# the mesh's foot lies in the seat's shadow in the picture: dark there, but behind the seat and above it, it is mesh
between = ~dark & ~bright
part[between] = np.where(mid[between, 2] < BASE_M, PARTS.index("chrome"), np.where(of_the_back[between], PARTS.index("mesh"), PARTS.index("white")))
# a face takes the part most of the faces it shares a corner with are of
for _ in range(3):
    votes = np.zeros((len(P), len(PARTS)), np.int32)
    for k in range(3):
        np.add.at(votes, (F[:, k], part), 1)
    part = (votes[F[:, 0]] + votes[F[:, 1]] + votes[F[:, 2]]).argmax(axis=1)
# the mesh's foot lies in the seat's shadow in the picture: dark there, but between the arms, above the seat and
# behind its middle, what is not white plastic is mesh
foot = (mid[:, 0] > FOOT_M) & (mid[:, 2] > SEAT_TOP_M) & (np.abs(mid[:, 1]) < ARMS_M) & (part != PARTS.index("white"))
part[foot] = PARTS.index("mesh")
print("PARTS", {p: int((part == k).sum()) for k, p in enumerate(PARTS)})


def material(mname, rgb=None, texture=None, rough=0.5, metal=0.0, bump=0.0, shade=(1.0, 1.0, 1.0)):
    m = bpy.data.materials.new(mname)
    m.use_nodes = True
    bsdf = next(n for n in m.node_tree.nodes if n.type == "BSDF_PRINCIPLED")
    bsdf.inputs["Roughness"].default_value, bsdf.inputs["Metallic"].default_value = rough, metal
    if not texture:
        bsdf.inputs["Base Color"].default_value = (*rgb, 1.0)
        return m
    tex = m.node_tree.nodes.new("ShaderNodeTexImage")
    tex.image = bpy.data.images.load(str(TEX / texture))
    mix = m.node_tree.nodes.new("ShaderNodeMixRGB")  # the stuff is darker or lighter than the swatch it was drawn as
    mix.blend_type, mix.inputs["Fac"].default_value = "MULTIPLY", 1.0
    mix.inputs["Color2"].default_value = (*shade, 1.0)
    m.node_tree.links.new(tex.outputs["Color"], mix.inputs["Color1"])
    m.node_tree.links.new(mix.outputs["Color"], bsdf.inputs["Base Color"])
    if bump:  # the weave stands out a little: from the texture's own light and dark
        b = m.node_tree.nodes.new("ShaderNodeBump")
        b.inputs["Strength"].default_value, b.inputs["Distance"].default_value = bump, 0.002
        m.node_tree.links.new(tex.outputs["Color"], b.inputs["Height"])
        m.node_tree.links.new(b.outputs["Normal"], bsdf.inputs["Normal"])
    return m


MATS = {"seat": dict(texture="seat.png", rough=0.95, bump=0.4), "mesh": dict(texture="mesh.png", rough=0.85, bump=0.5, shade=(0.58, 0.62, 0.68)),
        "white": dict(rgb=(0.86, 0.86, 0.84), rough=0.35), "black": dict(rgb=(0.02, 0.02, 0.022), rough=0.45),
        "chrome": dict(rgb=(0.9, 0.9, 0.92), rough=0.12, metal=1.0)}
mesh = bpy.data.meshes.new(name)
mesh.from_pydata(P.tolist(), [], F.tolist())
mesh.update()
chair = bpy.data.objects.new(name, mesh)
scene.collection.objects.link(chair)
for p in PARTS:
    mesh.materials.append(material(p, **MATS[p]))
mesh.polygons.foreach_set("material_index", part.astype(np.int32))
mesh.polygons.foreach_set("use_smooth", np.ones(len(F), bool))
normal = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
# each part's UVs laid by its box: a texture's texel is the same size in the room wherever it lies on the part
uv = mesh.uv_layers.new(name="st")
n = normal / np.maximum(np.linalg.norm(normal, axis=1, keepdims=True), 1e-12)
axis = np.abs(n).argmax(axis=1)  # the box's face a triangle looks to: laid flat along the other two axes
laid = np.empty((len(F), 3, 2))
for a, (u, v) in enumerate(((1, 2), (0, 2), (0, 1))):
    laid[axis == a] = tri[axis == a][:, :, [u, v]]
size = np.array([TEXEL_M.get(PARTS[k], 1.0) for k in part])
uv.data.foreach_set("uv", (laid / size[:, None, None]).ravel())
np.savez_compressed(OUT / f"{name}_parts.npz", points=P.astype(np.float32), faces=F.astype(np.int32),
                    uvs=(laid / size[:, None, None]).reshape(-1, 2).astype(np.float32), part=part.astype(np.int8),
                    parts=np.array(PARTS))
import json
(OUT / f"{name}_parts.json").write_text(json.dumps({p: {"texture": MATS[p].get("texture"), "rgb": MATS[p].get("rgb"),
    "shade": MATS[p].get("shade", (1.0, 1.0, 1.0)), "roughness": MATS[p]["rough"], "metallic": MATS[p].get("metal", 0.0), "made_of": STUFF[p]} for p in PARTS}, indent=1))

# what it is seen on and by
carpet = material("carpet", texture="carpet_tiles.png", rough=1.0, bump=0.2, shade=(0.8, 0.8, 0.8))
bpy.ops.mesh.primitive_plane_add(size=8.0)
floor = bpy.context.active_object
floor.data.materials.append(carpet)
for loop in floor.data.loops:
    floor.data.uv_layers.active.data[loop.index].uv = Vector(floor.data.vertices[loop.vertex_index].co.xy) / TEXEL_M["carpet"]
bpy.ops.mesh.primitive_cube_add(size=1.0, location=(2.2, 0, 1.3))
wall = bpy.context.active_object
wall.scale = (0.1, 8.0, 2.6)
wall.data.materials.append(material("paint", rgb=(0.78, 0.78, 0.76), rough=0.9))
world = bpy.data.worlds.new("sky")
world.use_nodes = True
world.node_tree.nodes["Background"].inputs["Color"].default_value = (0.9, 0.93, 1.0, 1.0)
world.node_tree.nodes["Background"].inputs["Strength"].default_value = 0.35
scene.world = world
bpy.ops.object.light_add(type="AREA", location=(-0.8, 0.6, 2.5))
bpy.context.active_object.data.energy, bpy.context.active_object.data.size = 110.0, 1.6
scene.render.engine = "CYCLES"
scene.cycles.samples, scene.cycles.use_denoising = 400, False  # this Blender is built without a denoiser
scene.render.resolution_x, scene.render.resolution_y = 1000, 750
VIEWS = (("robot", (-1.5, -0.9, 0.11), (0.0, 0.0, 0.42), 20), ("standing", (-1.6, -1.3, 1.45), (0.0, 0.0, 0.5), 35),
         ("close", (-0.55, -0.6, 0.95), (0.08, 0.0, 0.6), 45), ("behind", (1.5, 1.1, 1.2), (0.0, 0.0, 0.55), 35))
cams = {}
for vname, at, to, lens in VIEWS:
    bpy.ops.object.camera_add(location=at)
    cams[vname] = bpy.context.active_object
    cams[vname].rotation_euler = (Vector(to) - Vector(at)).to_track_quat("-Z", "Y").to_euler()
    cams[vname].data.lens = lens
wall.hide_render = False
for vname in cams:
    wall.hide_render = vname == "behind"
    scene.camera = cams[vname]
    scene.render.filepath = str(OUT / f"{name}_{vname}.png")
    bpy.ops.render.render(write_still=True)
bpy.ops.wm.save_as_mainfile(filepath=str(OUT / f"{name}.blend"))
# the parts in false colours, to see that each face is of the part it should be
for k, p in enumerate(PARTS):
    m = bpy.data.materials.new(f"false_{p}")
    m.use_nodes = True
    next(nd for nd in m.node_tree.nodes if nd.type == "BSDF_PRINCIPLED").inputs["Base Color"].default_value = (*FALSE[p], 1.0)
    mesh.materials[k] = m
scene.cycles.samples = 48
for vname in ("standing", "behind"):
    wall.hide_render = vname == "behind"
    scene.camera = cams[vname]
    scene.render.filepath = str(OUT / f"{name}_parts_{vname}.png")
    bpy.ops.render.render(write_still=True)
