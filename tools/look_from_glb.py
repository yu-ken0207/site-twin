"""A generated model (GLB, any size, facing any way) made into a piece's look: stood on the floor round its foot,
its back turned to +x, scaled to HEIGHT metres, written out as plain arrays (OUT_DIR/NAME.npz: points, faces,
uvs per face corner) with its colour picture beside it (NAME.png), for site_twin.piece to make into USD. (The
Blender at hand is built without USD.)

  blender -b -P tools/look_from_glb.py -- MODEL.glb HEIGHT_M OUT_DIR NAME

Its foot is where its lowest tenth stands (a chair's casters), its back is where its upper part leans to.
"""
import math
import sys
from pathlib import Path

import bpy
import mathutils
import numpy as np

src, height, out, name = sys.argv[sys.argv.index("--") + 1:]
height, out = float(height), Path(out)
bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.import_scene.gltf(filepath=src)
meshes = [o for o in bpy.context.scene.objects if o.type == "MESH"]
bpy.ops.object.select_all(action="DESELECT")
for o in meshes:
    o.select_set(True)
bpy.context.view_layer.objects.active = meshes[0]
if len(meshes) > 1:
    bpy.ops.object.join()
obj = bpy.context.view_layer.objects.active
obj.parent = None
bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)
v = np.array([obj.matrix_world @ p.co for p in obj.data.vertices])
lo, hi = v.min(0), v.max(0)
tall = hi[2] - lo[2]
foot = v[v[:, 2] < lo[2] + 0.1 * tall][:, :2]
foot = (foot.min(0) + foot.max(0)) / 2
upper = v[v[:, 2] > lo[2] + 0.65 * tall][:, :2].mean(0)
turn = -math.atan2(upper[1] - foot[1], upper[0] - foot[0])  # the back to +x
k = height / tall
m = (mathutils.Matrix.Scale(k, 4) @ mathutils.Matrix.Rotation(turn, 4, "Z")
     @ mathutils.Matrix.Translation((-foot[0], -foot[1], -lo[2])))
obj.matrix_world = m @ obj.matrix_world
bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)
obj.name = obj.data.name = "look"
v = np.array([p.co for p in obj.data.vertices])
print("LOOK", name, "size", (v.max(0) - v.min(0)).round(3).tolist(), "back leans", round(float(np.hypot(*(upper - foot)) * k), 3))
out.mkdir(parents=True, exist_ok=True)
mesh = obj.data
mesh.calc_loop_triangles()
tris = np.array([t.vertices[:] for t in mesh.loop_triangles], np.int32)
uv = mesh.uv_layers.active.data
uvs = np.array([uv[i].uv[:] for t in mesh.loop_triangles for i in t.loops], np.float32)
np.savez_compressed(out / f"{name}.npz", points=v.astype(np.float32), faces=tris, uvs=uvs)
image = next(n.image for mat in mesh.materials for n in mat.node_tree.nodes
             if n.type == "TEX_IMAGE" and any(l.to_socket.name == "Base Color" for l in n.outputs["Color"].links))
image.filepath_raw, image.file_format = str(out / f"{name}.png"), "PNG"
image.save()
print("WROTE", len(v), "points", len(tris), "faces", tuple(image.size))
