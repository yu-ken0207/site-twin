"""The articulated chair shown moving in Isaac: each joint driven in turn, then a robot's body driven into it."""
import math, os, sys
from isaacsim import SimulationApp
app = SimulationApp({"headless": True, "renderer": "RaytracedLighting"})
import numpy as np
import omni.usd
import omni.replicator.core as rep
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics
from isaacsim.core.api import World
from PIL import Image

SITE, ROBOT, OUT = sys.argv[1], sys.argv[2], sys.argv[3]
os.makedirs(OUT, exist_ok=True)
world = World(stage_units_in_meters=1.0, physics_dt=1 / 120, rendering_dt=1 / 24)
stage = omni.usd.get_context().get_stage()
stage.DefinePrim("/World/Site", "Xform").GetReferences().AddReference(SITE)
dome = UsdLux.DomeLight.Define(stage, "/World/Sky"); dome.CreateIntensityAttr(700)
sun = UsdLux.DistantLight.Define(stage, "/World/Sun"); sun.CreateIntensityAttr(1800); sun.CreateAngleAttr(4.0)
UsdGeom.Xformable(sun).AddRotateXYZOp().Set(Gf.Vec3f(40, 20, 30))
CHAIR = "/World/Site/Pieces/chair_test"
# the robot: its model to be seen, carried by a body that goes where it is told and pushes what it meets
bot = UsdGeom.Xform.Define(stage, "/World/Robot")
move = bot.AddTranslateOp(); move.Set(Gf.Vec3d(0.9, 2.97, 0.0))
UsdPhysics.RigidBodyAPI.Apply(bot.GetPrim()).CreateKinematicEnabledAttr(True)
hull = UsdGeom.Cube.Define(stage, "/World/Robot/hull"); hull.CreateSizeAttr(1.0)
UsdGeom.Xformable(hull).AddTranslateOp().Set(Gf.Vec3d(0.04, 0.0, 0.06)); UsdGeom.Xformable(hull).AddScaleOp().Set(Gf.Vec3f(0.39, 0.24, 0.10))
UsdPhysics.CollisionAPI.Apply(hull.GetPrim()); UsdGeom.Imageable(hull).CreatePurposeAttr(UsdGeom.Tokens.guide)
seen = stage.DefinePrim("/World/Robot/seen", "Xform"); seen.GetReferences().AddReference(ROBOT)
for p in Usd.PrimRange(seen):  # its own physics is left out: the body above carries it
    for api in (UsdPhysics.ArticulationRootAPI, UsdPhysics.RigidBodyAPI, UsdPhysics.CollisionAPI):
        if p.HasAPI(api): p.RemoveAPI(api)
    if p.IsA(UsdPhysics.Joint): p.SetActive(False)
cam = UsdGeom.Camera.Define(stage, "/World/Cam"); cam.CreateFocalLengthAttr(22.0)
look = Gf.Matrix4d().SetLookAt(Gf.Vec3d(1.35, 1.25, 1.15), Gf.Vec3d(3.0, 3.0, 0.45), Gf.Vec3d(0, 0, 1)).GetInverse()
UsdGeom.Xformable(cam).AddTransformOp().Set(look)
rp = rep.create.render_product("/World/Cam", (1280, 720))
rgb = rep.AnnotatorRegistry.get_annotator("rgb"); rgb.attach([rp])
world.reset()

def joint(name, kind): return stage.GetPrimAtPath(f"{CHAIR}/Joints/{name}").GetAttribute(f"drive:{kind}:physics:targetPosition")
def ease(t, t0, t1, peak):  # up to peak and back between t0 and t1
    return peak * math.sin(math.pi * min(max((t - t0) / (t1 - t0), 0.0), 1.0)) ** 2
turn = stage.GetPrimAtPath(f"{CHAIR}/Joints/seat_turn")
turn.GetAttribute("drive:angular:physics:stiffness").Set(40.0); turn.GetAttribute("drive:angular:physics:damping").Set(6.0)
T_END, frame = 30.0, 0
for _ in range(20): world.step(render=True)  # the renderer warms up
while frame / 24 < T_END:
    t = frame / 24
    joint("seat_height", "linear").Set(ease(t, 1.5, 5.5, 0.09))
    joint("back_tilt", "angular").Set(ease(t, 6.0, 10.0, 18.0))
    for s in ("l", "r"): joint(f"arm_{s}_height", "linear").Set(ease(t, 10.5, 14.0, 0.065))
    joint("seat_turn", "angular").Set(ease(t, 14.5, 19.5, 150.0))
    if t > 19.5:  # the seat turns freely again, and the robot comes
        turn.GetAttribute("drive:angular:physics:stiffness").Set(0.0); turn.GetAttribute("drive:angular:physics:damping").Set(0.2)
        move.Set(Gf.Vec3d(0.9 + min(0.25 * (t - 20.5), 2.6) if t > 20.5 else 0.9, 2.97, 0.0))
    for _ in range(4): world.step(render=False)
    world.step(render=True)
    data = rgb.get_data()
    if data is not None and getattr(data, "size", 0):
        Image.fromarray(np.asarray(data)[..., :3]).save(os.path.join(OUT, f"f{frame:04d}.jpg"), quality=92)
    frame += 1
print("FRAMES", frame)
app.close()
