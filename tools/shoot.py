"""Pictures of a site-twin scene from given eyes. shoot.py SCENE.usda SHOTS.json OUT_DIR"""
import json, sys
from isaacsim import SimulationApp
app = SimulationApp({"headless": True, "renderer": "PathTracing", "width": 1920, "height": 1080})
import numpy as np, omni.usd, carb
import omni.replicator.core as rep
from pxr import Gf, UsdGeom, UsdLux, Sdf
from PIL import Image
scene, shots, out = sys.argv[1], json.load(open(sys.argv[2])), sys.argv[3]
omni.usd.get_context().open_stage(scene)
for _ in range(30): app.update()
stage = omni.usd.get_context().get_stage()
L = shots.get("light", {})
dome = UsdLux.DomeLight.Define(stage, "/Shoot/Dome"); dome.CreateIntensityAttr(L.get("dome", 900)); dome.CreateColorAttr(Gf.Vec3f(*L.get("dome_rgb", (1, 1, 1))))
sun = UsdLux.DistantLight.Define(stage, "/Shoot/Sun"); sun.CreateIntensityAttr(L.get("sun", 2500)); sun.CreateAngleAttr(L.get("sun_angle", 3.0))
sun.CreateColorAttr(Gf.Vec3f(1.0, 0.96, 0.9))
UsdGeom.Xformable(sun.GetPrim()).AddRotateXYZOp().Set(Gf.Vec3f(*L.get("sun_rot", (-50, 0, 35))))
for hide in shots.get("hide", []):
    p = stage.GetPrimAtPath(hide)
    if p: UsdGeom.Imageable(p).MakeInvisible()
s = carb.settings.get_settings()
s.set("/rtx/pathtracing/spp", 1); s.set("/rtx/pathtracing/totalSpp", shots.get("spp", 256))
s.set("/rtx/pathtracing/maxBounces", 6); s.set("/rtx/post/tonemap/op", 6)
s.set("/rtx/domeLight/upperLowerStrategy", 0)
for k, v in shots.get("settings", {}).items(): s.set(k, v)
todo = []
for shot in shots["shots"]:
    cam = UsdGeom.Camera.Define(stage, f"/Shoot/{shot['name']}")
    cam.CreateFocalLengthAttr(shot.get("focal", 18.0)); cam.CreateClippingRangeAttr(Gf.Vec2f(0.05, 500))
    m = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*shot["eye"]), Gf.Vec3d(*shot["at"]), Gf.Vec3d(0, 0, 1)).GetInverse()
    UsdGeom.Xformable(cam.GetPrim()).AddTransformOp().Set(m)
    w, h = shot.get("size", (1920, 1080))
    rp = rep.create.render_product(str(cam.GetPath()), (w, h))
    an = rep.AnnotatorRegistry.get_annotator("rgb"); an.attach([rp]); todo.append((shot["name"], an))
for _ in range(10): app.update()
rep.orchestrator.step(rt_subframes=shots.get("spp", 256))
for name, an in todo:
    a = np.asarray(an.get_data())[..., :3]
    Image.fromarray(a).save(f"{out}/{name}.png"); print("saved", name, a.shape, a.mean(), flush=True)
app.close()
