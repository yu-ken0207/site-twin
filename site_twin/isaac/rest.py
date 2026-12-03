"""A scene left alone in Isaac Sim: how far each of its bodies went or leaned by itself (Site Scene Spec, Physical Plausibility).

Run by Isaac Sim's own Python, not ours (site_twin.isaac starts it):

  python.sh rest.py SCENE.usd SECONDS RESULT.json

Nothing but the scene is there: a floor to stand on, no robot. The result is what `site_twin rest` reads: how many
bodies, the most any moved and leaned, and each by its name from the piece down ("chair_x/seat": a piece that moves
in itself is several bodies).
"""
import json
import math
import sys
import traceback

scene, seconds, result = sys.argv[1], float(sys.argv[2]), sys.argv[3]
PHYSICS_HZ = 60.0
said = {"seconds": 0.0, "count": 0, "errors": 0}

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": True})
try:
    import omni.usd
    from isaacsim.core.api import World
    from pxr import Gf, PhysicsSchemaTools, Usd, UsdGeom, UsdPhysics

    world = World(stage_units_in_meters=1.0, physics_dt=1 / PHYSICS_HZ, rendering_dt=1 / PHYSICS_HZ)
    stage = omni.usd.get_context().get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    PhysicsSchemaTools.addGroundPlane(stage, "/World/Ground", "Z", 200.0, Gf.Vec3f(0, 0, 0), Gf.Vec3f(0.5))
    stage.DefinePrim("/World/Site", "Xform").GetReferences().AddReference(scene)
    bodies = {str(p.GetPath()): UsdGeom.Xformable(p).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
              for p in Usd.PrimRange(stage.GetPrimAtPath("/World/Site")) if p.HasAPI(UsdPhysics.RigidBodyAPI)}
    world.reset()
    for _ in range(int(round(seconds * PHYSICS_HZ))):
        world.step(render=False)
    each = {}
    for path, at0 in bodies.items():
        at = UsdGeom.Xformable(stage.GetPrimAtPath(path)).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        by = at.ExtractTranslation() - at0.ExtractTranslation()
        up = at.TransformDir(Gf.Vec3d(0, 0, 1)).GetNormalized()
        name = path.split("/Pieces/", 1)[-1] if "/Pieces/" in path else path.rsplit("/", 1)[-1]
        each[name] = {"moved_m": round(by.GetLength(), 4), "rose_m": round(by[2], 4),
                      "leaned_deg": round(math.degrees(math.acos(max(-1.0, min(1.0, up[2])))), 2)}
    said = {"seconds": round(world.current_time, 1), "count": len(bodies),
            "moved_max_m": max((b["moved_m"] for b in each.values()), default=0.0),
            "leaned_max_deg": max((b["leaned_deg"] for b in each.values()), default=0.0), "each": each, "errors": 0}
except Exception:  # noqa: BLE001: whatever went wrong is the result
    said = {**said, "errors": 1, "error": traceback.format_exc()}
finally:
    with open(result, "w", encoding="utf-8") as f:
        json.dump(said, f)
    app.close()
