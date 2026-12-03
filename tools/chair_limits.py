"""Each joint of the articulated chair driven to its limits and past them: where it comes to rest."""
import json, math, sys
from isaacsim import SimulationApp
app = SimulationApp({"headless": True})
import omni.usd
from pxr import Gf, Usd, UsdGeom
from isaacsim.core.api import World
import traceback
try:
    world = World(stage_units_in_meters=1.0, physics_dt=1 / 120, rendering_dt=1 / 30)
    stage = omni.usd.get_context().get_stage()
    stage.DefinePrim("/World/Site", "Xform").GetReferences().AddReference(sys.argv[1])
    C = "/World/Site/Pieces/chair_test"
    world.reset()
    def at(body):
        m = UsdGeom.Xformable(stage.GetPrimAtPath(f"{C}/{body}")).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        return m
    def run(seconds):
        for _ in range(int(seconds * 120)): world.step(render=False)
    def target(joint, kind, value, stiff=None):
        p = stage.GetPrimAtPath(f"{C}/Joints/{joint}")
        if stiff is not None:
            p.GetAttribute(f"drive:{kind}:physics:stiffness").Set(stiff[0]); p.GetAttribute(f"drive:{kind}:physics:damping").Set(stiff[1])
        p.GetAttribute(f"drive:{kind}:physics:targetPosition").Set(float(value))
    def yaw(m): d = m.TransformDir(Gf.Vec3d(1, 0, 0)); return math.degrees(math.atan2(d[1], d[0]))
    def lean(m): u = m.TransformDir(Gf.Vec3d(0, 0, 1)).GetNormalized(); return math.degrees(math.acos(max(-1, min(1, u[2]))))
    run(2.0); z0 = {b: at(b).ExtractTranslation()[2] for b in ("seat", "arm_l", "arm_r", "base")}; y0 = yaw(at("seat")); out = {}
    for asked in (0.10, 0.25, -0.02, -0.2, 0.0):
        target("seat_height", "linear", asked); run(2.5); out[f"seat_height asked {asked}"] = round(at("seat").ExtractTranslation()[2] - z0["seat"], 4)
    for asked in (10.0, 19.0, 20.0, 45.0, -20.0, 0.0):
        target("back_tilt", "angular", asked); run(2.5); out[f"back_tilt asked {asked}"] = round(lean(at("back")) - lean(at("seat")), 2)
    for asked in (0.07, 0.2, -0.1, 0.0):
        for s in ("l", "r"): target(f"arm_{s}_height", "linear", asked)
        run(2.0); out[f"arms asked {asked}"] = [round(at(f"arm_{s}").ExtractTranslation()[2] - z0[f"arm_{s}"], 4) for s in ("l", "r")]
    for asked in (170.0, 0.0):
        target("seat_turn", "angular", asked, (40.0, 6.0)); run(4.0); out[f"seat_turn asked {asked}"] = round((yaw(at("seat")) - y0 + 180) % 360 - 180, 1)
    out["base went (m)"] = round((at("base").ExtractTranslation() - Gf.Vec3d(3, 3, z0["base"])).GetLength(), 4)
    out["leaning at the end: base, seat (deg)"] = [round(lean(at("base")), 2), round(lean(at("seat")), 2)]
    open("limits.json", "w").write(json.dumps(out))
    
except Exception:
    open('limits.json', 'w').write(json.dumps({'error': traceback.format_exc()}))
app.close()
