"""A body of the robot's size driven along a planned route in a scene in Isaac Sim (Site Scene Spec, Scene Fidelity).

Run by Isaac Sim's own Python (site_twin.isaac starts it):

  python.sh route.py SCENE.usd PLAN.json RESULT.json

The body is a box as long and wide as the robot (PLAN: body), pushed at the plan's speed towards each corner of
the way in turn; it stays on the floor and upright, and whatever stands in its way stops it or is shoved. The
result says, stop by stop, whether it got there, and which of the scene's bodies it moved on the way: a route is
driven when every stop is reached and nothing was touched.
"""
import json
import math
import sys
import traceback

scene, plan_at, result = sys.argv[1:4]
plan = json.load(open(plan_at, encoding="utf-8"))
PHYSICS_HZ = 60.0
HIGH_M, OFF_FLOOR_M, KG = 0.25, 0.02, 10.0  # the body: how high it is, how far above the floor it floats, its weight
REACHED_M = 0.12  # a corner or a stop is reached within this
STUCK_S, STUCK_M = 6.0, 0.05  # going less than this far in this long, it is stuck
TOUCHED_M = 0.02  # a body of the scene moved more than this was touched
said = {"errors": 0}

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": True})
try:
    import numpy as np
    import omni.usd
    from isaacsim.core.api import World
    from isaacsim.core.prims import SingleRigidPrim
    from pxr import Gf, PhysicsSchemaTools, PhysxSchema, Usd, UsdGeom, UsdPhysics

    world = World(stage_units_in_meters=1.0, physics_dt=1 / PHYSICS_HZ, rendering_dt=1 / PHYSICS_HZ)
    stage = omni.usd.get_context().get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    PhysicsSchemaTools.addGroundPlane(stage, "/World/Ground", "Z", 200.0, Gf.Vec3f(0, 0, 0), Gf.Vec3f(0.5))
    stage.DefinePrim("/World/Site", "Xform").GetReferences().AddReference(scene)
    bodies = {str(p.GetPath()): UsdGeom.Xformable(p).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation()
              for p in Usd.PrimRange(stage.GetPrimAtPath("/World/Site")) if p.HasAPI(UsdPhysics.RigidBodyAPI)}

    x0, x1, y0, y1 = plan["body"]
    sx, sy, syaw = plan["start"]
    robot = UsdGeom.Xform.Define(stage, "/World/Robot")
    robot.AddTranslateOp().Set(Gf.Vec3d(sx, sy, 0.0))
    robot.AddRotateZOp().Set(math.degrees(syaw))
    box = UsdGeom.Cube.Define(stage, "/World/Robot/Body")
    box.CreateSizeAttr(1.0)
    box.AddTranslateOp().Set(Gf.Vec3d((x0 + x1) / 2, (y0 + y1) / 2, OFF_FLOOR_M + HIGH_M / 2))
    box.AddScaleOp().Set(Gf.Vec3f(x1 - x0, y1 - y0, HIGH_M))
    UsdPhysics.CollisionAPI.Apply(box.GetPrim())
    UsdPhysics.RigidBodyAPI.Apply(robot.GetPrim())
    UsdPhysics.MassAPI.Apply(robot.GetPrim()).CreateMassAttr(KG)
    physx = PhysxSchema.PhysxRigidBodyAPI.Apply(robot.GetPrim())
    physx.CreateDisableGravityAttr(True)
    physx.CreateLockedPosAxisAttr(4)  # z: it stays on the floor
    physx.CreateLockedRotAxisAttr(3)  # x, y: and upright
    world.reset()
    body = SingleRigidPrim("/World/Robot")
    body.initialize()

    def pose():
        p, q = body.get_world_pose()  # q: w, x, y, z
        return float(p[0]), float(p[1]), math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))

    def drive(v, w, yaw):
        body.set_linear_velocity(np.array([v * math.cos(yaw), v * math.sin(yaw), 0.0]))
        body.set_angular_velocity(np.array([0.0, 0.0, w]))

    stops, stuck = [], False
    for leg in plan["legs"]:
        if leg["way"] is None:
            stops.append({"stop": leg["stop"], "reached": False, "why": leg["why"]})
            continue
        if stuck:
            stops.append({"stop": leg["stop"], "reached": False, "why": "the robot was stuck before it"})
            continue
        began = world.current_time
        for cx, cy in leg["way"][1:] or leg["way"]:
            since, sx_, sy_ = world.current_time, *pose()[:2]
            while True:
                x, y, yaw = pose()
                far = math.hypot(cx - x, cy - y)
                if far <= REACHED_M:
                    break
                off = (math.atan2(cy - y, cx - x) - yaw + math.pi) % (2 * math.pi) - math.pi
                w = max(-plan["turn"], min(plan["turn"], 3.0 * off))
                drive(0.0 if abs(off) > 0.4 else plan["speed"] * min(1.0, far / 0.3 + 0.2) * math.cos(off), w, yaw)
                world.step(render=False)
                if world.current_time - since >= STUCK_S:
                    if math.hypot(x - sx_, y - sy_) < STUCK_M:
                        stuck = True
                        break
                    since, sx_, sy_ = world.current_time, x, y
            if stuck:
                break
        x, y, yaw = pose()
        drive(0.0, 0.0, yaw)
        stops.append({"stop": leg["stop"], "reached": not stuck, "seconds": round(world.current_time - began, 1),
                      **({"why": f"stuck at ({x:.2f}, {y:.2f})"} if stuck else {})})
    touched = {}
    for path, at0 in bodies.items():
        at = UsdGeom.Xformable(stage.GetPrimAtPath(path)).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation()
        if (at - at0).GetLength() > TOUCHED_M:
            touched[path.split("/Pieces/", 1)[-1] if "/Pieces/" in path else path.rsplit("/", 1)[-1]] = round((at - at0).GetLength(), 3)
    reached = sum(s["reached"] for s in stops)
    said = {"outcome": "completed" if reached == len(stops) and not touched else "touched" if reached == len(stops) else "not completed",
            "stops": f"{reached}/{len(stops)}", "seconds": round(world.current_time, 1), "each": stops, "touched": touched, "errors": 0}
except Exception:  # noqa: BLE001: whatever went wrong is the result
    said = {**said, "errors": 1, "error": traceback.format_exc()}
finally:
    with open(result, "w", encoding="utf-8") as f:
        json.dump(said, f)
    app.close()
