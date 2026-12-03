"""A scene made by other means is read as it says it is: its unit, its axis up, with or without colliders, and
where it stands on the robot's map."""
import numpy as np
from pxr import Gf, Usd, UsdGeom, UsdPhysics

from site_twin import any_scene, lidar


def _box(stage, path, lo, hi, collider=True):
    mesh = UsdGeom.Mesh.Define(stage, path)
    (x0, y0, z0), (x1, y1, z1) = lo, hi
    mesh.CreatePointsAttr([(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0), (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)])
    mesh.CreateFaceVertexCountsAttr([4] * 6)
    mesh.CreateFaceVertexIndicesAttr([0, 3, 2, 1, 4, 5, 6, 7, 0, 1, 5, 4, 1, 2, 6, 5, 2, 3, 7, 6, 3, 0, 4, 7])
    if collider:
        UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
    return mesh


def _corners(segments):
    return np.unique(np.round(segments.reshape(-1, 2), 4), axis=0)


def test_a_scene_in_centimetres_with_y_up_carried_elsewhere_is_cut_where_ours_is(tmp_path):
    ours = Usd.Stage.CreateNew(str(tmp_path / "ours.usda"))
    UsdGeom.SetStageMetersPerUnit(ours, 1.0)
    UsdGeom.SetStageUpAxis(ours, UsdGeom.Tokens.z)
    ours.SetDefaultPrim(UsdGeom.Xform.Define(ours, "/Site").GetPrim())
    _box(ours, "/Site/Wall", (1.0, 2.0, 0.0), (3.0, 2.1, 2.6))
    ours.GetRootLayer().Save()
    theirs = Usd.Stage.CreateNew(str(tmp_path / "theirs.usda"))
    UsdGeom.SetStageMetersPerUnit(theirs, 0.01)
    UsdGeom.SetStageUpAxis(theirs, UsdGeom.Tokens.y)
    held = UsdGeom.Xform.Define(theirs, "/World")
    held.AddTransformOp().Set(Gf.Matrix4d().SetScale(100) * Gf.Matrix4d().SetTranslate(Gf.Vec3d(500, 0, 0))
                              * Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(1, 0, 0), -90)))
    held.GetPrim().GetReferences().AddReference(str(tmp_path / "ours.usda"))
    theirs.GetRootLayer().Save()
    want = _corners(lidar.sections(tmp_path / "ours.usda", 0.2))
    assert len(want) == 4
    assert not np.allclose(_corners(lidar.sections(tmp_path / "theirs.usda", 0.2)), want)  # 5 m off, where it was carried
    assert np.allclose(_corners(lidar.sections(tmp_path / "theirs.usda", 0.2, placed=(-5.0, 0.0, 0.0))), want, atol=1e-3)
    said = any_scene.says(tmp_path / "theirs.usda")
    assert (said["format_conformance"]["result"], said["found"]["metres_per_unit"], said["found"]["up_axis"]) == ("fail", 0.01, "Y")
    assert any_scene.says(tmp_path / "ours.usda")["format_conformance"]["result"] == "pass"


def test_where_nothing_is_a_collider_every_mesh_stands_and_where_some_are_only_they_do(tmp_path):
    stage = Usd.Stage.CreateNew(str(tmp_path / "bare.usda"))
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    _box(stage, "/A", (0, 0, 0), (1, 1, 1), collider=False)
    _box(stage, "/B", (2, 0, 0), (3, 1, 1), collider=False)
    stage.GetRootLayer().Save()
    assert len(_corners(lidar.sections(tmp_path / "bare.usda", 0.2))) == 8
    UsdPhysics.CollisionAPI.Apply(stage.GetPrimAtPath("/A"))
    stage.GetRootLayer().Save()
    assert len(_corners(lidar.sections(tmp_path / "bare.usda", 0.2))) == 4  # B is for looks only
    assert any_scene.says(tmp_path / "bare.usda")["collision_completeness"]["result"] == "fail"


def test_a_scene_standing_elsewhere_is_laid_on_what_the_robot_found(tmp_path):
    import csv
    import math

    import yaml

    from site_twin.source import Source
    ours = Usd.Stage.CreateNew(str(tmp_path / "ours.usda"))
    UsdGeom.SetStageMetersPerUnit(ours, 1.0)
    UsdGeom.SetStageUpAxis(ours, UsdGeom.Tokens.z)
    for k, (lo, hi) in enumerate((((0, 0, 0), (6, 0.1, 2)), ((0, 4, 0), (6, 4.1, 2)), ((0, 0, 0), (0.1, 4, 2)), ((5.9, 0, 0), (6, 4, 2)),
                                  ((2.0, 1.0, 0), (2.6, 1.4, 1)), ((4.2, 2.6, 0), (4.5, 3.4, 1)))):  # a room, a desk, a cabinet
        _box(ours, f"/Site/B{k}", lo, hi)
    ours.SetDefaultPrim(ours.GetPrimAtPath("/Site"))
    ours.GetRootLayer().Save()
    src = tmp_path / "src"
    (src / "runs" / "r").mkdir(parents=True)
    (src / "site.yaml").write_text(yaml.safe_dump({"name": "room", "robot": {"body": [-0.2, 0.2, -0.15, 0.15], "lidar_height": 0.2},
                                                   "sensors": {"lidar": {"mount": [0.0, 0.0, 0.2, 0, 0, 0]}}}))
    poses = [(100.0 + k, 1.0 + 0.2 * k, 2.0 + 0.03 * k, 0.1 * k) for k in range(20)]
    with (src / "runs" / "r" / "poses.csv").open("w", newline="") as f:
        csv.writer(f).writerows([["t", "x", "y", "yaw"], *poses])
    own = np.arange(-math.pi, math.pi, 0.02)
    at = np.array(poses)
    ranges = lidar.cast(lidar.sections(tmp_path / "ours.usda", 0.2), at[:, 1:3], at[:, 3:4] + own[None, :], 12.0)
    np.savez(src / "runs" / "r" / "scans.npz", t=at[:, 0], angle_min=float(own[0]), angle_step=0.02,
             ranges=np.where(np.isfinite(ranges), ranges, 0.0).astype(np.float32))
    theirs = Usd.Stage.CreateNew(str(tmp_path / "theirs.usda"))  # the same room, 7 m and 3 m off and turned 40 degrees
    UsdGeom.SetStageMetersPerUnit(theirs, 1.0)
    UsdGeom.SetStageUpAxis(theirs, UsdGeom.Tokens.z)
    held = UsdGeom.Xform.Define(theirs, "/World")
    held.AddTransformOp().Set(Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), 40)) * Gf.Matrix4d().SetTranslate(Gf.Vec3d(7, 3, 0)))
    held.GetPrim().GetReferences().AddReference(str(tmp_path / "ours.usda"))
    theirs.GetRootLayer().Save()
    got = any_scene.placed_by_fit(tmp_path / "theirs.usda", Source(src), "r")
    x, y, yaw = got["placed"]
    back = math.radians(-40)  # p on the map = R(-40) (q - (7, 3))
    want = (-(7 * math.cos(back) - 3 * math.sin(back)), -(7 * math.sin(back) + 3 * math.cos(back)), back)
    assert abs(x - want[0]) < 0.05 and abs(y - want[1]) < 0.05 and abs(yaw - want[2]) < 0.01
    assert got["share_of_what_the_robot_found_on_the_scene"] > 0.9 > got["share_turned_otherwise"]


def test_cubes_and_round_shapes_are_cut_as_the_faces_that_stand_for_them(tmp_path):
    stage = Usd.Stage.CreateNew(str(tmp_path / "shapes.usda"))
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    cube = UsdGeom.Cube.Define(stage, "/Wall")
    cube.CreateSizeAttr(1.0)
    cube.AddTranslateOp().Set(Gf.Vec3d(2.0, 0.0, 0.5))
    cube.AddScaleOp().Set(Gf.Vec3f(4.0, 0.2, 1.0))
    post = UsdGeom.Cylinder.Define(stage, "/Post")
    post.CreateRadiusAttr(0.3)
    post.CreateHeightAttr(2.0)
    post.AddTranslateOp().Set(Gf.Vec3d(0.0, 3.0, 1.0))
    ball = UsdGeom.Sphere.Define(stage, "/Ball")
    ball.CreateRadiusAttr(0.5)
    ball.AddTranslateOp().Set(Gf.Vec3d(5.0, 5.0, 0.3))
    stage.GetRootLayer().Save()
    seg = lidar.sections(tmp_path / "shapes.usda", 0.5).reshape(-1, 2)
    wall = seg[np.abs(seg[:, 1]) < 0.2]
    assert wall[:, 0].min() == 0.0 and wall[:, 0].max() == 4.0 and set(np.round(np.abs(wall[:, 1]), 6)) == {0.1}
    round_post = seg[np.hypot(seg[:, 0], seg[:, 1] - 3.0) < 0.4]
    assert len(round_post) == 2 * lidar.ROUND and np.allclose(np.hypot(round_post[:, 0], round_post[:, 1] - 3.0), 0.3)
    round_ball = seg[np.hypot(seg[:, 0] - 5.0, seg[:, 1] - 5.0) < 0.6]
    assert len(round_ball) and np.allclose(np.hypot(round_ball[:, 0] - 5.0, round_ball[:, 1] - 5.0), 0.458, atol=0.02)  # cut 0.2 above its middle
    assert any_scene.says(tmp_path / "shapes.usda")["found"]["shapes_not_meshes"] == 0


def test_a_look_drawn_where_a_collider_stands_is_no_fault_and_one_drawn_where_nothing_collides_is(tmp_path):
    from pxr import UsdSemantics
    stage = Usd.Stage.CreateNew(str(tmp_path / "looks.usda"))
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/Site").GetPrim())
    UsdSemantics.LabelsAPI.Apply(stage.GetPrimAtPath("/Site"), "class").CreateLabelsAttr(["site"])
    _box(stage, "/Site/Collider", (0, 0, 0), (1, 1, 1))
    _box(stage, "/Site/Look", (0.02, 0.02, 0), (0.98, 0.98, 1.2), collider=False)  # drawn where the collider stands
    stage.GetRootLayer().Save()
    assert any_scene.says(tmp_path / "looks.usda")["collision_completeness"]["result"] == "pass"
    _box(stage, "/Site/Ghost", (3, 3, 0), (4, 4, 1), collider=False)  # seen, and a robot would drive through it
    stage.GetRootLayer().Save()
    said = any_scene.says(tmp_path / "looks.usda")
    assert said["collision_completeness"]["result"] == "fail" and said["found"]["drawn_where_nothing_collides"] > 0.3
