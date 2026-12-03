import json

import numpy as np
from PIL import Image
from pxr import Usd, UsdGeom, UsdPhysics, UsdShade

from site_twin import articulated, occupancy, overlap, piece, structure
from site_twin.cells import CELL


def a_look_of_two_parts(folder, name="thing"):
    """A box 0.4 m square and 0.8 m high as a look told into parts: its lower half "foot", its upper half "top"."""
    folder.mkdir(parents=True)
    corners = np.array([(x, y, z) for z in (0.0, 0.4, 0.8) for x, y in ((-0.2, -0.2), (0.2, -0.2), (0.2, 0.2), (-0.2, 0.2))], np.float32)
    faces = np.array([(k + a, k + (a + 1) % 4, k + 4 + (a + 1) % 4) for k in (0, 4) for a in range(4)]
                     + [(k + a, k + 4 + (a + 1) % 4, k + 4 + a) for k in (0, 4) for a in range(4)], np.int32)
    part = (corners[faces].mean(axis=1)[:, 2] > 0.4).astype(np.int8)
    np.savez(folder / f"{name}.npz", points=corners, faces=faces, uvs=np.zeros((len(faces) * 3, 2), np.float32), part=part,
             parts=np.array(["foot", "top"]))
    Image.new("RGB", (8, 8), (90, 60, 30)).save(folder / "cloth.png")
    (folder / f"{name}.json").write_text(json.dumps({
        "foot": {"texture": None, "rgb": [0.9, 0.9, 0.9], "shade": [1, 1, 1], "roughness": 0.2, "metallic": 1.0, "made_of": "metal"},
        "top": {"texture": "cloth.png", "rgb": None, "shade": [0.5, 0.5, 0.5], "roughness": 0.9, "metallic": 0.0, "made_of": "fabric"}}))
    return folder / name, part


def test_a_look_told_into_parts_binds_a_material_to_each_parts_faces(tmp_path):
    look, part = a_look_of_two_parts(tmp_path / "looks" / "thing")
    path = piece.write(tmp_path / "pieces", "chair_x", "chair", 0.4, 0.4, 0.8, look=look)
    stage = Usd.Stage.Open(str(path))
    mesh = stage.GetPrimAtPath("/chair_x/look")
    subsets = {s.GetPrim().GetName(): s for s in UsdGeom.Subset.GetGeomSubsets(UsdGeom.Imageable(mesh), familyName=UsdShade.Tokens.materialBind)}
    assert set(subsets) == {"foot", "top"} and len(subsets["top"].GetIndicesAttr().Get()) == int(part.sum())
    bound = UsdShade.MaterialBindingAPI(subsets["top"].GetPrim()).ComputeBoundMaterial()[0]
    assert bound.GetPath().name == "top" and (path.parent / "textures" / "cloth.png").exists()
    wrap = stage.GetPrimAtPath("/chair_x/Looks/top/colour").GetAttribute("inputs:wrapS").Get()
    assert wrap == "repeat"  # laid at the room's own size, over and over


def test_a_piece_is_of_what_the_site_says_its_class_is_made_of(tmp_path):
    (tmp_path / "looks").mkdir()
    Image.new("RGB", (8, 8), (200, 180, 150)).save(tmp_path / "looks" / "oak.png")
    stuff = {"top": {"texture": "oak.png", "metres": 2.0, "roughness": 0.4}, "legs": {"rgb": [0.9, 0.9, 0.9]}}
    top, leg = (-0.5, -0.3, 0.5, 0.3, 0.7, 0.73), (-0.5, -0.3, -0.45, -0.25, 0.0, 0.7)
    path = piece.write(tmp_path / "pieces", "table_x", "table", 1.0, 0.6, 0.73, parts=[top, leg], stuff=stuff, textures=tmp_path / "looks")
    stage = Usd.Stage.Open(str(path))
    assert (path.parent / "textures" / "oak.png").exists()
    st = np.array(UsdGeom.PrimvarsAPI(stage.GetPrimAtPath("/table_x/body")).GetPrimvar("st").Get())
    assert len(st) == 24 and abs(np.ptp(st[:, 0]) - 0.5) < 1e-6  # the top's metre along is half the texture's two
    assert stage.GetPrimAtPath("/table_x/Looks/plain/Colour").GetAttribute("inputs:file").Get().path == "./textures/oak.png"
    legs = stage.GetPrimAtPath("/table_x/Looks/legs/Surface").GetAttribute("inputs:diffuseColor").Get()
    assert abs(legs[0] - 0.9) < 1e-6


def test_the_buildings_parts_take_what_the_site_says_they_are_made_of(tmp_path):
    wall = [(i, 10) for i in range(40)]
    glass = [(i, 30) for i in range(40)]
    cells = wall + glass + [(i, 60) for i in range(5)]  # and something that is neither
    occ = occupancy.Occupancy(np.array(cells, float) * CELL, np.full(len(cells), CELL), [])
    (tmp_path / "looks").mkdir()
    Image.new("RGB", (8, 8), (180, 180, 170)).save(tmp_path / "looks" / "plank.png")
    (tmp_path / "looks" / "site.json").write_text(json.dumps({
        "wall": {"texture": "plank.png", "normal": "plank.png", "metres": 0.5, "skirting": {"high": 0.08, "rgb": [0.1, 0.1, 0.1]}},
        "glass_wall": {"opacity": 0.1, "frame": {"rail": 0.06, "post": 0.05, "every": 1.0, "rgb": [0, 0, 0]}, "band": {"from": 0.9, "to": 1.4, "opacity": 0.5}},
        "floors": [{"within": [0.0, 0.0, 1.0, 1.0], "texture": "plank.png", "metres": 0.5}]}))
    apart = {"wall": np.array([c in wall for c in cells]), "glass_wall": np.array([c in glass for c in cells])}
    structure.write(occ, tmp_path / "shell.usda", apart)
    stage = Usd.Stage.Open(str(tmp_path / "shell.usda"))

    def boxes(name):
        prim = stage.GetPrimAtPath(f"/Site/Structure/{name}")
        assert prim and not prim.HasAPI(UsdPhysics.CollisionAPI)  # seen with the slab, nothing to meet
        return np.array(UsdGeom.Mesh(prim).GetPointsAttr().Get()).reshape(-1, 8, 3)
    seen = stage.GetPrimAtPath("/Site/Structure/WallSeen")  # each face laid with the paint at its own size, its ends too
    st = np.array(UsdGeom.PrimvarsAPI(seen).GetPrimvar("st").Get()).reshape(-1, 6, 4, 2)
    assert all(np.ptp(face[:, 0]) > 0 and np.ptp(face[:, 1]) > 0 for face in st[0])
    assert abs(np.ptp(st[0][0][:, 0]) - 2.0 / 0.5) < 0.2 and abs(np.ptp(st[0][0][:, 1]) - 2.6 / 0.5) < 1e-6
    assert stage.GetPrimAtPath("/Site/Looks/Wall/Normal").GetAttribute("inputs:sourceColorSpace").Get() == "raw"
    assert stage.GetPrimAtPath("/Site/Looks/Wall/Surface").GetAttribute("inputs:normal").GetConnections()
    skirting = boxes("WallSkirting")
    assert len(skirting) == 1 and abs(skirting[0][:, 2].max() - 0.08) < 1e-6 and np.ptp(skirting[0][:, 0]) > 2.0
    frame = boxes("GlassWallFrame")
    assert len(frame) == 2 + 3  # a rail at its foot and its head; a post at each end and one between, 2 m of glass
    assert abs(boxes("GlassWallBand")[0][:, 2].min() - 0.9) < 1e-6
    assert stage.GetPrimAtPath("/Site/Looks/GlassWall/Surface").GetAttribute("inputs:opacity").Get() < 0.11
    zone = stage.GetPrimAtPath("/Site/Structure/Floor1")
    st = np.array(UsdGeom.PrimvarsAPI(zone).GetPrimvar("st").Get())
    assert not zone.HasAPI(UsdPhysics.CollisionAPI) and abs(st.max() - 2.0) < 1e-6  # a metre of floor, the texture twice


def test_a_look_cut_into_bodies_is_written_as_bodies_and_joints(tmp_path):
    look, part = a_look_of_two_parts(tmp_path / "looks" / "thing")
    np.savez(look.parent / "thing_bodies.npz", body=part, bodies=np.array(["base", "seat"]))
    (look.parent / "thing_bodies.json").write_text(json.dumps({"root": "base", "bodies": {
        "base": {"kg": 3.0, "collides": [{"box": [-0.2, -0.2, 0.0, 0.2, 0.2, 0.4]}]},
        "seat": {"kg": 2.0, "collides": [{"box": [-0.2, -0.2, 0.4, 0.2, 0.2, 0.8]}]},
        "wheel": {"kg": 0.1, "collides": [{"ball": [0.3, 0.0, 0.03, 0.03]}], "at": [0.3, 0.0, 0.03], "turns_freely": True}},
        "joints": [{"name": "turn", "kind": "turn", "of": ["base", "seat"], "at": [0.0, 0.0, 0.4], "axis": [0, 0, 1], "holds": {"damp": 0.1}},
                   {"name": "roll", "kind": "turn", "of": ["base", "wheel"], "at": [0.3, 0.0, 0.03], "axis": [0, 1, 0], "holds": {}},
                   {"name": "rise", "kind": "slide", "of": ["base", "seat"], "at": [0.0, 0.0, 0.4], "axis": [0, 0, 1], "from": 0.0, "to": 0.1,
                    "holds": {"at": 0.0, "stiff": 100.0, "damp": 10.0}}]}))
    path = articulated.write(tmp_path / "pieces" / "_moving", "thing", "chair", look)
    stage = Usd.Stage.Open(str(path))
    bodies = [p for p in stage.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)]
    assert {p.GetName() for p in bodies} == {"base", "seat", "wheel"} and stage.GetPrimAtPath("/thing/base").HasAPI(UsdPhysics.ArticulationRootAPI)
    assert stage.GetPrimAtPath("/thing/Joints/rise").IsA(UsdPhysics.PrismaticJoint) and stage.GetPrimAtPath("/thing/Joints/turn").IsA(UsdPhysics.RevoluteJoint)
    roll = UsdPhysics.RevoluteJoint(stage.GetPrimAtPath("/thing/Joints/roll"))
    assert np.allclose(roll.GetLocalPos0Attr().Get(), (0.3, 0.0, 0.03)) and np.allclose(roll.GetLocalPos1Attr().Get(), (0, 0, 0))  # the wheel's frame is at its own middle
    assert json.loads((path.parent.parent / "bodies.json").read_text())["turn_freely"] == ["wheel"]
    assert stage.GetPrimAtPath("/thing/seat/top") and not stage.GetPrimAtPath("/thing/base/top")  # each body is seen as its own faces


def test_a_piece_at_its_true_size_is_put_the_shortest_way_clear_and_a_tables_legs_there_are_its_feet(tmp_path):
    stage = Usd.Stage.CreateNew(str(tmp_path / "scene.usda"))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)

    def box(path, x0, y0, z0, x1, y1, z1):
        mesh = UsdGeom.Mesh.Define(stage, path)
        mesh.CreatePointsAttr([(x, y, z) for z in (z0, z1) for x, y in ((x0, y0), (x1, y0), (x1, y1), (x0, y1))])
        UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
    box("/Scene/Site/wall", 2.0, -1.0, 0.0, 2.1, 1.0, 1.0)
    box("/Scene/Pieces/table_a/body", 0.0, 0.0, 0.70, 1.0, 1.0, 0.73)  # its top
    box("/Scene/Pieces/table_a/body_1", 0.50, 0.45, 0.0, 0.55, 0.50, 0.70)  # a "leg" where the chair is pushed under it
    box("/Scene/Pieces/chair_b/seat", 0.3, 0.2, 0.3, 0.7, 0.6, 0.45)
    box("/Scene/Pieces/chair_b/back", 0.3, 0.2, 0.5, 0.7, 0.3, 0.95)  # higher than the top, and under it
    stage.GetRootLayer().Save()
    way, feet = overlap.clear(tmp_path / "scene.usda", ["chair_b"], {"table_a"})
    dx, dy = way["chair_b"]
    assert dx == 0.0 and abs(dy + 0.3) < 0.021  # out from under the top the way its back is: 0.3 m, no farther
    assert feet == []  # there it stands on no leg of the table
    way, feet = overlap.clear(tmp_path / "scene.usda", ["chair_b"], set())
    assert way["chair_b"] == [0.0, -0.3] or abs(way["chair_b"][1] + 0.3) < 0.021
