import json

import numpy as np
from PIL import Image
from pxr import Usd, UsdGeom, UsdPhysics

from site_twin import checks, navmap, occupancy, source, structure
from helpers import MapData, a_room_with_a_cabinet


def test_what_stands_free_is_cut_into_candidates_and_the_shell_is_left_out(tmp_path):
    from site_twin import candidates
    occ = np.zeros((80, 80), np.uint8)
    occ[:10, :] = occ[-10:, :] = occ[:, :10] = occ[:, -10:] = 2  # unknown beyond the walls
    occ[10, 10:70] = occ[69, 10:70] = occ[10:70, 10] = occ[10:70, 69] = 1
    occ[11:14, 30:40] = 1  # a cabinet against the wall: lidar does not tell it from the wall
    for r, c in ((30, 30), (30, 38), (38, 30), (38, 38)):  # a chair's four legs, 0.4 m apart: too far to be one
        occ[r, c] = 1
    occ[50:54, 40:52] = 1  # a desk, with what the lidar never saw inside it
    occ[51:53, 41:51] = 2
    m = MapData(map_id="room", png=b"", occupancy=occ, resolution=0.05, origin_x=0.0, origin_y=0.0, version=None)
    navmap.write(m, occupancy.vote(m, []), tmp_path / "nav")
    got, walls = candidates.find(tmp_path)
    assert sorted(c["cells"] for c in got) == [1, 1, 1, 1, 28]
    # the shell is cut into stretches to be judged from photos, the cabinet with the wall it stands against
    assert [w["id"] for w in walls] == [f"w{i:03d}" for i in range(1, len(walls) + 1)]
    # (all of it but the four cells of wall deep behind the cabinet, which face no floor)
    assert sum(w["cells"] for w in walls) == 4 * 60 - 4 + 3 * 10 - 4 and max(w["length"] for w in walls) <= 3.0
    cabinet = next(w for w in walls if [1.775, 3.325] in w["cell_middles"])
    assert [1.775, 3.425] in cabinet["cell_middles"]
    desk = max(got, key=lambda c: c["cells"])
    assert abs(desk["length"] * desk["width"] - 0.6 * 0.2) < 1e-6 and abs(desk["x"] - 2.3) < 1e-6
    assert [c["id"] for c in got] == [f"c{i:03d}" for i in range(1, 6)]


def test_a_candidate_gets_the_photos_that_see_it_from_different_sides_and_none_through_a_wall(tmp_path):
    import math

    from site_twin import candidates, views
    occ = np.zeros((120, 120), np.uint8)
    occ[:10, :] = occ[-10:, :] = occ[:, :10] = occ[:, -10:] = 2
    occ[10, 10:110] = occ[109, 10:110] = occ[10:110, 10] = occ[10:110, 109] = 1
    occ[58:62, 58:62] = 1  # a box in the middle (3 m, 3 m)
    occ[40:80, 80:82] = 1  # a partition east of it, free standing
    m = MapData(map_id="room", png=b"", occupancy=occ, resolution=0.05, origin_x=0.0, origin_y=0.0, version=None)
    navmap.write(m, occupancy.vote(m, []), tmp_path / "nav")
    box = min(candidates.find(tmp_path)[0], key=lambda c: c["cells"])

    def shot(name, x, y, yaw):
        return {"run": "r", "photo": name, "camera": "front", "x": x, "y": y, "yaw": yaw, "path": name}
    shots = [shot("west", 1.0, 3.0, 0.0), shot("west2", 1.2, 3.1, 0.0), shot("south", 3.0, 1.0, math.pi / 2),
             shot("away", 1.0, 3.0, math.pi), shot("behind_the_partition", 5.0, 3.0, math.pi),
             shot("too_near", 2.6, 3.0, 0.0)]
    got = [v["photo"] for v in views.choose(box, shots, views.Floor(tmp_path))]
    assert got[:2] == ["west", "south"] and set(got) == {"west", "south", "west2"}
    lit = [v["photo"] for v in views.choose(box, shots, views.Floor(tmp_path), lambda path: 0.0 if path == "west" else 255.0)]
    assert set(lit) == {"west2", "south"}  # a photo too dark is passed over
    # ...and one by the robot's lamp comes after those taken in the light, however well placed
    dim = [v["photo"] for v in views.choose(box, shots, views.Floor(tmp_path), lambda path: 30.0 if path == "west" else 255.0)]
    assert set(dim[:2]) == {"west2", "south"} and dim[2] == "west"
    # a stretch of wall round a corner: its middle lies behind it, among what the lidar saw through it
    floor = views.Floor(tmp_path)
    corner = {"x": 4.5, "y": 2.2, "cell_middles": [(4.025, 2.0 + 0.05 * i + 0.025) for i in range(8)]}
    own = {floor.cell(x, y) for x, y in corner["cell_middles"]}
    assert floor.clear((3.0, 2.2), (4.5, 2.2), own)  # the line ends at the stretch, whatever lies beyond (the partition)
    assert not floor.clear((3.0, 3.0), (4.5, 3.0), own)  # ...and one that misses it is stopped by the partition


def test_the_footprint_is_drawn_where_the_camera_sees_the_floor():
    from site_twin import views
    cam = {"width": 1280, "height": 720, "K": [500, 0, 640, 0, 500, 360, 0, 0, 1], "D": [0, 0, 0, 0, 0],
           "z": 0.1, "pitch": 0.0, "roll": 0.0}
    shot = {"x": 1.0, "y": 1.0, "yaw": np.pi / 2}  # looking along +y
    uv = views.pixels(cam, shot, np.array([(1.0, 3.0), (0.0, 3.0), (1.0, 0.0)]))
    assert np.allclose(uv[0], (640, 360 + 500 * 0.1 / 2))  # straight ahead, 2 m off: below the middle by its height
    assert np.allclose(uv[1], (640 - 500 * 1.0 / 2, 385))  # 1 m to the left
    assert np.isnan(uv[2]).all()  # behind the camera


def test_a_depth_cloud_tells_how_high_a_candidate_stands_and_where_it_has_anything(tmp_path):
    from site_twin import cloud
    rng = np.random.default_rng(0)
    top = np.column_stack((rng.uniform(1.0, 2.0, 4000), rng.uniform(1.0, 1.6, 4000), rng.uniform(0.70, 0.74, 4000)))
    leg = np.column_stack((rng.uniform(1.0, 1.04, 60), rng.uniform(1.0, 1.04, 60), rng.uniform(0.0, 0.7, 60)))
    wall = np.column_stack((rng.uniform(3.0, 3.1, 200), rng.uniform(0.0, 2.0, 200), rng.uniform(0.0, 1.99, 200)))
    ceiling = np.column_stack((rng.uniform(0.0, 3.0, 300), rng.uniform(0.0, 2.0, 300), rng.uniform(2.3, 2.5, 300)))
    pts = np.vstack((top, leg, wall, ceiling)).astype("<f4")
    head = (f"ply\nformat binary_little_endian 1.0\nelement vertex {len(pts)}\n"
            "property float x\nproperty float y\nproperty float z\nend_header\n").encode()
    (tmp_path / "tof_points.ply").write_bytes(head + pts.tobytes())
    got = source.read_ply(tmp_path / "tof_points.ply")
    got = got[got[:, 2] < cloud.TOP_M]
    assert got.shape == (4260, 3)  # the ceiling is left out
    desk = cloud.profile(got, {"x": 1.5, "y": 1.3, "length": 1.0, "width": 0.6, "yaw": 0.0})
    assert desk["points"] == 4060 and desk["enough"] and desk["height_m"] == 0.8  # to the band its top lies in
    assert desk["bands"][7] >= 4000 and sum(desk["bands"][8:]) == 0  # its top, and nothing above
    tops = cloud.cell_heights(np.vstack((got, [(1.52, 1.32, 1.9)])), (40, 80), 0.05, 0.0, 0.0)
    assert 0.70 <= tops[40 - 1 - 26, 30] <= 0.74  # the desk's top over (1.52, 1.32), though one stray point is higher
    assert np.isnan(tops[0, 79])  # nothing fell there
    nothing = cloud.profile(got, {"x": 5.0, "y": 5.0, "length": 0.5, "width": 0.5, "yaw": 0.0})
    assert nothing == {"points": 0, "enough": False, "height_m": None, "bands": [0] * 20}


def test_a_piece_is_an_asset_of_its_own_with_a_body_a_mass_labels_and_its_picture(tmp_path):
    from pxr import UsdPhysics, UsdSemantics

    from site_twin import piece
    path = piece.write(tmp_path, "chair_c001", "chair", 0.5, 0.6, 0.9)
    assert path == tmp_path / "chair_c001" / "usd" / "chair_c001.usda"
    assert (path.parent / ".thumbs" / "256x256" / "chair_c001.usda.png").exists()
    stage = Usd.Stage.Open(str(path))
    root = stage.GetDefaultPrim()
    assert root.HasAPI(UsdPhysics.RigidBodyAPI) and abs(UsdPhysics.MassAPI(root).GetMassAttr().Get() - 6.75) < 1e-6
    assert list(UsdSemantics.LabelsAPI(root, "class").GetLabelsAttr().Get()) == ["chair"]
    assert list(UsdSemantics.LabelsAPI(root, "wikidata_qcode").GetLabelsAttr().Get()) == ["Q15026"]
    body = UsdGeom.Mesh(stage.GetPrimAtPath("/chair_c001/body"))
    lo, hi = body.GetExtentAttr().Get()
    assert np.allclose(lo, (-0.25, -0.3, 0.0)) and np.allclose(hi, (0.25, 0.3, 0.9))  # on the floor, round its middle
    meta = stage.GetRootLayer().customLayerData["SimReady_Metadata"]
    assert meta["qcode"] == "Q15026" and meta["rigid_body_count"] == 1 and abs(meta["mass"] - 6.75) < 1e-6


def test_a_scene_holds_each_piece_as_its_own_asset_and_a_move_puts_it_elsewhere_on_the_map_too(tmp_path):
    from site_twin import candidates, inventory, scene
    occ = np.zeros((80, 80), np.uint8)
    occ[:10, :] = occ[-10:, :] = occ[:, :10] = occ[:, -10:] = 2
    occ[10, 10:70] = occ[69, 10:70] = occ[10:70, 10] = occ[10:70, 69] = 1
    occ[30:38, 30:38] = 1  # a cabinet standing free, 0.4 m square, its middle at (1.7, 2.3)
    occ[50:52, 50:52] = 1  # and something nobody judged
    m = MapData(map_id="room", png=b"", occupancy=occ, resolution=0.05, origin_x=0.0, origin_y=0.0, version=None)
    o = occupancy.vote(m, [])
    structure.write(o, tmp_path / "structure.usda")
    navmap.write(m, o, tmp_path / "nav")
    candidates.write(tmp_path)
    found = json.loads((tmp_path / "candidates.json").read_text())["candidates"]
    big = max(found, key=lambda c: c["cells"])["id"]
    (tmp_path / "judgments.json").write_text(json.dumps({"candidates": {big: {"what": ["cabinet"], "sure": "high"}}}))
    (tmp_path / "cloud.json").write_text(json.dumps({"candidates": {big: {"enough": True, "height_m": 1.2}}}))
    got = inventory.pieces(tmp_path)
    assert got == {"pieces": 1, "left_in_the_structure": 1, "boxes_moved_out_of_the_structure": 64}
    name = f"cabinet_{big}"
    assert (tmp_path / "pieces" / name / "usd" / f"{name}.usda").exists()
    assert len(inventory.standing(tmp_path).sides) - 64 == len(
        UsdGeom.Mesh(Usd.Stage.Open(str(tmp_path / "shell.usda")).GetPrimAtPath("/Site/Structure/Standing")).GetPointsAttr().Get()) // 8

    def occupied(scene_name, x, y):
        pgm = np.array(Image.open(tmp_path / "scenes" / scene_name / "nav" / "map.pgm"))
        return pgm[pgm.shape[0] - 1 - int(y / 0.05), int(x / 0.05)] == navmap.OCCUPIED
    scene.assemble(tmp_path, "as_found", [])
    stage = Usd.Stage.Open(str(tmp_path / "scenes" / "as_found" / "scene.usda"))
    at = UsdGeom.Xformable(stage.GetPrimAtPath(f"/Scene/Pieces/{name}")).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    assert np.allclose(at.ExtractTranslation(), (1.7, 2.3, 0.0), atol=1e-6)
    assert stage.GetPrimAtPath(f"/Scene/Pieces/{name}/body").IsValid() and stage.GetPrimAtPath("/Scene/Site/Structure/Floor").IsValid()
    assert occupied("as_found", 1.7, 2.3) and not occupied("as_found", 1.0, 1.0)
    moved = scene.assemble(tmp_path, "moved", [{"piece": name, "to": [1.0, 1.0, 0.0]}])
    assert moved["moved"] == 1 and occupied("moved", 1.0, 1.0) and not occupied("moved", 1.7, 2.3)
    gone = scene.assemble(tmp_path, "gone", [{"piece": name, "remove": True}])
    assert gone["taken_out"] == 1 and not occupied("gone", 1.7, 2.3)
    assert not Usd.Stage.Open(str(tmp_path / "scenes" / "gone" / "scene.usda")).GetPrimAtPath(f"/Scene/Pieces/{name}").IsValid()
    result = tmp_path / "rest.json"
    result.write_text(json.dumps({"seconds": 30.0, "count": 1, "moved_max_m": 0.004, "leaned_max_deg": 0.1, "errors": 0}))
    assert scene.rest(tmp_path, "as_found", result)["result"] == "pass"
    result.write_text(json.dumps({"seconds": 30.0, "count": 1, "moved_max_m": 1.0, "leaned_max_deg": 90.0, "errors": 0}))
    assert scene.rest(tmp_path, "moved", result)["result"] == "fail"
    assert json.loads((tmp_path / "scenes" / "moved" / "scene.json").read_text())["rest"]["moved_max_m"] == 1.0


def test_the_full_grade_waits_for_the_rest_test_and_the_approval_and_fails_a_piece_nobody_sees(tmp_path):
    from site_twin import scene
    name = a_room_with_a_cabinet(tmp_path)
    got = checks.full(tmp_path, "as_found")
    assert got["object_separability"]["result"] == "pass" and got["object_separability"]["found"]["kinds"] == {"cabinet": 1}
    assert got["semantic_labeling"]["result"] == got["reconfigurability"]["result"] == got["visual_completeness"]["result"] == "pass"
    assert got["semantic_labeling"]["found"]["classes"] == {"structure": 1, "floor": 1, "cabinet": 1}
    assert got["physical_plausibility"]["result"] == "pending" and not got["physical_plausibility"]["found"]["lacking"]  # all it lacks is the rest test
    assert got["geometric_accuracy"]["result"] == "pending"
    assert checks.grade({"format_conformance": {"result": "pass"}, **got}) == "navigation"
    (tmp_path / "rest.json").write_text(json.dumps({"seconds": 30.0, "count": 1, "moved_max_m": 0.001,
                                                    "leaned_max_deg": 0.1, "errors": 0}))
    scene.rest(tmp_path, "as_found", tmp_path / "rest.json")
    assert checks.full(tmp_path, "as_found")["physical_plausibility"]["result"] == "pass"
    assert checks.grade({k: {"result": "pass"} for k in ("format_conformance", "collision_completeness", "scene_fidelity", "object_separability", "geometric_accuracy")}) == "full"
    assert checks.grade({"format_conformance": {"result": "fail"}, "object_separability": {"result": "pass"}}) is None

    asset = tmp_path / "pieces" / name / "usd" / f"{name}.usda"
    stage = Usd.Stage.Open(str(asset))
    UsdGeom.Imageable(stage.GetPrimAtPath(f"/{name}/body")).MakeInvisible()
    stage.GetRootLayer().Save()
    assert checks.full(tmp_path, "as_found")["visual_completeness"] == {"result": "fail", "pending": [], "found": {
        "looks": {"box": 1}, "unseen": [f"/Scene/Pieces/{name}/body"]}}


def test_the_report_says_each_condition_in_words_and_shows_the_pieces(tmp_path):
    from site_twin import report
    name = a_room_with_a_cabinet(tmp_path)
    manifest = {"spec": "0.1", "site": "room", "grade": "navigation", "built": "2026-11-20T12:00:00+0800",
                "map_id": "room", "runs": ["r1"],
                "checks": {"format_conformance": {"result": "pass", "found": {"metres_per_unit": 1.0, "up_axis": "Z"}},
                           **checks.full(tmp_path, "as_found")}}
    (tmp_path / "site.json").write_text(json.dumps(manifest))
    page = report.write(tmp_path).read_text(encoding="utf-8")
    assert "等級：導航級" in page and "物理合理性 還沒做完" in page and "這份場景還沒跑靜置測試" in page
    assert name in page and "櫃子" in page and f"pieces/{name}/usd/.thumbs/256x256/{name}.usda.png" in page
    assert "→" not in page


def test_a_piece_is_measured_against_where_another_run_finds_it():
    from site_twin import measure
    p = {"name": "cabinet_c001", "x": 1.7, "y": 2.3, "yaw": 0.0, "length": 0.4, "width": 0.4}
    grid = np.array([(x, y) for x in np.arange(1.025, 2.4, 0.05) for y in np.arange(1.625, 3.0, 0.05)])

    def square(x0, y0, side):
        return grid[(grid[:, 0] > x0) & (grid[:, 0] < x0 + side) & (grid[:, 1] > y0) & (grid[:, 1] < y0 + side)]
    same = measure.piece(p, square(1.5, 2.1, 0.4), grid)
    assert same["found"] == "there" and same["place_m"] < 1e-6 and same["size_m"] < 1e-6
    pushed = measure.piece(p, square(1.6, 2.1, 0.4), grid)  # 10 cm along x
    assert abs(pushed["place_m"] - 0.1) < 1e-6 and pushed["size_m"] < 1e-6
    assert measure.piece(p, square(1.5, 2.1, 0.4), grid[:20]) == {"found": "not seen"}
    assert measure.piece(p, grid[:0], grid) == {"found": "nothing stands there"}
    # measured by more than one run: the first, unless it finds the piece off and a later one does not
    off = {"found": "there", "place_m": 0.13, "size_m": 0.09, "run": "a"}
    fine = {"found": "there", "place_m": 0.03, "size_m": 0.06, "run": "b"}
    assert measure.judged([off, fine], (0.11, 0.18)) == {**fine, "by_other_runs": [off]}
    assert measure.judged([fine, off], (0.11, 0.18)) == {**fine, "by_other_runs": [off]}
    assert measure.judged([off, fine], (0.05, 0.05)) == {**off, "by_other_runs": [fine]}
    assert measure.judged([off], (0.05, 0.05)) == off


def test_a_chair_stands_on_its_feet_as_the_lidar_found_them_and_is_measured_where_it_was_put():
    """The office's chair_s70_87: its seat seen at the north edge of its feet, its base put there 18 cm out into the
    aisle, and measured by its feet alone it passed while a route touched it (2026-12-04)."""
    from site_twin import inventory, measure
    feet = [(1.3 + 0.3 * np.cos(a), 1.82 + 0.3 * np.sin(a)) for a in np.linspace(0, 2 * np.pi, 6, endpoint=False)]  # six casters
    assert np.allclose(inventory.on_its_feet(feet, (1.3, 2.0)), (1.3, 1.82), atol=1e-3)
    assert inventory.on_its_feet(feet[:2], (1.3, 2.0)) == (1.3, 2.0)  # hardly any found: where its seat was seen
    chair = {"name": "chair_a", "kind": "chair", "x": 1.3, "y": 2.0, "yaw": 0.0, "length": 0.48, "width": 0.48,
             "stands_on_legs": True, "cells": feet}
    assert (measure.lidar_sees(chair)["x"], measure.lidar_sees(chair)["y"]) == (1.3, 2.0)  # where it was put, not its feet
    grid = np.array([(x, y) for x in np.arange(0.525, 2.1, 0.05) for y in np.arange(1.025, 2.8, 0.05)])
    found = grid[np.hypot(grid[:, 0] - 1.3, grid[:, 1] - 1.82) <= 0.3]
    assert abs(measure.piece(chair, found, grid)["place_m"] - 0.18) < 0.03
    table = {**chair, "kind": "table"}  # a table's legs are made where they were found: measured there
    assert abs(measure.lidar_sees(table)["y"] - 1.82) < 1e-3


def test_a_cell_counts_for_the_piece_nearest_it_and_not_for_a_wall(tmp_path):
    from site_twin import measure, navmap
    from PIL import Image
    a = {"name": "chair_a", "x": 1.0, "y": 1.0, "yaw": 0.0, "length": 0.4, "width": 0.4}
    b = {**a, "name": "chair_b", "x": 1.5, "y": 1.0}  # 10 cm between them: each within ROUND_M of the other
    xy = np.array([(0.825, 1.0), (1.175, 1.0), (1.325, 1.0), (1.675, 1.0), (1.0, 1.275)])
    assert list(measure.nearest([a, b], xy)) == [0, 0, 1, 1, 0]
    pgm = np.full((40, 40), navmap.FREE, np.uint8)
    pgm[39 - 25, 16:24] = navmap.OCCUPIED  # a wall along y = 1.275, behind chair a
    pgm[39 - 20, 20] = navmap.OCCUPIED  # and a cell of the chair itself
    Image.fromarray(pgm).save(tmp_path / "map.pgm")
    (tmp_path / "map.yaml").write_text("resolution: 0.05\norigin: [0.0, 0.0, 0.0]\n", encoding="utf-8")
    assert list(measure.of_structure(measure.structure(tmp_path, [a, b]), xy)) == [False, False, False, False, True]


def test_a_piece_found_elsewhere_fails_the_full_grade(tmp_path):
    name = a_room_with_a_cabinet(tmp_path)
    assert checks.full(tmp_path, "as_found")["geometric_accuracy"]["result"] == "pending"
    (tmp_path / "measured.json").write_text(json.dumps({"runs": ["later"], "max_m": 0.05, "pieces": {
        name: {"found": "there", "run": "later", "place_m": 0.02, "size_m": 0.0}}}))
    near = checks.full(tmp_path, "as_found")["geometric_accuracy"]
    assert near["result"] == "pending" and near["pending"] == ["the user's approval"]
    checks.approve(tmp_path, "2026-11-22")  # the approval holds for these pieces and this measurement
    given = checks.full(tmp_path, "as_found")["geometric_accuracy"]
    assert given["result"] == "pass" and given["found"]["approved"] == "2026-11-22"
    listed = json.loads((tmp_path / "pieces.json").read_text())  # a wall judged since: no piece changed, it holds
    (tmp_path / "pieces.json").write_text(json.dumps({**listed, "walls_not_judged": ["w001"]}))
    assert checks.full(tmp_path, "as_found")["geometric_accuracy"]["result"] == "pass"
    (tmp_path / "measured.json").write_text(json.dumps({"runs": ["later"], "max_m": 0.05, "pieces": {
        name: {"found": "there", "run": "later", "place_m": 0.25, "size_m": 0.0}}}))
    assert checks.full(tmp_path, "as_found")["geometric_accuracy"]["result"] == "fail"
    (tmp_path / "measured.json").write_text(json.dumps({"runs": ["later"], "max_m": 0.05, "pieces": {
        name: {"found": "there", "run": "later", "place_m": 0.03, "size_m": 0.0}}}))
    again = checks.full(tmp_path, "as_found")["geometric_accuracy"]  # measured again: the approval was of the earlier measurement
    assert again["result"] == "pending" and "earlier build" in again["pending"][0]
    (tmp_path / "approved.json").unlink()
    (tmp_path / "measured.json").write_text(json.dumps({"runs": ["later"], "max_m": 0.05, "pieces": {  # a chair's limits
        name: {"found": "there", "run": "later", "place_m": 0.1, "size_m": 0.15, "max_place_m": 0.11, "max_size_m": 0.18}}}))
    assert checks.full(tmp_path, "as_found")["geometric_accuracy"]["result"] == "pending"
    (tmp_path / "measured.json").write_text(json.dumps({"runs": ["later"], "max_m": 0.05, "pieces": {
        name: {"found": "there", "run": "later", "place_m": 0.25, "size_m": 0.0, "beside_structure": True}}}))
    by_the_wall = checks.full(tmp_path, "as_found")["geometric_accuracy"]  # against the structure: only known to stand there
    assert by_the_wall["result"] == "pending" and by_the_wall["found"]["only_seen_there"] == [name]


def test_a_table_top_is_found_where_the_cloud_is_level_at_table_height_with_little_beneath():
    from site_twin import cloud
    rng = np.random.default_rng(0)

    def slab(x0, x1, y0, y1, z0, z1, n):
        return np.column_stack((rng.uniform(x0, x1, n), rng.uniform(y0, y1, n), rng.uniform(z0, z1, n)))
    table = slab(1.0, 2.2, 1.0, 1.6, 0.70, 0.73, 6000)  # its underside, 1.2 m by 0.6 m
    legs = slab(1.0, 1.05, 1.0, 1.05, 0.0, 0.7, 60)
    wall = slab(3.0, 3.1, 0.5, 3.5, 0.0, 2.0, 20000)  # points at every height: no table
    streak = slab(0.5, 0.55, 2.0, 3.5, 0.6, 0.9, 2000)  # one cell wide: no table
    tops = cloud.surfaces(np.vstack((table, legs, wall, streak)), (80, 80), 0.05, 0.0, 0.0)
    assert len(tops) == 1
    t = tops[0]
    assert t["id"] == "t16_13" and abs(t["x"] - 1.6) < 0.03 and abs(t["y"] - 1.3) < 0.03
    assert sorted((round(t["length"], 1), round(t["width"], 1))) == [0.6, 1.2] and abs(t["height_m"] - 0.745) < 0.02
    assert t["fill"] > 0.9
    # two captures, each seeing the half of the top the chairs left open, the other half over a chair: one top
    west, east = slab(1.0, 1.7, 1.0, 1.6, 0.70, 0.73, 4000), slab(1.5, 2.2, 1.0, 1.6, 0.70, 0.73, 4000)
    chair_east, chair_west = slab(1.8, 2.2, 1.0, 1.6, 0.15, 0.45, 4000), slab(1.0, 1.4, 1.0, 1.6, 0.15, 0.45, 4000)
    both = cloud.surfaces_of([np.vstack((west, chair_east)), np.vstack((east, chair_west))], (80, 80), 0.05, 0.0, 0.0)
    assert len(both) == 1 and sorted((round(both[0]["length"], 1), round(both[0]["width"], 1))) == [0.6, 1.2]
    assert not cloud.surfaces(np.vstack((west, chair_east, east, chair_west)), (80, 80), 0.05, 0.0, 0.0)  # together: none


def test_a_table_is_a_piece_of_its_top_on_the_legs_the_lidar_found_and_the_map_keeps_only_the_legs(tmp_path):
    from site_twin import candidates, inventory, scene
    occ = np.zeros((80, 80), np.uint8)
    occ[:10, :] = occ[-10:, :] = occ[:, :10] = occ[:, -10:] = 2
    occ[10, 10:70] = occ[69, 10:70] = occ[10:70, 10] = occ[10:70, 69] = 1
    for r, c in ((30, 30), (30, 49), (41, 30), (41, 49)):  # four legs, 1 m by 0.6 m apart
        occ[r, c] = 1
    m = MapData(map_id="room", png=b"", occupancy=occ, resolution=0.05, origin_x=0.0, origin_y=0.0, version=None)
    o = occupancy.vote(m, [])
    structure.write(o, tmp_path / "structure.usda")
    navmap.write(m, o, tmp_path / "nav")
    candidates.write(tmp_path)
    assert len(json.loads((tmp_path / "candidates.json").read_text())["candidates"]) == 4  # the lidar: four things
    top = [[round(0.05 * (c + 0.5), 3), round(0.05 * (80 - 1 - r + 0.5), 3)] for r in range(30, 42) for c in range(30, 50)
           if (r, c) != (35, 40)]  # the top over them as the cloud shows it, with a hole the camera missed
    (tmp_path / "surfaces.json").write_text(json.dumps({"surfaces": [{"id": "t001", "height_m": 0.75, "area_m2": 0.6,
                                                                     "cell_middles": top}]}))
    (tmp_path / "judgments.json").write_text(json.dumps({"candidates": {"t001": {"what": ["table"], "sure": "high"}}}))
    (tmp_path / "cloud.json").write_text(json.dumps({"candidates": {}}))
    assert inventory.pieces(tmp_path) == {"pieces": 1, "left_in_the_structure": 0, "boxes_moved_out_of_the_structure": 4}
    p = json.loads((tmp_path / "pieces.json").read_text())["pieces"][0]
    assert p["name"] == "table_t001" and p["stands_on_legs"] and len(p["cells"]) == 4
    assert (p["x"], p["y"], p["length"], p["width"], p["height"]) == (2.0, 2.2, 1.0, 0.6, 0.75)
    def seen_legs():
        stage = Usd.Stage.Open(str(tmp_path / p["asset"]))
        return [q for q in stage.GetPrimAtPath("/table_t001").GetChildren() if q.GetName().startswith("seen")]
    as_found = len(seen_legs())
    # where the site says its tables stand on a frame at each end, that is what is seen of the legs: two posts and
    # a bar under the top, at either end of a top a metre long
    (tmp_path / "looks").mkdir()
    (tmp_path / "looks" / "site.json").write_text(json.dumps({"kinds": {"table": {"legs": {"at": "ends"}}}}))
    assert inventory.pieces(tmp_path)["pieces"] == 1 and len(seen_legs()) == 6 != as_found
    (tmp_path / "looks" / "site.json").unlink()
    inventory.pieces(tmp_path)
    stage = Usd.Stage.Open(str(tmp_path / p["asset"]))
    boxes = {x.GetName(): np.array(UsdGeom.Mesh(x).GetExtentAttr().Get()) for x in stage.Traverse() if x.IsA(UsdGeom.Mesh)}
    tops = [b for b in boxes.values() if b[0][2] > 0.7]  # its top collides and is seen, the one mesh
    assert len(tops) == 1 and np.allclose(tops[0], [(-0.5, -0.3, 0.72), (0.5, 0.3, 0.75)], atol=1e-6)  # the hole closed
    legs = [stage.GetPrimAtPath(f"/table_t001/{n}") for n, b in boxes.items() if b[0][2] == 0.0]  # a leg for each
    assert len(legs) == 4 and all(abs(boxes[x.GetName()][1][2] - 0.72) < 1e-6 for x in legs)  # cluster of cells: here
    assert all(x.HasAPI(UsdPhysics.CollisionAPI) and not UsdGeom.Imageable(x).GetPurposeAttr().HasAuthoredValue()
               for x in legs)  # a cell each, so what collides is what is seen, the one mesh

    def occupied(name, x, y):
        pgm = np.array(Image.open(tmp_path / "scenes" / name / "nav" / "map.pgm"))
        return pgm[pgm.shape[0] - 1 - int(y / 0.05), int(x / 0.05)] == navmap.OCCUPIED
    scene.assemble(tmp_path, "as_found", [])
    assert occupied("as_found", 1.52, 2.47) and not occupied("as_found", 2.0, 2.2)  # a leg, and under the top
    scene.assemble(tmp_path, "moved", [{"piece": "table_t001", "to": [2.5, 1.2, 0.0]}])
    assert occupied("moved", 2.02, 1.47) and not occupied("moved", 1.52, 2.47) and not occupied("moved", 2.5, 1.2)


def test_seats_are_found_under_table_height_and_a_row_of_chairs_is_cut_into_its_seats():
    from site_twin import cloud
    rng = np.random.default_rng(1)

    def slab(x0, x1, y0, y1, z0, z1, n):
        return np.column_stack((rng.uniform(x0, x1, n), rng.uniform(y0, y1, n), rng.uniform(z0, z1, n)))
    one = slab(1.0, 1.6, 1.0, 1.6, 0.36, 0.46, 4000)  # a seat's underside as the cloud shows it, 0.6 m square
    row = slab(2.0, 3.8, 2.5, 3.1, 0.36, 0.46, 12000)  # three chairs side by side
    panel = slab(0.5, 2.0, 3.5, 3.7, 0.30, 0.70, 6000)  # a desk's front panel: narrow
    got = cloud.seats(np.vstack((one, row, panel)), (80, 80), 0.05, 0.0, 0.0)
    assert [s["id"] for s in got] == ["s23_28", "s29_28", "s35_28", "s13_13"]
    assert all(s["length"] == s["width"] == 0.6 and 0.36 < s["height_m"] < 0.46 for s in got)


def test_a_seat_is_a_chair_in_parts_facing_its_table_with_what_the_lidar_found_beneath_as_its_feet(tmp_path):
    from site_twin import candidates, inventory
    occ = np.zeros((80, 80), np.uint8)
    occ[:10, :] = occ[-10:, :] = occ[:, :10] = occ[:, -10:] = 2
    occ[10, 10:70] = occ[69, 10:70] = occ[10:70, 10] = occ[10:70, 69] = 1
    occ[39, 25] = occ[41, 27] = 1  # two casters the lidar found, round (1.3, 2.0)
    legs = [(35, 35), (35, 52), (44, 35), (44, 52)]  # the table's, under its top's corners
    for r, c in legs:
        occ[r, c] = 1
    m = MapData(map_id="room", png=b"", occupancy=occ, resolution=0.05, origin_x=0.0, origin_y=0.0, version=None)
    o = occupancy.vote(m, [])
    structure.write(o, tmp_path / "structure.usda")
    navmap.write(m, o, tmp_path / "nav")
    candidates.write(tmp_path)
    top = [[round(0.05 * (c + 0.5), 3), round(0.05 * (80 - 1 - r + 0.5), 3)] for r in range(34, 46) for c in range(34, 54)]
    (tmp_path / "surfaces.json").write_text(json.dumps({
        "surfaces": [{"id": "t22_20", "height_m": 0.75, "area_m2": 0.6, "cell_middles": top}],  # a table east of it
        "seats": [{"id": "s13_20", "x": 1.3, "y": 2.0, "yaw": 0.0, "height_m": 0.40, "cell_middles": [[1.3, 2.0]]}]}))
    bare = [[round(0.05 * (c + 0.5), 3), round(0.05 * (80 - 1 - r + 0.5), 3)] for r in range(14, 22) for c in range(58, 67)]
    (tmp_path / "surfaces.json").write_text(json.dumps({
        "surfaces": [{"id": "t22_20", "height_m": 0.75, "area_m2": 0.6, "cell_middles": top},
                     {"id": "t31_31", "height_m": 0.75, "area_m2": 0.18, "cell_middles": bare}],  # one with no legs found
        "seats": [{"id": "s13_20", "x": 1.3, "y": 2.0, "yaw": 0.0, "height_m": 0.40, "cell_middles": [[1.3, 2.0]]}]}))
    (tmp_path / "judgments.json").write_text(json.dumps({"candidates": {  # judged by where they stand
        "t-a": {"what": ["table"], "at": top[0]}, "t-b": {"what": ["table"], "at": bare[0]}, "seats": {"what": ["chair"]}}}))
    (tmp_path / "cloud.json").write_text(json.dumps({"candidates": {}}))
    assert inventory.pieces(tmp_path)["pieces"] == 2
    assert json.loads((tmp_path / "pieces.json").read_text())["left_in_the_structure"]["t31_31"] == \
        "the lidar found too few legs to hold its top up"
    chair = next(p for p in json.loads((tmp_path / "pieces.json").read_text())["pieces"] if p["kind"] == "chair")
    assert chair["name"] == "chair_s13_20" and len(chair["cells"]) == 2 and chair["height"] == 0.97
    assert (chair["x"], chair["y"]) == (1.3, 2.0) == tuple(chair["seat_seen_at"])  # two casters: too few to stand it on
    assert abs(abs(chair["yaw"]) - np.pi) < 0.05  # its back to the west, away from the table
    stage = Usd.Stage.Open(str(tmp_path / chair["asset"]))
    boxes = sorted((np.array(UsdGeom.Mesh(x).GetExtentAttr().Get()) for x in stage.Traverse() if x.IsA(UsdGeom.Mesh)),
                   key=lambda b: b[0][2])
    assert [round(float(b[0][2]), 2) for b in boxes] == [0.0, 0.06, 0.40, 0.47]  # base, column, seat, back
    assert np.allclose(boxes[2], [(-0.24, -0.24, 0.40), (0.24, 0.24, 0.47)], atol=1e-6)


def test_a_piece_with_a_look_is_drawn_as_that_and_its_boxes_only_collide(tmp_path):
    from pxr import UsdPhysics, UsdShade

    from site_twin import piece
    (tmp_path / "looks").mkdir()
    np.savez(tmp_path / "looks" / "chair.npz", points=np.array([(0, 0, 0), (0.5, 0, 0), (0, 0.5, 0), (0, 0, 1)], np.float32),
             faces=np.array([(0, 2, 1), (0, 1, 3), (1, 2, 3), (2, 0, 3)], np.int32), uvs=np.zeros((12, 2), np.float32))
    Image.new("RGB", (4, 4), (200, 200, 200)).save(tmp_path / "looks" / "chair.png")
    parts, high = piece.chair_parts(0.40)
    path = piece.write(tmp_path, "chair_a", "chair", 0.48, 0.48, high, parts=parts, kg=14.0, look=tmp_path / "looks" / "chair")
    assert [f.name for f in path.parent.iterdir() if f.suffix.startswith(".usd")] == ["chair_a.usda"]  # the asset alone
    assert (path.parent / "textures" / "chair_a.png").exists()
    stage = Usd.Stage.Open(str(path))
    look = stage.GetPrimAtPath("/chair_a/look")
    assert len(UsdGeom.Mesh(look).GetPointsAttr().Get()) == 4 and len(UsdGeom.Mesh(look).GetNormalsAttr().Get()) == 4
    assert not look.HasAPI(UsdPhysics.CollisionAPI) and UsdGeom.Imageable(look).ComputePurpose() == UsdGeom.Tokens.default_
    assert UsdShade.MaterialBindingAPI(look).ComputeBoundMaterial()[0].GetPath() == "/chair_a/Looks/photo"
    boxes = [p for p in stage.Traverse() if p.HasAPI(UsdPhysics.CollisionAPI)]
    assert len(boxes) == 4 and all(UsdGeom.Imageable(b).ComputePurpose() == UsdGeom.Tokens.guide for b in boxes)


def test_a_candidate_judged_part_of_the_building_stays_in_the_shell_under_its_label(tmp_path):
    from pxr import UsdSemantics
    from site_twin import candidates, inventory
    occ = np.zeros((80, 80), np.uint8)
    occ[:10, :] = occ[-10:, :] = occ[:, :10] = occ[:, -10:] = 2
    occ[10, 10:70] = occ[69, 10:70] = occ[10:70, 10] = occ[10:70, 69] = 1
    occ[30:32, 20:60] = 1  # a glass wall's frame across the room
    occ[50:52, 50:52] = 1  # and something no photo shows
    m = MapData(map_id="room", png=b"", occupancy=occ, resolution=0.05, origin_x=0.0, origin_y=0.0, version=None)
    o = occupancy.vote(m, [])
    structure.write(o, tmp_path / "structure.usda")
    navmap.write(m, o, tmp_path / "nav")
    candidates.write(tmp_path)
    found = json.loads((tmp_path / "candidates.json").read_text())["candidates"]
    big, small = (f(found, key=lambda c: c["cells"])["id"] for f in (max, min))
    (tmp_path / "judgments.json").write_text(json.dumps({"candidates": {big: {"what": ["glass_wall"], "sure": "high"}}}))
    (tmp_path / "cloud.json").write_text(json.dumps({"candidates": {}}))
    (tmp_path / "views.json").write_text(json.dumps({"views": {big: [{"file": "views/a.jpg"}], small: []}}))
    assert inventory.pieces(tmp_path) == {"pieces": 0, "left_in_the_structure": 1, "boxes_moved_out_of_the_structure": 0}
    listed = json.loads((tmp_path / "pieces.json").read_text())
    assert listed["of_the_building"] == {big: "glass_wall"} and listed["left_in_the_structure"] == {small: "no photo of it"}
    stage = Usd.Stage.Open(str(tmp_path / "shell.usda"))
    glass = stage.GetPrimAtPath("/Site/Structure/GlassWall")
    assert list(UsdSemantics.LabelsAPI(glass, "class").GetLabelsAttr().Get()) == ["glass_wall"]
    boxes = lambda p: len(UsdGeom.Mesh(p).GetPointsAttr().Get()) // 8
    assert boxes(glass) == 80 and boxes(glass) + boxes(stage.GetPrimAtPath("/Site/Structure/Standing")) == len(o.sides)


def test_a_table_takes_the_legs_found_just_outside_the_top_the_cloud_saw_and_its_top_reaches_them(tmp_path):
    from site_twin import candidates, inventory
    occ = np.zeros((80, 80), np.uint8)
    occ[:10, :] = occ[-10:, :] = occ[:, :10] = occ[:, -10:] = 2
    occ[10, 10:70] = occ[69, 10:70] = occ[10:70, 10] = occ[10:70, 69] = 1
    for r, c in ((30, 30), (30, 49), (41, 30), (41, 49)):  # four legs, 1 m by 0.6 m apart
        occ[r, c] = 1
    occ[20, 30] = 1  # and something further off, half a metre from the table
    m = MapData(map_id="room", png=b"", occupancy=occ, resolution=0.05, origin_x=0.0, origin_y=0.0, version=None)
    o = occupancy.vote(m, [])
    structure.write(o, tmp_path / "structure.usda")
    navmap.write(m, o, tmp_path / "nav")
    candidates.write(tmp_path)
    found = json.loads((tmp_path / "candidates.json").read_text())["candidates"]
    top = [[round(0.05 * (c + 0.5), 3), round(0.05 * (80 - 1 - r + 0.5), 3)] for r in range(30, 42) for c in range(34, 50)]
    (tmp_path / "surfaces.json").write_text(json.dumps({"surfaces": [{"id": "t001", "height_m": 0.75, "area_m2": 0.48,
                                                                     "cell_middles": top}]}))  # the cloud lost the west rim
    judged = {c["id"]: {"what": ["table"], "sure": "medium"} for c in found}
    (tmp_path / "judgments.json").write_text(json.dumps({"candidates": {**judged, "t001": {"what": ["table"], "sure": "high"}}}))
    (tmp_path / "cloud.json").write_text(json.dumps({"candidates": {}}))
    assert inventory.pieces(tmp_path) == {"pieces": 1, "left_in_the_structure": 1, "boxes_moved_out_of_the_structure": 4}
    p = json.loads((tmp_path / "pieces.json").read_text())["pieces"][0]
    assert len(p["cells"]) == 4 and (p["x"], p["length"], p["width"]) == (2.0, 1.0, 0.6)  # the top out to its west legs


def test_the_full_grade_is_asked_only_of_the_area_the_judgments_name(tmp_path):
    from site_twin import candidates, inventory
    occ = np.zeros((80, 80), np.uint8)
    occ[:10, :] = occ[-10:, :] = occ[:, :10] = occ[:, -10:] = 2
    occ[10, 10:70] = occ[69, 10:70] = occ[10:70, 10] = occ[10:70, 69] = 1
    occ[30:38, 20:28] = occ[30:38, 50:58] = 1  # a cabinet in each half
    m = MapData(map_id="room", png=b"", occupancy=occ, resolution=0.05, origin_x=0.0, origin_y=0.0, version=None)
    o = occupancy.vote(m, [])
    structure.write(o, tmp_path / "structure.usda")
    navmap.write(m, o, tmp_path / "nav")
    candidates.write(tmp_path)
    west, east = sorted(json.loads((tmp_path / "candidates.json").read_text())["candidates"], key=lambda c: c["x"])
    (tmp_path / "judgments.json").write_text(json.dumps({"area": [2.0, 0.0, 4.0, 4.0], "candidates": {
        east["id"]: {"what": ["cabinet"], "sure": "high"}}}))
    (tmp_path / "cloud.json").write_text(json.dumps({"candidates": {east["id"]: {"enough": True, "height_m": 1.2}}}))
    assert inventory.pieces(tmp_path) == {"pieces": 1, "left_in_the_structure": 0, "boxes_moved_out_of_the_structure": 64}
    assert json.loads((tmp_path / "pieces.json").read_text())["outside_the_area"] == [west["id"]]


def test_a_lump_judged_a_fixture_with_stools_becomes_the_fixture_in_the_shell_and_a_piece_for_each_stool(tmp_path):
    from pxr import UsdSemantics
    from site_twin import candidates, inventory
    occ = np.zeros((80, 80), np.uint8)
    occ[:10, :] = occ[-10:, :] = occ[:, :10] = occ[:, -10:] = 2
    occ[10, 10:70] = occ[69, 10:70] = occ[10:70, 10] = occ[10:70, 69] = 1
    occ[36:46, 20:60] = 1  # a bar, 2 m by 0.5 m, solid
    for c in (22, 30):  # and two stools side by side before it, each a ring 0.4 m across (legs and the bars between)
        occ[26:34, c:c + 8] = 1
        occ[27:33, c + 1:c + 7] = 0
    m = MapData(map_id="room", png=b"", occupancy=occ, resolution=0.05, origin_x=0.0, origin_y=0.0, version=None)
    o = occupancy.vote(m, [])
    structure.write(o, tmp_path / "structure.usda")
    navmap.write(m, o, tmp_path / "nav")
    candidates.write(tmp_path)
    found = json.loads((tmp_path / "candidates.json").read_text())["candidates"]
    assert len(found) == 1  # the lidar: one lump
    (tmp_path / "judgments.json").write_text(json.dumps({"candidates": {found[0]["id"]: {
        "what": ["stool", "fixture"], "split": True, "sure": "high"}}}))
    (tmp_path / "cloud.json").write_text(json.dumps({"candidates": {}}))
    assert inventory.pieces(tmp_path)["left_in_the_structure"] == 1  # where its stools stand the lumps do not tell
    assert json.loads((tmp_path / "pieces.json").read_text())["left_in_the_structure"] == {found[0]["id"]: "its stools are not marked"}
    (tmp_path / "judgments.json").write_text(json.dumps({"candidates": {found[0]["id"]: {
        "what": ["stool", "fixture"], "split": True, "sure": "high", "stools_at": [[1.3, 2.5], [1.7, 2.5]]}}}))
    got = inventory.pieces(tmp_path)
    listed = json.loads((tmp_path / "pieces.json").read_text())
    assert got["pieces"] == 2 and not listed["left_in_the_structure"] and listed["of_the_building"] == {found[0]["id"]: "fixture"}
    assert [(p["kind"], p["height"], p["stands_on_legs"]) for p in listed["pieces"]] == [("stool", 0.76, True)] * 2
    assert sorted(p["x"] for p in listed["pieces"]) == [1.3, 1.7]  # where it is marked, as large as its class is
    assert {(p["length"], p["width"]) for p in listed["pieces"]} == {(0.4, 0.4)}
    one = Usd.Stage.Open(str(tmp_path / listed["pieces"][0]["asset"]))
    seat, leg = (np.array(UsdGeom.Mesh(one.GetDefaultPrim().GetChild(n)).GetPointsAttr().Get()) for n in ("body", "body_1"))
    assert np.allclose(np.ptp(seat[:, :2], axis=0), 0.3)  # its seat is smaller than where its feet stand,
    assert np.allclose(leg[:4, :2].min(0), -0.2) and np.allclose(leg[4:, :2].min(0), -0.15)  # its legs lean in to it
    stage = Usd.Stage.Open(str(tmp_path / "shell.usda"))
    bar = stage.GetPrimAtPath("/Site/Structure/Fixture")
    assert len(UsdGeom.Mesh(bar).GetPointsAttr().Get()) // 8 == 400
    assert list(UsdSemantics.LabelsAPI(bar, "class").GetLabelsAttr().Get()) == ["fixture"]


def test_a_part_of_a_candidate_may_be_judged_of_the_building_and_a_speck_waits_for_no_judgment(tmp_path):
    from site_twin import candidates, inventory
    occ = np.zeros((80, 80), np.uint8)
    occ[:10, :] = occ[-10:, :] = occ[:, :10] = occ[:, -10:] = 2
    occ[10, 10:70] = occ[69, 10:70] = occ[10:70, 10] = occ[10:70, 69] = 1
    occ[30:38, 30:38] = 1  # a cabinet, 0.4 m square, its middle at (1.7, 2.3)...
    occ[30:38, 42:44] = 1  # ...and a post four cells off, in the same lump
    occ[55, 55] = 1  # and a speck
    m = MapData(map_id="room", png=b"", occupancy=occ, resolution=0.05, origin_x=0.0, origin_y=0.0, version=None)
    o = occupancy.vote(m, [])
    structure.write(o, tmp_path / "structure.usda")
    navmap.write(m, o, tmp_path / "nav")
    candidates.write(tmp_path)
    found = json.loads((tmp_path / "candidates.json").read_text())["candidates"]
    big, speck = (f(found, key=lambda c: c["cells"])["id"] for f in (max, min))
    (tmp_path / "judgments.json").write_text(json.dumps({"candidates": {
        big: {"what": ["cabinet"], "sure": "high", "at": [1.7, 2.3]},
        "p_post": {"what": ["column"], "part": True, "at": [2.15, 2.3], "within_m": 0.2}}}))
    (tmp_path / "cloud.json").write_text(json.dumps({"candidates": {big: {"enough": True, "height_m": 1.2}}}))
    assert inventory.pieces(tmp_path) == {"pieces": 1, "left_in_the_structure": 0, "boxes_moved_out_of_the_structure": 64}
    listed = json.loads((tmp_path / "pieces.json").read_text())
    assert listed["of_the_building"] == {"p_post": "column"} and listed["too_small"] == [speck]
    stage = Usd.Stage.Open(str(tmp_path / "shell.usda"))
    assert len(UsdGeom.Mesh(stage.GetPrimAtPath("/Site/Structure/Column")).GetPointsAttr().Get()) // 8 == 16


def test_a_stretch_of_wall_judged_glass_is_told_apart_in_the_shell_and_the_rest_are_said_not_judged(tmp_path):
    from pxr import UsdSemantics
    from site_twin import candidates, checks, inventory
    occ = np.zeros((80, 80), np.uint8)
    occ[:10, :] = occ[-10:, :] = occ[:, :10] = occ[:, -10:] = 2
    occ[10, 10:70] = occ[69, 10:70] = occ[10:70, 10] = occ[10:70, 69] = 1
    m = MapData(map_id="room", png=b"", occupancy=occ, resolution=0.05, origin_x=0.0, origin_y=0.0, version=None)
    o = occupancy.vote(m, [])
    structure.write(o, tmp_path / "structure.usda")
    navmap.write(m, o, tmp_path / "nav")
    candidates.write(tmp_path)
    walls = json.loads((tmp_path / "candidates.json").read_text())["walls"]
    glass = walls[0]
    (tmp_path / "judgments.json").write_text(json.dumps({"candidates": {"w900": {  # by where it stands, not by its id
        "what": ["glass_wall"], "sure": "high", "at": glass["cell_middles"][0]}}}))
    (tmp_path / "cloud.json").write_text(json.dumps({"candidates": {}}))
    inventory.pieces(tmp_path)
    listed = json.loads((tmp_path / "pieces.json").read_text())
    assert listed["of_the_building"] == {glass["id"]: "glass_wall"} and listed["walls"] == len(walls)
    assert listed["walls_not_judged"] == [w["id"] for w in walls[1:]] and not listed["against_the_wall"]
    stage = Usd.Stage.Open(str(tmp_path / "shell.usda"))
    pane = stage.GetPrimAtPath("/Site/Structure/GlassWall")
    assert len(UsdGeom.Mesh(pane).GetPointsAttr().Get()) // 8 == glass["cells"]
    assert list(UsdSemantics.LabelsAPI(pane, "class").GetLabelsAttr().Get()) == ["glass_wall"]
    assert checks.check_collision(tmp_path)["pending"] == [
        f"{len(walls) - 1} of {len(walls)} stretches of wall are not judged: glass among them is not told apart"]


def test_a_part_of_a_stretch_of_wall_judged_a_cabinet_becomes_a_piece_and_the_wall_stays(tmp_path):
    from site_twin import candidates, inventory
    occ = np.zeros((80, 80), np.uint8)
    occ[:10, :] = occ[-10:, :] = occ[:, :10] = occ[:, -10:] = 2
    occ[10, 10:70] = occ[69, 10:70] = occ[10:70, 10] = occ[10:70, 69] = 1
    occ[11:21, 30:38] = 1  # a cabinet against the north wall, 0.4 m wide and 0.5 m deep: deeper than faces the floor
    m = MapData(map_id="room", png=b"", occupancy=occ, resolution=0.05, origin_x=0.0, origin_y=0.0, version=None)
    o = occupancy.vote(m, [])
    structure.write(o, tmp_path / "structure.usda")
    navmap.write(m, o, tmp_path / "nav")
    candidates.write(tmp_path)
    assert not json.loads((tmp_path / "candidates.json").read_text())["candidates"]  # the lidar: all of it the shell
    part = {"what": ["cabinet"], "part": True, "sure": "high", "at": [1.7, 3.25], "within_m": [0.2, 0.23]}
    (tmp_path / "judgments.json").write_text(json.dumps({"candidates": {"p_cabinet": part}}))
    got = candidates.part(part, json.loads((tmp_path / "candidates.json").read_text())["walls"], 0.05)
    assert sorted((got["length"], got["width"])) == [0.4, 0.5] and got["cells"] < 80  # its middle faces no floor
    (tmp_path / "cloud.json").write_text(json.dumps({"candidates": {"p_cabinet": {
        "points": 500, "enough": True, "height_m": 0.6, "bands": [50] * 6 + [0] * 14}}}))
    assert inventory.pieces(tmp_path)["pieces"] == 1
    listed = json.loads((tmp_path / "pieces.json").read_text())
    (cabinet,) = listed["pieces"]
    assert (cabinet["kind"], cabinet["height"], len(cabinet["cells"])) == ("cabinet", 0.6, 80) and not listed["left_in_the_structure"]
    stage = Usd.Stage.Open(str(tmp_path / "shell.usda"))
    standing = stage.GetPrimAtPath("/Site/Structure/Standing")
    assert len(UsdGeom.Mesh(standing).GetPointsAttr().Get()) // 8 == 4 * 60 - 4  # the wall behind it stays


def test_a_part_of_a_wall_judged_a_door_becomes_a_leaf_that_a_scene_sets_open_or_closed(tmp_path):
    from pxr import UsdPhysics

    from site_twin import candidates, checks, inventory, scene
    occ = np.zeros((80, 80), np.uint8)
    occ[:10, :] = occ[-10:, :] = occ[:, :10] = occ[:, -10:] = 2
    occ[10, 10:70] = occ[69, 10:70] = occ[10:70, 10] = occ[10:70, 69] = 1
    occ[40, 11:30] = occ[40, 46:69] = 1  # a wall across the room with a doorway 0.8 m wide (x 1.5 to 2.3, y 1.975)
    occ[23:39, 30] = 1  # and its leaf standing open into the south room, along x 1.525
    m = MapData(map_id="room", png=b"", occupancy=occ, resolution=0.05, origin_x=0.0, origin_y=0.0, version=None)
    o = occupancy.vote(m, [])
    structure.write(o, tmp_path / "structure.usda")
    navmap.write(m, o, tmp_path / "nav")
    candidates.write(tmp_path)
    door = {"hinge": [1.525, 1.975], "width_m": 0.78, "open_yaw": 1.5708, "closed_yaw": 0.0, "found": "open", "made_of": "glass"}
    part = {"what": ["door"], "part": True, "sure": "high", "at": [1.525, 2.45], "within_m": [0.05, 0.4], "door": door}
    (tmp_path / "judgments.json").write_text(json.dumps({"candidates": {"p_door": part}}))
    (tmp_path / "cloud.json").write_text(json.dumps({"candidates": {}}))
    assert inventory.pieces(tmp_path)["pieces"] == 1
    (leaf,) = json.loads((tmp_path / "pieces.json").read_text())["pieces"]
    assert (leaf["name"], leaf["kind"], leaf["door"]["found"], len(leaf["cells"])) == ("door_p_door", "door", "open", 16)
    assert leaf["door"]["closed"] == [1.935, 1.975, 0.0] and (leaf["x"], leaf["y"]) == (1.525, 2.385)
    asset = Usd.Stage.Open(str(tmp_path / leaf["asset"]))
    assert UsdPhysics.RigidBodyAPI(asset.GetDefaultPrim()).GetKinematicEnabledAttr().Get()  # on its hinges: nothing pushes it over
    pgm = lambda name: np.array(Image.open(tmp_path / "scenes" / name / "nav" / "map.pgm"))
    row, across = 79 - 39, slice(31, 46)  # the doorway's cells on the map
    scene.assemble(tmp_path, "as_found", [])
    assert (pgm("as_found")[row, across] == navmap.FREE).all()
    scene.assemble(tmp_path, "shut", [{"piece": "door_p_door", "door": "closed"}])
    assert (pgm("shut")[row, across] == navmap.OCCUPIED).all() and pgm("shut")[79 - 30, 30] == navmap.FREE  # and no leaf where it stood
    import cv2
    def sides(name):  # the floor on either side of the doorway: one piece of floor, or two
        floor = cv2.connectedComponents((pgm(name) == navmap.FREE).astype(np.uint8), connectivity=8)[1]
        return floor[row - 5, 38], floor[row + 5, 38]
    assert sides("as_found")[0] == sides("as_found")[1] and sides("shut")[0] != sides("shut")[1]  # no way round its ends
    moved = checks.full(tmp_path, "shut")["reconfigurability"]
    assert moved["result"] == "pass" and moved["found"]["doors"] == {"door_p_door": "open"}


def test_a_table_top_is_the_few_rectangles_its_ragged_cells_nearly_fill_and_keeps_out_of_the_wall():
    from site_twin import inventory
    top = {(i, k) for i in range(40) for k in range(20)} - {(i, k) for i in range(10, 14) for k in range(3)}  # a notch
    top |= {(i, 20) for i in range(5, 9)} | {(40, k) for k in range(6)}  # and what sticks out of it here and there
    assert inventory._tops(top, set()) == [(0, 0, 40, 20)]
    assert inventory._tops(top, {(39, 5)}) == [(0, 0, 39, 20)]  # a cell of the wall: the top ends before it
    assert inventory._tops({(i, k) for i in range(30) for k in range(4)}, set()) == []  # too narrow to say: its cells


def test_a_piece_may_be_seen_as_other_boxes_than_those_it_collides_with(tmp_path):
    from site_twin import piece
    top, cells = (-0.5, -0.3, 0.5, 0.3, 0.72, 0.75), [(-0.5 + 0.05 * i, -0.3, -0.45 + 0.05 * i, -0.25, 0.0, 0.72) for i in range(3)]
    leg = (-0.5, -0.3, -0.35, -0.25, 0.0, 0.72)  # three cells the lidar found in a row, seen as one leg
    stage = Usd.Stage.Open(str(piece.write(tmp_path, "t", "table", 1.0, 0.6, 0.75, parts=[top, *cells], drawn=[top, leg])))
    meshes = {x.GetName(): x for x in stage.Traverse() if x.IsA(UsdGeom.Mesh)}
    assert sorted(meshes) == ["body", "body_1", "body_2", "body_3", "seen"]  # the top is drawn as it collides: once
    hidden = [n for n, x in meshes.items() if UsdGeom.Imageable(x).GetPurposeAttr().Get() == "guide"]
    assert hidden == ["body_1", "body_2", "body_3"] and not meshes["seen"].HasAPI(UsdPhysics.CollisionAPI)


def test_a_box_on_the_line_between_two_cells_of_the_map_is_under_either(tmp_path):
    occ = np.zeros((40, 40), np.uint8)
    m = MapData(map_id="room", png=b"", occupancy=occ, resolution=0.05, origin_x=-0.02500001, origin_y=-0.025, version=None)
    wall = occupancy.Occupancy(np.array([(i * 0.05, 0.5) for i in range(4, 30)]), np.full(26, 0.05), [])  # on the lidar's grid
    structure.write(wall, tmp_path / "structure.usda")
    navmap.write(m, wall, tmp_path / "nav")
    got = checks.check_collision(tmp_path)
    assert got["result"] == "pass", got["found"]


def test_a_site_may_say_how_large_its_classes_are_and_is_refused_a_measure_nobody_knows(tmp_path):
    from site_twin import inventory, piece
    assert inventory.sizes(tmp_path)["chair"] == piece.CHAIR
    (tmp_path / "classes.json").write_text(json.dumps({"chair": {"seat_m": 0.42}, "stool": {"seat_high_m": 0.65}}))
    got = inventory.sizes(tmp_path)
    assert (got["chair"]["seat_m"], got["chair"]["kg"], got["stool"]["seat_high_m"], got["door"]) == (0.42, piece.CHAIR["kg"], 0.65, piece.DOOR)
    assert piece.chair_parts(0.40, c=got["chair"])[0][2][:4] == (-0.21, -0.21, 0.21, 0.21)  # the seat, as wide as the site says
    (tmp_path / "classes.json").write_text(json.dumps({"chair": {"seat_width": 0.42}}))
    try:
        inventory.sizes(tmp_path)
    except SystemExit as e:
        assert "chair.seat_width" in str(e)
    else:
        raise AssertionError("a measure nobody knows was taken")


def test_a_site_built_from_a_sensor_held_in_the_hand_has_a_grade_of_its_own():
    ok, no = {"result": "pass"}, {"result": "pending"}
    held = {"format_conformance": ok, "collision_completeness": ok, "scene_fidelity": {"result": "pending", "found": {checks.HELD: True}}}
    assert checks.grade(held) is None  # no pieces told yet
    told = {**held, "object_separability": no, "asset_conformance": ok, "semantic_labeling": ok, "reconfigurability": ok, "physical_plausibility": ok, "visual_completeness": ok, "geometric_accuracy": no}
    assert checks.grade(told) == "overhead"  # what was left unbuilt and how like the place are said, not asked
    assert checks.grade({**told, "physical_plausibility": {"result": "fail"}}) is None
    assert checks.grade({**told, "scene_fidelity": {"result": "pass", "found": {checks.HELD: True}}, "object_separability": ok, "geometric_accuracy": ok}) == "overhead"  # never full
    assert checks.grade({**told, "scene_fidelity": {"result": "pending", "found": {}}}) is None  # a robot's site is asked Scene Fidelity
