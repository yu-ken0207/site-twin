"""A scene against the runs of its place, in one go: what differs, judged beside two real runs (or, with one, beside
the office's for reference), and the report it is shown in."""
import csv
import json
import math

import numpy as np
import yaml
from pxr import Usd, UsdGeom, UsdPhysics

from site_twin import compare, lidar, place
from site_twin.source import Source

ROOM = [((0, 0, 0), (6, 0.1, 2)), ((0, 4, 0), (6, 4.1, 2)), ((0, 0, 0), (0.1, 4, 2)), ((5.9, 0, 0), (6, 4, 2))]
DESK, CABINET = ((2.0, 1.0, 0), (2.6, 1.4, 1)), ((4.2, 2.6, 0), (4.5, 3.4, 1))


def _scene(path, boxes):
    stage = Usd.Stage.CreateNew(str(path))
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.Xform.Define(stage, "/Site")
    for k, ((x0, y0, z0), (x1, y1, z1)) in enumerate(boxes):
        mesh = UsdGeom.Mesh.Define(stage, f"/Site/B{k}")
        mesh.CreatePointsAttr([(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0), (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)])
        mesh.CreateFaceVertexCountsAttr([4] * 6)
        mesh.CreateFaceVertexIndicesAttr([0, 3, 2, 1, 4, 5, 6, 7, 0, 1, 5, 4, 1, 2, 6, 5, 2, 3, 7, 6, 3, 0, 4, 7])
        UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
    stage.SetDefaultPrim(stage.GetPrimAtPath("/Site"))
    stage.GetRootLayer().Save()
    return path


def _place(tmp_path, runs=("r1", "r2")):
    """The room with its desk and cabinet, and real runs through it: each the lidar cast in the place itself."""
    place_usd = _scene(tmp_path / "place.usda", ROOM + [DESK, CABINET])
    src = tmp_path / "src"
    (src).mkdir()
    (src / "site.yaml").write_text(yaml.safe_dump({"name": "room", "robot": {"body": [-0.2, 0.2, -0.15, 0.15], "lidar_height": 0.2},
                                                   "sensors": {"lidar": {"mount": [0.0, 0.0, 0.2, 0, 0, 0]}}}))
    own = np.arange(-math.pi, math.pi, 0.01)
    for n, name in enumerate(runs):
        (src / "runs" / name).mkdir(parents=True)
        poses = [(100.0 + k, 1.0 + 0.2 * k, 2.0 + 0.03 * k + 0.02 * n, 0.1 * k) for k in range(20)]
        with (src / "runs" / name / "poses.csv").open("w", newline="") as f:
            csv.writer(f).writerows([["t", "x", "y", "yaw"], *poses])
        at = np.array(poses)
        ranges = lidar.cast(lidar.sections(place_usd, 0.2), at[:, 1:3], at[:, 3:4] + own[None, :], 12.0)
        np.savez(src / "runs" / name / "scans.npz", t=at[:, 0], angle_min=float(own[0]), angle_step=0.01,
                 ranges=np.where(np.isfinite(ranges), ranges, 0.0).astype(np.float32))
    return Source(src)


def test_a_scene_without_the_cabinet_is_shown_missing_it_where_it_stands(tmp_path):
    src = _place(tmp_path)
    scene = _scene(tmp_path / "scene.usda", ROOM + [DESK])  # the cabinet left out
    got = compare.measure(scene, src, ["r1", "r2"], tmp_path / "out", said=lambda line: None)
    assert got["placed"] is None  # it stands on the robot's map as it is: not moved by the fit
    missing = [d for d in got["differences"] if d["kind"] == "missing"]
    assert missing and abs(missing[0]["x"] - 4.35) < 0.3 and abs(missing[0]["y"] - 3.0) < 0.5
    assert not got["reference"] and got["baseline"]["deviation"]["mean_cm"] is not None
    page = (tmp_path / "out" / "report.html").read_text(encoding="utf-8")
    data = json.loads(page.split("const D = ", 1)[1].split(";\n", 1)[0])
    assert data["diffs"][0]["kind"] == "missing" and data["grid_w"] * data["grid_h"] == len(__import__("base64").b64decode(data["grid"]))
    said = compare.verdict(got)
    assert "missing in the scene" in said and "report:" in said


def test_the_scene_of_the_place_itself_passes_with_nothing_to_list(tmp_path):
    src = _place(tmp_path)
    scene = _scene(tmp_path / "scene.usda", ROOM + [DESK, CABINET])
    got = compare.measure(scene, src, ["r1", "r2"], tmp_path / "out", said=lambda line: None)
    assert got["passed"] and got["deviation"]["mean_cm"] < 1.0 and not got["differences"]
    assert "PASS" in compare.verdict(got)


def test_one_run_alone_is_judged_beside_the_office_for_reference(tmp_path):
    src = _place(tmp_path, runs=("r1",))
    scene = _scene(tmp_path / "scene.usda", ROOM + [DESK, CABINET])
    got = compare.measure(scene, src, ["r1"], tmp_path / "out", said=lambda line: None)
    assert got["reference"] and got["baseline"] == compare.REFERENCE
    assert "for reference" in compare.verdict(got)


def test_lumps_are_cells_together_with_their_kind_and_where_they_lie():
    mask = np.zeros((40, 40), bool)
    mask[10:14, 20:22] = True  # 8 cells
    mask[30, 5] = True  # one alone: not a lump
    found = compare.lumps((("missing", mask),), (0, 0, 39, 39))
    assert len(found) == 1 and found[0]["cells"] == 8 and found[0]["kind"] == "missing"
    assert abs(found[0]["x0"] - 0.5) < 1e-6 and abs(found[0]["w"] - 0.2) < 1e-6 and abs(found[0]["h"] - 0.1) < 1e-6


def test_points_lying_on_the_map_as_they_are_are_not_moved():
    pgm = np.full((80, 80), 254, np.uint8)
    pgm[10, 10:70] = 0  # a long wall: pulled to the nearest, points would slide along it
    pts = np.array([[0.05 * (c + 0.5), 0.05 * (80 - 1 - 10 + 0.5)] for c in range(15, 60)])
    got = place.fit(pts, pgm, 0.05, (0.0, 0.0), as_they_are=True)
    assert (got["x"], got["y"], got["yaw"]) == (0.0, 0.0, 0.0) and got["share_on_the_map"] == 1.0


def _laps(tmp_path, drift_deg):
    """Two runs round the room twice each, both kept as their wheels said: the pose turned DRIFT_DEG further from
    the true one by the end of a run, alike in both (a wheel a little off drifts the same way each time)."""
    place_usd = _scene(tmp_path / "place.usda", ROOM + [DESK, CABINET])
    src = tmp_path / "src"
    src.mkdir()
    (src / "site.yaml").write_text(yaml.safe_dump({"name": "room", "robot": {"body": [-0.2, 0.2, -0.15, 0.15], "lidar_height": 0.2},
                                                   "sensors": {"lidar": {"mount": [0.0, 0.0, 0.2, 0, 0, 0]}}}))
    own = np.arange(-math.pi, math.pi, 0.01)
    a = np.linspace(0, 4 * math.pi, 120)
    true = np.column_stack((100.0 + np.arange(len(a)) * 0.5, 3.0 + 1.6 * np.cos(a), 2.0 + 0.9 * np.sin(a), a + math.pi / 2))
    ranges = lidar.cast(lidar.sections(place_usd, 0.2), true[:, 1:3], true[:, 3:4] + own[None, :], 12.0)
    off = np.radians(drift_deg) * np.arange(len(a)) / (len(a) - 1)  # turned about the start, more as it goes
    c, s = np.cos(off), np.sin(off)
    x0, y0 = true[0, 1:3]
    said = np.column_stack((true[:, 0], x0 + c * (true[:, 1] - x0) - s * (true[:, 2] - y0),
                            y0 + s * (true[:, 1] - x0) + c * (true[:, 2] - y0), true[:, 3] + off))
    for name in ("r1", "r2"):
        (src / "runs" / name).mkdir(parents=True)
        with (src / "runs" / name / "poses.csv").open("w", newline="") as f:
            csv.writer(f).writerows([["t", "x", "y", "yaw"], *said.tolist()])
        np.savez(src / "runs" / name / "scans.npz", t=said[:, 0], angle_min=float(own[0]), angle_step=0.01,
                 ranges=np.where(np.isfinite(ranges), ranges, 0.0).astype(np.float32))
    return Source(src)


def test_runs_on_wheels_alone_are_judged_when_they_did_not_drift(tmp_path):
    src = _laps(tmp_path, 0.0)
    scene = _scene(tmp_path / "scene.usda", ROOM + [DESK])
    got = compare.measure(scene, src, ["r1", "r2"], tmp_path / "out", said=lambda line: None, odometry=True)
    assert got["trusted"] and got["halves"]["r1"] is not None and got["halves"]["r1"] < lidar.HALVES_MAX_CM
    assert any(d["kind"] == "missing" for d in got["differences"])


def test_runs_drifting_alike_agree_but_are_not_judged(tmp_path, monkeypatch):
    # the mark is set by a garage's runs; in a room this small the walls a drifting run doubles are near each
    # other, so here the mark is lowered to what this room's drift reaches
    monkeypatch.setattr(lidar, "HALVES_MAX_CM", 10.0)
    src = _laps(tmp_path, 30.0)
    scene = _scene(tmp_path / "scene.usda", ROOM + [DESK])
    got = compare.measure(scene, src, ["r1", "r2"], tmp_path / "out", said=lambda line: None, odometry=True)
    assert lidar.within(got["baseline"]["deviation"])  # the two runs agree: drifting alike, they cannot tell
    assert not got["trusted"] and got["unsure"] == "drift" and got["passed"] is None and not got["differences"]
    assert "CANNOT TELL" in compare.verdict(got)


def test_runs_on_wheels_alone_that_never_came_back_are_not_judged(tmp_path, monkeypatch):
    monkeypatch.setattr(lidar, "halves", lambda run, box: None)  # neither half of a run saw what the other did
    src = _place(tmp_path)
    scene = _scene(tmp_path / "scene.usda", ROOM + [DESK, CABINET])
    got = compare.measure(scene, src, ["r1", "r2"], tmp_path / "out", said=lambda line: None, odometry=True)
    assert got["unsure"] == "unchecked" and "CANNOT TELL" in compare.verdict(got)
