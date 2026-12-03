import json

import numpy as np
from pxr import Usd, UsdGeom, UsdPhysics

from site_twin import checks, navmap, occupancy, structure
from site_twin.cells import CELL
from helpers import room, run


def test_runs_take_out_what_is_gone_and_add_what_came():
    gone = [(i, j) for i in range(14, 26) for j in range(14, 26)]  # the runs saw the middle clear
    chair = [(8, 30)]  # and a leg nobody drew
    runs = [run(n, chair, [c for c in gone if c not in chair]) for n in ("a", "b")]
    occ = occupancy.vote(room(), runs)
    mid = occ.middles
    assert not np.any((mid[:, 0] > 0.85) & (mid[:, 0] < 1.15) & (mid[:, 1] > 0.85) & (mid[:, 1] < 1.15))
    post = np.argmin(np.hypot(mid[:, 0] - (8.5 * CELL), mid[:, 1] - (30.5 * CELL)))
    assert np.hypot(*(mid[post] - (8.5 * CELL, 30.5 * CELL))) < 1e-6 and occ.sides[post] == occupancy.POST_M
    assert len(occ.sides) == 4 * 39 + 1  # the walls stay


def test_a_built_site_passes_the_format_and_collision_checks(tmp_path):
    m = room()
    occ = occupancy.vote(m, [])
    structure.write(occ, tmp_path / "structure.usda")
    cells = navmap.write(m, occ, tmp_path / "nav")
    assert cells["occupied"] == len(occ.sides)
    stage = Usd.Stage.Open(str(tmp_path / "structure.usda"))
    assert UsdGeom.GetStageMetersPerUnit(stage) == 1.0 and UsdGeom.GetStageUpAxis(stage) == "Z"
    got = checks.navigation(tmp_path)
    assert got["format_conformance"]["result"] == "pass" and got["collision_completeness"]["result"] == "pass", json.dumps(got)
    assert got["scene_fidelity"]["result"] == "pending"


def test_a_nav_map_that_disagrees_with_the_scene_fails(tmp_path):
    m = room()
    occ = occupancy.vote(m, [])
    structure.write(occ, tmp_path / "structure.usda")
    less = occupancy.Occupancy(occ.corners[:-5], occ.sides[:-5], [])
    navmap.write(m, less, tmp_path / "nav")
    assert checks.navigation(tmp_path)["collision_completeness"]["result"] == "fail"


def test_the_lidar_gap_is_cast_in_the_scene_along_a_real_run_it_was_not_built_from(tmp_path):
    import math

    import pytest
    import yaml

    from site_twin import lidar
    from site_twin.__main__ import lidar_gap
    from site_twin.source import Source

    def scene(name, runs, more=()):
        """A room of 4 m with walls a cell thick, and whatever more stands in it."""
        walls = [(i, j) for i in range(80) for j in range(80) if i in (0, 79) or j in (0, 79)] + list(more)
        occ = occupancy.Occupancy(np.array(walls, float) * CELL, np.full(len(walls), CELL), runs)
        (tmp_path / name).mkdir()
        structure.write(occ, tmp_path / name / "structure.usda")
        (tmp_path / name / "site.json").write_text(json.dumps(
            {"runs": runs, "grade": None, "checks": {"scene_fidelity": {"result": "pending", "found": {}, "pending": []}}}))
        return tmp_path / name
    held, site = scene("held", ["a", "b"]), scene("site", ["a", "b", "c"])
    boxed = scene("boxed", ["a", "b"], [(i, j) for i in range(50, 56) for j in range(30, 36)])
    # the real runs: a lidar 0.1 m up and 0.1 m ahead driven across the room, its scans as the room gives them
    src = tmp_path / "src"
    (src / "runs").mkdir(parents=True)
    (src / "site.yaml").write_text(yaml.safe_dump({"name": "room", "robot": {"body": [-0.1, 0.1, -0.1, 0.1]},
                                                   "sensors": {"lidar": {"mount": [0.1, 0, 0.1, 0, 0, 0], "range": [0.05, 8.0]}}}))
    poses = np.array([(t, 1.0 + 0.1 * t, 2.0, 0.0) for t in range(21)], float)
    own = np.arange(-math.pi, math.pi, math.radians(1.0))
    ranges = lidar.cast(lidar.sections(held / "structure.usda", 0.1), poses[:, 1:3] + (0.1, 0.0), np.tile(own, (len(poses), 1)), 8.0)
    assert abs(ranges[0, 180] - (4.0 - 0.05 - 1.1)) < 0.02 and abs(ranges[0, 0] - (1.1 - 0.05)) < 0.02  # ahead, behind
    for name in ("b", "c"):
        (src / "runs" / name).mkdir()
        (src / "runs" / name / "poses.csv").write_text("t,x,y,yaw\n" + "".join(f"{t},{x},{y},{yaw}\n" for t, x, y, yaw in poses))
        np.savez(src / "runs" / name / "scans.npz", t=poses[:, 0], angle_min=own[0], angle_step=math.radians(1.0),
                 ranges=np.where(np.isfinite(ranges), ranges, 0.0))
    like = lidar_gap(site, held, Source(src), "c", "b")
    assert like["found"]["lidar_gap"]["share"] == 0.0 and like["found"]["lidar_gap"]["tested_on"] == ["c"]  # the room as it was
    assert (site / "checks" / "lidar_gap.png").exists()
    got = lidar.report(boxed / "structure.usda", Source(src), "c", "b")["twin"][0]
    assert got["twin_only"] >= 6 and got["real_only"] == 0  # a box the real robot saw the floor clear of
    assert lidar.report(boxed / "structure.usda", Source(src), "c", "b", area=(0.0, 0.0, 2.0, 4.0))["twin"][0]["twin_only"] == 0
    with pytest.raises(SystemExit):
        lidar_gap(site, held, Source(src), "b", "c")  # the held-out scene was built from b


def test_the_start_is_the_nearest_spot_ahead_of_the_dock_with_room_to_turn(tmp_path):
    from site_twin.__main__ import start
    from site_twin.source import Source
    m = room()
    m.occupancy[18:22, 18:22] = 0
    m.occupancy[15, 2:14] = m.occupancy[24, 2:14] = 1  # a bay 0.4 m wide and 0.7 m deep, the dock at its end
    navmap.write(m, occupancy.vote(m, []), tmp_path / "nav")
    (tmp_path / "src").mkdir()
    (tmp_path / "src" / "site.yaml").write_text("name: room\ndock: [0.2, 1.0, 0.0]\n")
    got = start(Source(tmp_path / "src"), tmp_path)
    assert got["dock"] == [0.2, 1.0, 0.0]
    assert got["start"][1:] == [1.0, 0.0] and 0.8 <= got["start"][0] <= 0.9  # just out of the bay
    (tmp_path / "src" / "site.yaml").write_text("name: room\nstart: [1.5, 1.0, 0.0]\n")  # a source may say it itself
    assert start(Source(tmp_path / "src"), tmp_path) == {"start": [1.5, 1.0, 0.0]}


def test_the_route_driven_in_the_scene_completes_the_navigation_grade(tmp_path):
    from site_twin.__main__ import route
    gap = {"ratio": 0.98, "deviation_cm": {"mean_cm": 3.0, "p95_cm": 10.0, "cells": 100}}
    (tmp_path / "site.json").write_text(json.dumps({"grade": None, "checks": {
        "format_conformance": {"result": "pass"}, "collision_completeness": {"result": "pass"}, "scene_fidelity": {"result": "pending", "found": {"lidar_gap": gap}}}}))
    result = tmp_path / "r.json"
    result.write_text(json.dumps({"run": "x", "outcome": "stopped", "trial": True, "seconds": 90, "stops": "2/5"}))
    assert route(tmp_path, "office", result)["result"] == "fail"
    result.write_text(json.dumps({"run": "y", "outcome": "completed", "trial": True, "seconds": 400, "stops": "5/5"}))
    assert route(tmp_path, "office", result)["result"] == "pass"
    assert json.loads((tmp_path / "site.json").read_text())["grade"] == "navigation"


def test_where_the_robot_stood_a_run_saw_the_floor_clear():
    m = room()
    m.occupancy[18:22, 18:22] = 0
    edge, chair = (10, 20), (6, 20)  # hits a cell off, on the spot the robot stood; and the chair they came from
    body = (-0.15, 0.237, -0.12, 0.12)

    def stood(name):
        n, rows = run(name, [edge, chair], [])
        rows["track"] = np.array([(1.0, 1.02, 0.0), (0.6, 1.02, np.pi)])  # facing the chair, 4 cm of floor between
        return n, rows
    runs = [stood("a"), stood("b")]

    def held(occ, c):
        return bool(np.any(np.hypot(*(occ.middles - ((c[0] + .5) * CELL, (c[1] + .5) * CELL)).T) < 1e-6))
    without = occupancy.vote(m, [(n, {k: v for k, v in rows.items() if k != "track"}) for n, rows in runs])
    assert held(without, edge) and held(without, chair)
    got = occupancy.vote(m, runs, body)
    assert not held(got, edge) and held(got, chair)


def test_the_fringe_round_what_a_long_run_hit_does_not_stand():
    m = room()
    m.occupancy[:] = 0
    wall = [(i, 20, 90) for i in range(5, 30)]
    fringe = [(i, j, 9) for i in range(5, 30) for j in (18, 19, 21, 22)]  # hit a tenth as often, beside it
    leg = [(34, 10, 6)]  # hit seldom, with nothing near it hit more
    rows = {"hits": np.array(wall + fringe + leg, np.int32), "free": np.zeros((0, 3), np.int32)}
    got = occupancy.vote(m, [("long", rows)])
    held = {(round(x / CELL), round(y / CELL)) for x, y in np.floor(got.middles / CELL) * CELL}
    assert {(i, 20) for i in range(5, 30)} <= held and (34, 10) in held
    assert not any((i, j) in held for i in range(5, 30) for j in (18, 19, 21, 22))


def test_a_wall_is_drawn_as_one_slab_as_long_as_its_run_without_the_lidars_smear_along_it():
    wall = {(i, k) for i in range(40) for k in (10, 11)}
    smear = {(12, 12), (13, 12), (25, 9)}  # cells that only thicken it here and there
    stub = {(20, k) for k in range(12, 20)}  # a short wall off it, further out than smear is
    speck = {(60, 40)}  # and a speck apart from them all
    flat, left = structure.slabs(np.array(sorted(wall | smear | stub | speck)))
    assert len(flat) == 2 and [tuple(c) for c in left] == [(60, 40)]
    long = max(flat, key=lambda c: np.ptp(c[:, 0]))
    assert np.allclose((long[:, 0].min(), long[:, 0].max()), (0, 40), atol=0.01)  # as long as the run,
    assert 1.9 < np.ptp(long[:, 1]) < 2.3  # as thick as its cells make it, with a flat face
    short = min(flat, key=lambda c: np.ptp(c[:, 0]))
    assert np.allclose((short[:, 0].min(), short[:, 0].max(), short[:, 1].min(), short[:, 1].max()), (20, 21, 12, 20))


def test_what_stands_unjudged_right_by_a_wall_told_apart_collides_and_is_not_drawn(tmp_path):
    cells = [(i, 10) for i in range(40)] + [(5, 11), (20, 14)] + [(20, 30)]  # a wall, its smear, and something apart
    cells += [(60, 25)]  # and a speck judged of the wall, off its line
    occ = occupancy.Occupancy(np.array(cells, float) * CELL, np.full(len(cells), CELL), [])
    structure.write(occ, tmp_path / "shell.usda", {"wall": np.array([k in (10, 25) for _, k in cells])})
    stage = Usd.Stage.Open(str(tmp_path / "shell.usda"))
    by, apart = stage.GetPrimAtPath("/Site/Structure/StandingByAWall"), stage.GetPrimAtPath("/Site/Structure/Standing")
    assert len(UsdGeom.Mesh(by).GetPointsAttr().Get()) == 2 * 8 and len(UsdGeom.Mesh(apart).GetPointsAttr().Get()) == 8
    assert by.HasAPI(UsdPhysics.CollisionAPI) and UsdGeom.Imageable(by).GetPurposeAttr().Get() == "guide"
    seen = stage.GetPrimAtPath("/Site/Structure/WallSeen")  # the wall itself: one slab, seen (the speck is not), and
    assert len(UsdGeom.Mesh(stage.GetPrimAtPath("/Site/Structure/Wall")).GetPointsAttr().Get()) == 41 * 8  # all collide
    assert len(UsdGeom.Mesh(seen).GetPointsAttr().Get()) == 6 * 4 and not seen.HasAPI(UsdPhysics.CollisionAPI)
    assert UsdGeom.Imageable(stage.GetPrimAtPath("/Site/Structure/Wall")).GetPurposeAttr().Get() == "guide"


def test_boxes_half_a_cell_off_the_maps_cells_leave_no_row_of_a_wall_free():
    from site_twin.source import Map, OCCUPIED
    m = Map(np.zeros((40, 40), np.uint8), 0.05, -73.3750015258789, -44.725)  # the garage's map: half a cell off the runs' cells
    at = np.array([(i * 0.05, j * 0.05) for i in range(-1466, -1456) for j in range(-893, -883)])  # a block 10 cells by 10
    pgm = navmap.grid(m, occupancy.Occupancy(at, np.full(len(at), 0.05), []))
    rows, cols = np.nonzero(pgm == OCCUPIED)
    assert len(rows) == 100 and np.ptp(rows) == 9 and np.ptp(cols) == 9


def test_what_a_lidar_looks_over_is_built_as_high_as_it_stands_and_shuts_the_map(tmp_path):
    from site_twin import cells
    # a lidar 1 m up: each sweep meets the floor all round, a cone 0.4 m high at (1.0, 1.0), and a wall at every height
    floor = np.array([(x, y, 0.0) for x in np.arange(0.025, 2.0, 0.05) for y in np.arange(0.025, 2.0, 0.05)])
    cone = np.array([(1.01 + dx, 1.01 + dy, z) for dx in (0.0, 0.05) for dy in (0.0, 0.05) for z in (0.15, 0.3, 0.4)])
    wall = np.array([(1.51, y, z) for y in np.arange(0.025, 2.0, 0.05) for z in np.arange(0.05, 1.3, 0.05)])
    seen = [(np.vstack((floor, cone, wall)), np.array([0.5, 0.5, 1.0]))] * 4
    low = cells.low(iter(seen), cells.LOW_M, 0.95)
    tops = {(int(i), int(j)): int(t) for i, j, t in low["tops"]}
    assert tops[(20, 20)] == 400
    # the wall is met right up to the slice: it is no thing lower than the lidar, and the slice says where it stands
    assert (30, 10) not in tops and (30, 10) not in {(int(i), int(j)) for i, j, _ in low["hits"]}
    slice_ = cells.band(iter(seen), 1.0)  # at the lidar's height the wall alone is met
    m = room()
    occ = occupancy.vote(m, [("a", {**slice_, "track": np.zeros((0, 3))})], None, [("a", {**low, "track": np.zeros((0, 3))})])
    assert sorted(map(tuple, np.round(occ.low, 3).tolist())) == [(1.0, 1.0, 0.4), (1.0, 1.05, 0.4), (1.05, 1.0, 0.4), (1.05, 1.05, 0.4)]
    holds = structure.write(occ, tmp_path / "structure.usda")
    stage = Usd.Stage.Open(str(tmp_path / "structure.usda"))
    pts = np.array(UsdGeom.Mesh(stage.GetPrimAtPath("/Site/Structure/Low")).GetPointsAttr().Get())
    assert holds["low"] == 4 and round(float(pts[:, 2].max()), 3) == 0.4
    navmap.write(m, occ, tmp_path / "nav")
    (tmp_path / "site.json").write_text("{}")
    assert not navmap.clear(tmp_path / "nav", 1.05, 1.05, 0.01) and checks.check_collision(tmp_path)["result"] == "pass"
