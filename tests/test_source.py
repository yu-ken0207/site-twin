import json

import pytest
import numpy as np
from PIL import Image

from site_twin import navmap, source
from helpers import CAMS, cockpit, room, run


def test_a_cockpits_records_are_made_a_source_and_read_back(tmp_path):
    pytest.importorskip("amr_cockpit")
    from site_twin import from_cockpit
    from site_twin.source import Source
    made = from_cockpit.write(cockpit(tmp_path), ["p1", "c1"], tmp_path / "src", "room", CAMS, source.KACHAKA_BODY, source.KACHAKA_LIDAR_M)
    assert made["runs"]["p1"] == {"poses": 1, "lidar": True, "photos": 1, "depth": False} and made["runs"]["c1"]["depth"]
    src = Source(tmp_path / "src")
    m, was = src.map(), room()
    assert (m.occupancy == was.occupancy).all() and (m.resolution, m.origin_x, m.origin_y) == (0.05, 0.0, 0.0)
    assert src.site["dock"] == [0.2, 1.0, 0.0] and src.body == source.KACHAKA_BODY
    assert src.cameras()["front"]["z"] == 0.07 and src.cameras()["front"]["pitch"] == 0.04
    for rid in ("p1", "c1"):  # a capture run gives its lidar as a patrol does
        got, rows = rid, src.run(rid).lidar()
        assert got == rid and sorted(rows) == ["free", "hits", "track"]
        assert rows["hits"].tolist() == [[3, 4, 9]] and rows["track"].tolist() == [[0.1, 0.2, 0.3]]
    shot = src.run("c1").photos()[0]
    assert (shot["camera"], shot["x"], shot["y"], shot["yaw"], shot["run"]) == ("front", 0.15, 0.2, 0.3, "c1")
    assert shot["path"].read_bytes() == b"jpg"  # the photos are linked, not copied
    assert src.run("c1").depth_points().tolist() == [[1.0, 2.0, 0.5], [1.0, 2.0, 2.5]] and not src.run("p1").has_depth()


def test_a_cockpits_cameras_are_the_kachakas_when_none_are_given(tmp_path):
    pytest.importorskip("amr_cockpit")
    from site_twin import from_cockpit
    said = []
    cams = from_cockpit.chosen_cameras(None, said=said.append)
    assert sorted(cams) == ["back", "front"] and len(cams["front"]["K"]) == 9 and said
    cams["front"]["z"] = 0  # a copy: the defaults stay as they are
    assert source.KACHAKA_CAMERAS["front"]["z"] == 0.0749
    kept = tmp_path / "cameras.json"
    kept.write_text(json.dumps(CAMS), encoding="utf-8")
    assert from_cockpit.chosen_cameras(str(kept), said=said.append) == CAMS


def test_a_run_from_before_the_map_was_drawn_again_is_moved_into_the_frame_of_now(tmp_path):
    pytest.importorskip("amr_cockpit")
    from amr_cockpit.maps import MapArchive

    from site_twin import from_cockpit
    from site_twin.source import Source
    data = cockpit(tmp_path, moved=True)
    archive = MapArchive(data)
    before, after = {"map_id": "room", "started": 1500}, {"map_id": "room", "started": 2500}
    assert from_cockpit.to_now(archive, before).point(0.0, 0.0) == (1.0, 0.5)
    assert from_cockpit.to_now(archive, after).point(0.0, 0.0) == (0.0, 0.0)
    assert from_cockpit.to_now(archive, {"map_id": "elsewhere", "started": 1500}) is None
    made = from_cockpit.write(data, ["c1"], tmp_path / "src", "room", CAMS, source.KACHAKA_BODY, source.KACHAKA_LIDAR_M)  # the run is from 1500: on the old drawing
    run = Source(tmp_path / "src").run("c1")
    assert not made["runs"]["c1"]["lidar"]  # its cells are the old drawing's: they are not brought along
    shot = run.photos()[0]
    assert (round(shot["x"], 6), round(shot["y"], 6), shot["yaw"]) == (1.15, 0.7, 0.3)
    assert np.allclose(run.depth_points(), [[2.0, 2.5, 0.5], [2.0, 2.5, 2.5]])


def test_a_planar_lidars_scans_are_counted_into_cells_as_the_cockpit_counts_them():
    pytest.importorskip("amr_cockpit")
    from amr_cockpit import coverage

    from site_twin import cells
    rng = np.random.default_rng(1)
    ranges = rng.uniform(0.5, 6.0, (40, 90))
    ranges[rng.random(ranges.shape) < 0.1] = 0.0  # beams that came back with nothing
    poses = np.column_stack((np.linspace(0, 1, 40), np.linspace(0, 0.5, 40), np.linspace(0, 1.2, 40)))
    mount = (0.1, 0.02, 0.3)
    got = cells.planar(-1.0, 0.02, ranges, poses, mount)
    theirs = coverage.Scans((-200, -200, 200, 200))
    for r, (x, y, yaw) in zip(ranges, poses):
        ox, oy = x + np.cos(yaw) * mount[0] - np.sin(yaw) * mount[1], y + np.sin(yaw) * mount[0] + np.cos(yaw) * mount[1]
        a = yaw + mount[2] - 1.0 + 0.02 * np.arange(90)
        theirs.add(np.column_stack((ox + r * np.cos(a), oy + r * np.sin(a)))[r > 0], (ox, oy))
    want = theirs.sparse()
    for k in ("hits", "free"):
        assert sorted(map(tuple, got[k].tolist())) == sorted(map(tuple, want[k].tolist()))


def test_a_source_may_give_scans_as_they_came_and_leave_where_photos_were_taken_to_be_worked_out(tmp_path):
    from site_twin.source import Source, at, mount_R
    run = tmp_path / "runs" / "r1"
    run.mkdir(parents=True)
    (tmp_path / "site.yaml").write_text("""
name: room
robot: {body: [-0.1, 0.1, -0.1, 0.1]}
sensors:
  lidar: {mount: [0.1, 0.0, 0.1, 0.0, 0.0, 0.0]}
  back: {width: 4, height: 3, K: [1, 0, 2, 0, 1, 1.5, 0, 0, 1], D: [0, 0, 0, 0, 0], mount: [-0.2, 0.0, 0.1, 3.141592653589793, 0.0, 0.0]}
""")
    (run / "poses.csv").write_text("t,x,y,yaw\n10,0,0,0\n12,2,0,0\n14,2,0,1.5707963267948966\n")
    np.savez(run / "scans.npz", t=np.array([10.0, 11.0, 12.0]), angle_min=0.0, angle_step=0.1, ranges=np.full((3, 1), 1.0))
    (run / "photos.csv").write_text("file,camera,t\na.jpg,back,11\nb.jpg,back,13\n")
    got = Source(tmp_path).run("r1")
    assert np.allclose(at(got.poses(), [11.0, 13.0, 99.0]), [[1, 0, 0], [2, 0, np.pi / 4], [2, 0, np.pi / 2]])
    rows = got.lidar()  # the beam straight ahead of a lidar 0.1 m ahead of the robot, 1 m long, from x = 0, 1, 2
    assert sorted(map(tuple, rows["hits"].tolist())) == [(22, 0, 1), (42, 0, 1), (62, 0, 1)]
    a, b = got.photos()
    assert np.allclose((a["x"], a["y"], abs(a["yaw"])), (0.8, 0.0, np.pi))  # the back camera, 0.2 m behind, looking back
    assert np.allclose((b["x"], b["y"]), (2 - 0.2 * np.cos(np.pi / 4), -0.2 * np.sin(np.pi / 4)))
    assert np.allclose(mount_R(0, 0, 0) @ [0, 0, 1], [1, 0, 0]) and np.allclose(mount_R(0, 0, 0) @ [1, 0, 0], [0, -1, 0])
    assert np.allclose(mount_R(np.pi / 2, 0, 0) @ [0, 0, 1], [0, 1, 0])  # turned left, it looks left
    assert (mount_R(0, 0.3, 0) @ [0, 0, 1])[2] < 0  # tilted down, it looks down


def test_people_are_masked_with_a_mosaic_over_their_box():
    import io

    from site_twin import people
    img = Image.fromarray(np.random.default_rng(0).integers(0, 255, (60, 80, 3), np.uint8))
    buf = io.BytesIO()
    img.save(buf, "JPEG", quality=95)
    jpg = buf.getvalue()
    assert people.mask(jpg, []) == jpg
    was, now = np.asarray(Image.open(io.BytesIO(jpg)).convert("L"), float), np.asarray(Image.open(io.BytesIO(people.mask(jpg, [(20, 10, 30, 30)]))).convert("L"), float)
    assert now[12:38, 22:48].std() < 0.7 * was[12:38, 22:48].std()  # the box is coarse now


def test_a_3d_lidars_sweeps_are_cut_at_the_height_of_the_lidar_to_be_simulated(tmp_path):
    from site_twin import cells
    from site_twin.source import Source
    # a lidar 1 m up on a robot at the origin: a wall 2 m ahead (returns at every height), the floor 3 m to the left
    wall = [(2.01, y, z - 1.0) for y in (-0.22, 0.01, 0.22) for z in (0.05, 0.2, 0.6, 1.0, 1.5)]
    floor = [(0.0, 3.0, -1.0)]
    sweep = np.array(wall + floor, np.float32)
    rows = cells.sliced([sweep] * 3, np.zeros((3, 3)), (np.eye(3), [0.0, 0.0, 1.0]), 0.2)
    hits = {(i, j) for i, j, n in rows["hits"].tolist() if n == 3}
    assert hits == {(40, -5), (40, 0), (40, 4)}  # the wall, where it is 0.2 m high
    free = {(i, j) for i, j, _ in rows["free"].tolist()}
    # the ray to the floor comes down through the band (0.15 to 0.25 m up) between 2.25 and 2.55 m out: only there
    assert free and all(i == 0 and 44 <= j <= 51 for i, j in free if j > 10)
    assert not any(i == 0 and 5 <= j <= 40 for i, j in free)  # of the floor beneath the rest of that ray it says nothing
    # nor do the rays to the wall say the way to it is clear: only the last half metre, where the lowest come down through the band
    assert not any(0 < i < 31 and abs(j) < 3 for i, j in free) and any(31 <= i < 40 for i, j in free)
    pts = cells.cloud([sweep], np.zeros((1, 3)), (np.eye(3), [0.0, 0.0, 1.0]), 0.02, (0.02, 2.5))
    assert len(pts) == 15 and np.allclose(sorted(set(pts[:, 2].round(3))), [0.05, 0.2, 0.6, 1.0, 1.5])  # heights, the floor left out
    run = tmp_path / "runs" / "r1"
    run.mkdir(parents=True)
    (tmp_path / "site.yaml").write_text("name: x\nrobot: {body: [-0.1, 0.1, -0.1, 0.1], lidar_height: 0.2}\nsensors: {lidar: {mount: [0, 0, 1.0, 0, 0, 0]}}\n")
    # the robot turns fast in the last second: sweeps taken then are smeared and are left out
    (run / "poses.csv").write_text("t,x,y,yaw\n0,0,0,0\n10,0,0,0\n11,0,0,1.0\n")
    np.savez(run / "scans.npz", t=np.array([1.0, 2.0, 3.0, 10.6]), counts=np.array([len(sweep)] * 4), points=np.vstack([sweep] * 4))
    got = Source(tmp_path).run("r1")
    assert {(i, j) for i, j, n in got.lidar()["hits"].tolist() if n == 3} == hits and got.has_depth()
    assert len(got.depth_points()) == 15
    (tmp_path / "site.yaml").write_text("name: x\nrobot: {body: [-0.1, 0.1, -0.1, 0.1]}\n")
    try:
        Source(tmp_path).run("r1").lidar()
        raise AssertionError("cut at no height")
    except SystemExit as e:
        assert "lidar_height" in str(e)


def test_a_camera_held_in_the_hand_with_no_map_builds_the_navigation_grade(tmp_path):
    """A phone's scan: depth frames each with its own pose in space, no robot, no map."""
    import math

    import cv2
    import yaml

    from site_twin import views
    from site_twin.__main__ import nav
    from site_twin.source import Source, mount_R, space_R
    src, w, h, f = tmp_path / "src", 96, 72, 60.0
    (src / "runs" / "walk" / "depth").mkdir(parents=True)
    (src / "site.yaml").write_text(yaml.safe_dump({
        "name": "room", "start": [2.0, 2.0, 0.0], "robot": {"body": [-0.15, 0.24, -0.12, 0.12], "lidar_height": 0.10},
        "sensors": {"phone": {"width": w, "height": h, "K": [f, 0, w / 2, 0, f, h / 2, 0, 0, 1], "range": [0.05, 6.0]}}}))
    u, v = np.meshgrid(np.arange(w) + 0.5, np.arange(h) + 0.5)
    rays = np.stack([(u - w / 2) / f, (v - h / 2) / f, np.ones_like(u)], -1)
    rows = ["file,camera,t,x,y,z,qx,qy,qz,qw"]
    n = 0
    for x, y in ((1.5, 2.0), (2.5, 2.0), (2.0, 1.5), (2.0, 2.5)):  # a 4 m room (walls at 0 and 4), the phone at 1.3 m
        for yaw in np.linspace(0, math.tau, 24, endpoint=False):
            R = mount_R(0.0, math.radians(30), 0.0)  # looking 30 degrees down
            c, s = math.cos(yaw), math.sin(yaw)
            R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]]) @ R
            d = rays @ R.T  # each pixel's ray in the room
            o = np.array([x, y, 1.3])
            with np.errstate(divide="ignore", invalid="ignore"):  # how far along each ray the floor or a wall is
                far = np.stack([np.where(d[..., 2] < 0, -o[2] / d[..., 2], np.inf),
                                np.where(d[..., 0] > 0, (4 - o[0]) / d[..., 0], np.where(d[..., 0] < 0, -o[0] / d[..., 0], np.inf)),
                                np.where(d[..., 1] > 0, (4 - o[1]) / d[..., 1], np.where(d[..., 1] < 0, -o[1] / d[..., 1], np.inf))]).min(0)
            cv2.imwrite(str(src / "runs" / "walk" / "depth" / f"{n}.png"), np.clip(far * 1000, 0, 65535).astype(np.uint16))
            turn = cv2.Rodrigues(R)[0].ravel()  # the pose as a quaternion
            angle = float(np.linalg.norm(turn))
            q = (*(turn / angle * math.sin(angle / 2)), math.cos(angle / 2))
            assert np.allclose(space_R(q), R, atol=1e-9)
            rows.append(f"{n}.png,phone,{n},{x},{y},1.3,{q[0]},{q[1]},{q[2]},{q[3]}")
            n += 1
    (src / "runs" / "walk" / "depth.csv").write_text("\n".join(rows) + "\n")
    (src / "runs" / "walk" / "photos.csv").write_text("\n".join(rows[:2]) + "\n")
    got = nav(Source(src), ["walk"], tmp_path / "site", "room")
    assert got["checks"]["format_conformance"]["result"] == got["checks"]["collision_completeness"]["result"] == "pass"
    pgm, cx, cy = navmap.read(tmp_path / "site" / "nav")
    occ = pgm == navmap.OCCUPIED
    inside = (cx > 0.3) & (cx < 3.7) & (cy > 0.3) & (cy < 3.7)
    assert (pgm[inside] == navmap.FREE).mean() > 0.9 and not occ[inside].any()  # the floor is seen free, nothing stands on it
    edge = occ & ((np.abs(cx) < 0.1) | (np.abs(cx - 4) < 0.1) | (np.abs(cy) < 0.1) | (np.abs(cy - 4) < 0.1))
    assert edge.sum() > 200 and edge.sum() == occ.sum()  # ...and the four walls stand where they are, 5 cm cells
    shot = Source(src).run("walk").photos()[0]  # the photo's place and tilt come out of its pose
    assert abs(shot["z"] - 1.3) < 1e-9 and abs(shot["pitch"] - math.radians(30)) < 1e-9 and abs(shot["roll"]) < 1e-9
    R = mount_R(0.7, 0.3, 0.2)  # turned, tilted and rolled: all three come back out
    turn = cv2.Rodrigues(R)[0].ravel()
    q = (*(turn / np.linalg.norm(turn) * math.sin(np.linalg.norm(turn) / 2)), math.cos(np.linalg.norm(turn) / 2))
    (src / "runs" / "walk" / "photos.csv").write_text(f"file,camera,t,x,y,z,qx,qy,qz,qw\na.jpg,phone,0,1,1,1.2,{q[0]},{q[1]},{q[2]},{q[3]}\n")
    tilted = Source(src).run("walk").photos()[0]
    assert np.allclose([tilted[k] for k in ("yaw", "pitch", "roll")], [0.7, 0.3, 0.2], atol=1e-9)
    cam = Source(src).cameras()["phone"]
    uv = views.pixels({**cam, "D": [0.0] * 5}, shot, np.array([(1.5 + 1.3 / math.tan(math.radians(30)), 2.0)]))
    assert np.allclose(uv, [[w / 2, h / 2]], atol=1e-6)  # the floor straight ahead where the camera looks: mid frame


def test_a_phone_apps_scan_is_made_a_source_with_the_floor_at_zero(tmp_path):
    """Polycam's raw data and 3D Scanner App's All Data, of the same walk round a 4 m room: ARKit's frames (y up,
    the origin where the scan began 1.3 m above the floor, the camera looking down its own -z)."""
    import math

    import cv2

    from site_twin import from_phone
    from site_twin.__main__ import nav
    from site_twin.source import Source, mount_R
    w, h, f, pw, ph = 96, 72, 60.0, 384, 288  # the depth frames a quarter of the photos' size
    u, v = np.meshgrid(np.arange(w) + 0.5, np.arange(h) + 0.5)
    rays = np.stack([(u - w / 2) / f, (v - h / 2) / f, np.ones_like(u)], -1)
    poly, scan = tmp_path / "polycam" / "keyframes", tmp_path / "scan"
    for d in (poly / "images", poly / "cameras", poly / "depth", poly / "confidence", scan):
        d.mkdir(parents=True)
    began, n = np.array([1.5, 2.0, 1.3]), 0
    for x, y in ((1.5, 2.0), (2.5, 2.0), (2.0, 1.5), (2.0, 2.5)):
        for yaw in np.linspace(0, math.tau, 24, endpoint=False):
            c, s = math.cos(yaw), math.sin(yaw)
            R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]]) @ mount_R(0.0, math.radians(30), 0.0)
            d, o = rays @ R.T, np.array([x, y, 1.3])
            with np.errstate(divide="ignore", invalid="ignore"):
                far = np.stack([np.where(d[..., 2] < 0, -o[2] / d[..., 2], np.inf),
                                np.where(d[..., 0] > 0, (4 - o[0]) / d[..., 0], np.where(d[..., 0] < 0, -o[0] / d[..., 0], np.inf)),
                                np.where(d[..., 1] > 0, (4 - o[1]) / d[..., 1], np.where(d[..., 1] < 0, -o[1] / d[..., 1], np.inf))]).min(0)
            depth = np.clip(far * 1000, 0, 65535).astype(np.uint16)
            conf = np.full((h, w), 2, np.uint8)
            conf[:, :4], depth[:, :4] = 0, 700  # a strip the phone was not sure of, and wrong: it must not be used
            pose = np.column_stack((from_phone.UP.T @ R @ from_phone.OPTICAL, from_phone.UP.T @ (o - began)))  # as ARKit has it
            k = [f * pw / w, 0, pw / 2, 0, f * ph / h, ph / 2, 0, 0, 1]
            photo = np.zeros((ph, pw, 3), np.uint8)
            cv2.imwrite(str(poly / "images" / f"{1000 + n}.jpg"), photo)
            cv2.imwrite(str(poly / "depth" / f"{1000 + n}.png"), depth)
            cv2.imwrite(str(poly / "confidence" / f"{1000 + n}.png"), conf * 127)
            (poly / "cameras" / f"{1000 + n}.json").write_text(json.dumps(
                {"fx": k[0], "fy": k[4], "cx": k[2], "cy": k[5], "width": pw, "height": ph, "timestamp": n,
                 **{f"t_{i}{j}": pose[i, j] for i in range(3) for j in range(4)}}))
            cv2.imwrite(str(scan / f"frame_{n:05d}.jpg"), photo)
            cv2.imwrite(str(scan / f"depth_{n:05d}.png"), depth)
            cv2.imwrite(str(scan / f"conf_{n:05d}.png"), conf)
            (scan / f"frame_{n:05d}.json").write_text(json.dumps(
                {"cameraPoseARFrame": [*pose.ravel().tolist(), 0, 0, 0, 1], "intrinsics": k, "time": n * 0.1}))
            n += 1
    for app, folder in (("polycam", tmp_path / "polycam"), ("3dscanner", scan)):
        src = tmp_path / f"src_{app}"
        made = from_phone.write(app, folder, src, "room", "walk", source.KACHAKA_BODY, source.KACHAKA_LIDAR_M)
        assert made["frames"] == made["photos"] == 96 and abs(made["floor_below_where_the_scan_began_m"] - 1.3) < 0.02
        shot = Source(src).run("walk").photos()[0]
        assert abs(shot["z"] - 1.3) < 0.02 and abs(shot["pitch"] - math.radians(30)) < 1e-3 and shot["path"].exists()
        got = nav(Source(src), ["walk"], tmp_path / f"site_{app}", "room")
        assert got["checks"]["format_conformance"]["result"] == got["checks"]["collision_completeness"]["result"] == "pass"
        pgm, cx, cy = navmap.read(tmp_path / f"site_{app}" / "nav")
        cx, cy = cx + began[0], cy + began[1]  # the source's frame begins where the scan did
        occ = pgm == navmap.OCCUPIED
        inside = (cx > 0.3) & (cx < 3.7) & (cy > 0.3) & (cy < 3.7)
        assert (pgm[inside] == navmap.FREE).mean() > 0.9 and not occ[inside].any()
        edge = occ & ((np.abs(cx) < 0.1) | (np.abs(cx - 4) < 0.1) | (np.abs(cy) < 0.1) | (np.abs(cy - 4) < 0.1))
        assert edge.sum() > 200 and edge.sum() == occ.sum()


def test_a_source_in_a_frame_of_its_own_is_laid_on_a_sites_map(tmp_path, monkeypatch):
    import math

    import yaml

    from site_twin import place
    from site_twin.source import Source, space_q, space_R
    pgm = np.full((200, 240), navmap.FREE, np.uint8)  # a room with a corner cut out and two posts: alike no way round
    for r0, r1, c0, c1 in ((20, 21, 20, 200), (20, 150, 20, 21), (150, 151, 20, 120), (90, 150, 120, 121), (90, 91, 120, 200),
                           (20, 90, 200, 201), (50, 53, 60, 63), (120, 123, 90, 93)):
        pgm[r0:r1, c0:c1] = navmap.OCCUPIED
    rows, cols = np.nonzero(pgm == navmap.OCCUPIED)
    on_map = np.column_stack((-3.0 + (cols + 0.5) * 0.05, 5.0 + (199 - rows + 0.5) * 0.05))
    yaw, move = 2.1, np.array([4.4, -1.7])  # the map's frame from the source's own
    c, s = math.cos(yaw), math.sin(yaw)
    own = (on_map - move) @ np.array([[c, -s], [s, c]])
    got = place.fit(own, pgm, 0.05, (-3.0, 5.0))
    assert abs(math.remainder(got["yaw"] - yaw, math.tau)) < math.radians(0.3) and abs(got["x"] - move[0]) < 0.05 and abs(got["y"] - move[1]) < 0.05  # within a cell
    assert got["share_on_the_map"] > 0.95 and got["share_turned_otherwise"] < 0.8
    # the source's rows are rewritten by that turn and shift, heights and tilts as they were
    src = tmp_path / "src"
    (src / "runs" / "walk").mkdir(parents=True)
    (src / "site.yaml").write_text(yaml.safe_dump({"name": "room", "start": [1.0, 0.0, 0.0], "robot": {"body": [-0.1, 0.1, -0.1, 0.1], "lidar_height": 0.1}}))
    q = space_q(space_R((0.1, -0.2, 0.3, 0.9)))
    (src / "runs" / "walk" / "depth.csv").write_text(f"file,camera,t,x,y,z,qx,qy,qz,qw\na.png,phone,0,1.0,2.0,1.3,{q[0]},{q[1]},{q[2]},{q[3]}\n")
    (tmp_path / "onto" / "nav").mkdir(parents=True)
    navmap.Image.fromarray(pgm).save(tmp_path / "onto" / "nav" / "map.pgm")
    (tmp_path / "onto" / "nav" / "map.yaml").write_text(yaml.safe_dump({"image": "map.pgm", "resolution": 0.05, "origin": [-3.0, 5.0, 0.0]}))
    monkeypatch.setattr(source.Run, "lidar", lambda run: {"hits": np.array([[0, 0, 9]]), "free": np.array([[1, 0, 9]])})
    asked = tmp_path / "src" / "runs" / "walk" / "depth.csv"
    as_it_came = asked.read_text()
    # a rewriting that stopped halfway (the file changed, the source not yet marked) is undone first, not turned twice
    asked.with_name("depth.csv.before-place").write_text(as_it_came)
    asked.write_text(as_it_came.replace("1.0,2.0,1.3", "7.0,7.0,1.3"))
    monkeypatch.setattr(place, "fit", lambda *a: {"yaw": math.pi / 2, "x": 10.0, "y": 20.0, "share_on_the_map": 1.0, "share_turned_otherwise": 0.0})
    place.write(Source(src), ["walk"], tmp_path / "onto")
    assert asked.with_name("depth.csv.before-place").read_text() == as_it_came  # kept as it came
    row = Source(src).run("walk")
    import csv
    r = next(csv.DictReader((src / "runs" / "walk" / "depth.csv").open()))
    assert np.allclose([float(r["x"]), float(r["y"]), float(r["z"])], [10.0 - 2.0, 20.0 + 1.0, 1.3], atol=1e-3)
    turn = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1.0]])
    assert np.allclose(space_R([r[k] for k in ("qx", "qy", "qz", "qw")]), turn @ space_R(q), atol=1e-5)
    assert np.allclose(Source(src).site["start"], [10.0, 21.0, math.pi / 2], atol=1e-3) and row.name == "walk"


def test_a_point_cloud_alone_gives_the_cells_at_the_lidars_height(tmp_path):
    """A scan that came as a cloud with no poses: a cell stands where the cloud has points at the lidar's height,
    and is free where it has the floor and nothing on it up to there."""
    import yaml

    from site_twin.source import Source, write_ply
    rng = np.random.default_rng(0)
    floor = np.column_stack((rng.uniform(0, 2, 40000), rng.uniform(0, 2, 40000), rng.uniform(-0.01, 0.01, 40000)))
    wall = np.column_stack((rng.uniform(0, 2, 8000), rng.uniform(1.0, 1.05, 8000), rng.uniform(0.0, 2.0, 8000)))
    top = np.column_stack((rng.uniform(0.2, 0.6, 4000), rng.uniform(0.2, 0.6, 4000), rng.uniform(0.70, 0.72, 4000)))  # a table top
    src = tmp_path / "src"
    (src / "runs" / "scan").mkdir(parents=True)
    (src / "site.yaml").write_text(yaml.safe_dump({"name": "room", "robot": {"body": [-0.1, 0.1, -0.1, 0.1], "lidar_height": 0.1}}))
    write_ply(src / "runs" / "scan" / "depth.ply", np.vstack((floor, wall, top)))
    rows = Source(src).run("scan").lidar()
    hit = {(int(i), int(j)) for i, j, n in rows["hits"] if n >= 3}
    free = {(int(i), int(j)) for i, j, _ in rows["free"]}
    assert {(i, 20) for i in range(40)} <= hit and not hit & free
    assert (6, 6) in free and (30, 5) in free and (10, 20) not in free  # under the table top the floor is free; the wall is not


def test_a_lidar_says_nothing_nearer_or_farther_than_its_range(tmp_path):
    import math

    import yaml

    from site_twin.source import Source
    src = tmp_path / "src"
    (src / "runs" / "r").mkdir(parents=True)
    site = {"name": "room", "robot": {"body": [-0.1, 0.1, -0.1, 0.1]}, "sensors": {"lidar": {"mount": [0, 0, 0.1, 0, 0, 0]}}}
    (src / "runs" / "r" / "poses.csv").write_text("t,x,y,yaw\n0,0,0,0\n9,0,0,0\n")
    ranges = np.tile([0.2, 2.0, 9.0], (5, 1))  # the robot's own body, a wall, a reflection far off
    np.savez(src / "runs" / "r" / "scans.npz", t=np.arange(5.0), angle_min=0.0, angle_step=math.pi / 2, ranges=ranges)

    def hits():
        (src / "site.yaml").write_text(yaml.safe_dump(site))
        return {(int(i), int(j)) for i, j, _ in Source(src).run("r").lidar()["hits"]}
    assert hits() == {(4, 0), (0, 40)}  # no farthest said: as far as a ray is traced free, and no farther
    site["sensors"]["lidar"]["range"] = [0.3, 12.0]
    assert hits() == {(0, 40), (-180, 0)}
    site["sensors"]["lidar"]["range"] = [0.3, 8.0]
    assert hits() == {(0, 40)}


def test_a_phones_scan_is_a_source_of_its_own(tmp_path):
    import pytest

    from site_twin import from_phone
    (tmp_path / "src").mkdir()
    (tmp_path / "src" / "site.yaml").write_text("name: room\n")
    with pytest.raises(SystemExit, match="a source of its own"):
        from_phone.write("polycam", tmp_path / "scan", tmp_path / "src", "room", "again", source.KACHAKA_BODY, 0.1)
