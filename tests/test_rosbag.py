"""A ROS 2 recording is made a source: the lidar's scans as they were, the pose as /tf had the base on the map, the
sensors as /tf_static has them mounted; a recording that does not say where the robot was on a map is refused."""
import csv
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest
import yaml
from PIL import Image

pytest.importorskip("rosbags")
TOOL = Path(__file__).resolve().parents[1] / "tools" / "source_to_rosbag.py"


def _source(tmp_path):
    src = tmp_path / "src"
    run = src / "runs" / "r"
    (run / "photos").mkdir(parents=True)
    (src / "map").mkdir()
    Image.fromarray(np.full((40, 40), 254, np.uint8)).save(src / "map" / "map.pgm")
    (src / "map" / "map.yaml").write_text(yaml.safe_dump({"image": "map.pgm", "resolution": 0.05, "origin": [0.0, 0.0, 0.0],
                                                           "negate": 0, "occupied_thresh": 0.65, "free_thresh": 0.25}))
    (src / "site.yaml").write_text(yaml.safe_dump({"name": "room", "robot": {"body": [-0.2, 0.2, -0.15, 0.15]}, "sensors": {
        "lidar": {"R": [[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]], "t": [0.1, 0.0, 0.2], "range": [0.1, 8.0]},
        "front": {"width": 8, "height": 6, "K": [5.0, 0, 4, 0, 5.0, 3, 0, 0, 1], "D": [0.0] * 5, "mount": [0.15, 0.0, 0.3, 0.0, 0.1, 0.0]},
        "depth": {"width": 4, "height": 3, "K": [3.0, 0, 2, 0, 3.0, 1.5, 0, 0, 1], "D": [0.0] * 5, "mount": [0.12, 0.0, 0.4, 0.0, 0.3, 0.0]}}}))
    import cv2
    (run / "depth").mkdir()
    cv2.imwrite(str(run / "depth" / "d0.png"), (np.arange(12).reshape(3, 4) * 100 + 500).astype(np.uint16))
    with (run / "depth.csv").open("w", newline="") as f:
        csv.writer(f).writerows([["file", "camera", "t"], ["d0.png", "depth", 11.5]])
    with (run / "poses.csv").open("w", newline="") as f:
        csv.writer(f).writerows([["t", "x", "y", "yaw"], *[(10 + k * 0.5, 0.5 + 0.1 * k, 1.0, 0.02 * k) for k in range(9)]])
    ranges = np.full((4, 6), 2.0, np.float32)
    ranges[1, 2] = 0.0  # no return
    np.savez(run / "scans.npz", t=np.array([10.0, 11.0, 12.0, 13.0]), angle_min=-1.0, angle_step=0.4, ranges=ranges)
    Image.fromarray(np.zeros((6, 8, 3), np.uint8)).save(run / "photos" / "front-00000.jpg")
    with (run / "photos.csv").open("w", newline="") as f:
        csv.writer(f).writerows([["file", "camera", "t"], ["front-00000.jpg", "front", 11.0]])
    return src


def test_a_recording_comes_back_the_source_it_was_made_of(tmp_path):
    from site_twin import from_rosbag
    src = _source(tmp_path)
    subprocess.run([sys.executable, str(TOOL), str(src), "r", str(tmp_path / "rec")], check=True, capture_output=True)
    got = from_rosbag.write(tmp_path / "rec", tmp_path / "out", src / "map" / "map.yaml", (-0.2, 0.2, -0.15, 0.15), "room", "r",
                            image="/camera/image/compressed", camera_info="/camera/camera_info", depth="/depth/image", depth_info="/depth/camera_info")
    assert (got["scans"], got["photos"], got["lidar"], got["depth_frames"]) == (4, 1, "/scan", 1)
    import cv2
    from site_twin.source import Source
    assert np.array_equal(cv2.imread(str(tmp_path / "out" / "runs" / "r" / "depth" / "depth-00000.png"), cv2.IMREAD_UNCHANGED),
                          cv2.imread(str(src / "runs" / "r" / "depth" / "d0.png"), cv2.IMREAD_UNCHANGED))
    assert np.allclose(Source(tmp_path / "out").run("r").depth_points(), Source(src).run("r").depth_points(), atol=1e-4)  # the same points on the map
    z, was = np.load(tmp_path / "out" / "runs" / "r" / "scans.npz"), np.load(src / "runs" / "r" / "scans.npz")
    assert np.array_equal(z["ranges"], was["ranges"]) and float(z["angle_step"]) == pytest.approx(0.4)
    said, asked = yaml.safe_load((tmp_path / "out" / "site.yaml").read_text()), yaml.safe_load((src / "site.yaml").read_text())
    assert np.allclose(said["sensors"]["lidar"]["R"], asked["sensors"]["lidar"]["R"], atol=1e-6)
    assert np.allclose(said["sensors"]["front"]["mount"], asked["sensors"]["front"]["mount"], atol=1e-6)
    assert said["robot"]["lidar_height"] == 0.2 and said["sensors"]["lidar"]["range"] == pytest.approx([0.1, 8.0])
    with (tmp_path / "out" / "runs" / "r" / "poses.csv").open() as f:
        poses = [[float(v) for v in r.values()] for r in csv.DictReader(f)]
    at_11 = min(poses, key=lambda p: abs(p[0] - 11.0))  # between two of /tf's times: where the base was then
    assert at_11[1:] == pytest.approx([0.7, 1.0, 0.04], abs=1e-3)


def test_a_recording_that_does_not_say_where_the_robot_was_on_a_map_is_refused(tmp_path):
    from site_twin import from_rosbag
    src = _source(tmp_path)
    subprocess.run([sys.executable, str(TOOL), str(src), "r", str(tmp_path / "rec")], check=True, capture_output=True)
    with pytest.raises(SystemExit) as e:
        from_rosbag.write(tmp_path / "rec", tmp_path / "out", src / "map" / "map.yaml", (-0.2, 0.2, -0.15, 0.15), "room", fixed="world")
    assert "localising" in str(e.value)


def test_a_recording_without_a_map_is_read_where_its_wheels_say_when_asked_either(tmp_path):
    from site_twin import from_rosbag
    src = _source(tmp_path)
    subprocess.run([sys.executable, str(TOOL), str(src), "r", str(tmp_path / "rec"), "--odometry-only"], check=True, capture_output=True)
    with pytest.raises(SystemExit) as e:
        from_rosbag.write(tmp_path / "rec", tmp_path / "a", None, (-0.2, 0.2, -0.15, 0.15), "room", "r", image="/camera/image/compressed", camera_info="/camera/camera_info")
    assert "localising" in str(e.value)
    got = from_rosbag.write(tmp_path / "rec", tmp_path / "b", None, (-0.2, 0.2, -0.15, 0.15), "room", "r", fixed=None, image="/camera/image/compressed", camera_info="/camera/camera_info")
    assert got["fixed"] == "odom" and got["scans"] == 4


def test_compare_wants_two_recordings_made_without_a_map(tmp_path):
    from site_twin import compare
    src = _source(tmp_path)
    subprocess.run([sys.executable, str(TOOL), str(src), "r", str(tmp_path / "rec"), "--odometry-only"], check=True, capture_output=True)
    with pytest.raises(SystemExit) as e:
        compare.compare(tmp_path / "scene.usda", [tmp_path / "rec"], tmp_path / "out", body=(-0.2, 0.2, -0.15, 0.15), said=lambda line: None)
    assert "twice" in str(e.value)
