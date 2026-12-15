"""A run of a source written as a ROS 2 recording (rosbag2), as a robot localising on its map would have recorded
it: to try from-rosbag on, where no robot of one's own is at hand.

  python tools/source_to_rosbag.py SOURCE RUN BAG [--odometry-only]

--odometry-only leaves the map out of /tf, as a robot recorded without localising would.

Only what from-rosbag reads: /tf (map to odom, odom to base_link), /tf_static (the lidar and the camera on the
robot), /scan (a planar lidar's scans as they were kept), /camera/image/compressed and /camera/camera_info, and, where the
source has depth frames from a camera on the robot, /depth/image and /depth/camera_info.
"""
import csv
import math
import sys
from pathlib import Path

import numpy as np
import yaml
from rosbags.rosbag2 import Writer
from rosbags.typesys import Stores, get_typestore

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from site_twin.source import mount_R  # noqa: E402

src, run, bag = Path(sys.argv[1]), sys.argv[2], Path(sys.argv[3])
with_map = "--odometry-only" not in sys.argv[4:]
site = yaml.safe_load((src / "site.yaml").read_text())
ts = get_typestore(Stores.ROS2_JAZZY)
T = ts.types
Time, Header = T["builtin_interfaces/msg/Time"], T["std_msgs/msg/Header"]
head = lambda t, frame: Header(stamp=Time(sec=int(t), nanosec=int(round((t - int(t)) * 1e9)) % 1_000_000_000), frame_id=frame)


def quat(R):
    w = math.sqrt(max(0.0, 1 + R[0][0] + R[1][1] + R[2][2])) / 2
    if w > 1e-6:
        return ((R[2][1] - R[1][2]) / (4 * w), (R[0][2] - R[2][0]) / (4 * w), (R[1][0] - R[0][1]) / (4 * w), w)
    k = int(np.argmax([R[0][0], R[1][1], R[2][2]]))  # a half turn: by the largest of the diagonal
    i, j = (k + 1) % 3, (k + 2) % 3
    s = math.sqrt(max(0.0, 1 + R[k][k] - R[i][i] - R[j][j])) * 2
    q = [0.0, 0.0, 0.0, (R[j][i] - R[i][j]) / s]
    q[k], q[i], q[j] = s / 4, (R[i][k] + R[k][i]) / s, (R[j][k] + R[k][j]) / s
    return tuple(q)


def tf(t, parent, child, xyz, q):
    return T["geometry_msgs/msg/TransformStamped"](header=head(t, parent), child_frame_id=child, transform=T["geometry_msgs/msg/Transform"](
        translation=T["geometry_msgs/msg/Vector3"](x=float(xyz[0]), y=float(xyz[1]), z=float(xyz[2])),
        rotation=T["geometry_msgs/msg/Quaternion"](x=float(q[0]), y=float(q[1]), z=float(q[2]), w=float(q[3]))))


with (src / "runs" / run / "poses.csv").open() as f:
    poses = [(float(r["t"]), float(r["x"]), float(r["y"]), float(r["yaw"])) for r in csv.DictReader(f)]
z = np.load(src / "runs" / run / "scans.npz")
lidar, cam = site["sensors"]["lidar"], site["sensors"].get("front")
with Writer(bag, version=9) as w:
    put = lambda conn, t, msg, kind: w.write(conn, int(t * 1e9), ts.serialize_cdr(msg, kind))
    c_tf = w.add_connection("/tf", "tf2_msgs/msg/TFMessage", typestore=ts)
    c_static = w.add_connection("/tf_static", "tf2_msgs/msg/TFMessage", typestore=ts)
    c_scan = w.add_connection("/scan", "sensor_msgs/msg/LaserScan", typestore=ts)
    t0 = poses[0][0]
    fixed = [tf(t0, "base_link", "lidar_link", lidar["t"], quat(lidar["R"]))]
    if cam:
        fixed.append(tf(t0, "base_link", "camera_optical", cam["mount"][:3], quat(mount_R(*cam["mount"][3:]).tolist())))
    put(c_static, t0, T["tf2_msgs/msg/TFMessage"](transforms=fixed), "tf2_msgs/msg/TFMessage")
    for t, x, y, yaw in poses:  # the map to odom as a localiser says it (here: no drift), odom to the base as the wheels say it
        put(c_tf, t, T["tf2_msgs/msg/TFMessage"](transforms=[
            *([tf(t, "map", "odom", (0, 0, 0), (0, 0, 0, 1))] if with_map else []),
            tf(t, "odom", "base_link", (x, y, 0), (0, 0, math.sin(yaw / 2), math.cos(yaw / 2)))]), "tf2_msgs/msg/TFMessage")
    a0, da = float(z["angle_min"]), float(z["angle_step"])
    near, far = lidar.get("range") or (0.05, 100.0)
    for t, r in zip(z["t"], z["ranges"]):
        r = np.where(r > 0, r, np.inf).astype(np.float32)  # no return, as a driver says it
        put(c_scan, t, T["sensor_msgs/msg/LaserScan"](header=head(float(t), "lidar_link"), angle_min=a0, angle_max=a0 + da * (len(r) - 1),
            angle_increment=da, time_increment=0.0, scan_time=0.0, range_min=float(near), range_max=float(far), ranges=r,
            intensities=np.zeros(0, np.float32)), "sensor_msgs/msg/LaserScan")
    if cam and (src / "runs" / run / "photos.csv").exists():
        c_img = w.add_connection("/camera/image/compressed", "sensor_msgs/msg/CompressedImage", typestore=ts)
        c_info = w.add_connection("/camera/camera_info", "sensor_msgs/msg/CameraInfo", typestore=ts)
        roi = T["sensor_msgs/msg/RegionOfInterest"](x_offset=0, y_offset=0, height=0, width=0, do_rectify=False)
        with (src / "runs" / run / "photos.csv").open() as f:
            for row in csv.DictReader(f):
                t = float(row["t"])
                put(c_info, t, T["sensor_msgs/msg/CameraInfo"](header=head(t, "camera_optical"), height=cam["height"], width=cam["width"],
                    distortion_model="rational_polynomial" if len(cam["D"]) > 5 else "plumb_bob", d=np.array(cam["D"], float),
                    k=np.array(cam["K"], float), r=np.eye(3).reshape(-1), p=np.zeros(12), binning_x=0, binning_y=0, roi=roi), "sensor_msgs/msg/CameraInfo")
                jpg = (src / "runs" / run / "photos" / row["file"]).read_bytes()
                put(c_img, t, T["sensor_msgs/msg/CompressedImage"](header=head(t, "camera_optical"), format="jpeg",
                    data=np.frombuffer(jpg, np.uint8)), "sensor_msgs/msg/CompressedImage")
    deep = site["sensors"].get("depth")
    if deep and (src / "runs" / run / "depth.csv").exists():
        import cv2
        c_d = w.add_connection("/depth/image", "sensor_msgs/msg/Image", typestore=ts)
        c_di = w.add_connection("/depth/camera_info", "sensor_msgs/msg/CameraInfo", typestore=ts)
        roi = T["sensor_msgs/msg/RegionOfInterest"](x_offset=0, y_offset=0, height=0, width=0, do_rectify=False)
        R = deep["R"] if "R" in deep else mount_R(*deep["mount"][3:]).tolist()
        put(c_static, t0, T["tf2_msgs/msg/TFMessage"](transforms=[tf(t0, "base_link", "depth_optical", deep.get("t") or deep["mount"][:3], quat(R))]),
            "tf2_msgs/msg/TFMessage")
        with (src / "runs" / run / "depth.csv").open() as f:
            for row in csv.DictReader(f):
                t = float(row["t"])
                d = cv2.imread(str(src / "runs" / run / "depth" / row["file"]), cv2.IMREAD_UNCHANGED).astype("<u2")
                put(c_di, t, T["sensor_msgs/msg/CameraInfo"](header=head(t, "depth_optical"), height=deep["height"], width=deep["width"],
                    distortion_model="plumb_bob", d=np.array(deep.get("D") or [0.0] * 5, float), k=np.array(deep["K"], float),
                    r=np.eye(3).reshape(-1), p=np.zeros(12), binning_x=0, binning_y=0, roi=roi), "sensor_msgs/msg/CameraInfo")
                put(c_d, t, T["sensor_msgs/msg/Image"](header=head(t, "depth_optical"), height=d.shape[0], width=d.shape[1], encoding="16UC1",
                    is_bigendian=0, step=d.shape[1] * 2, data=np.frombuffer(d.tobytes(), np.uint8)), "sensor_msgs/msg/Image")
print("written", bag)
