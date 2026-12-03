"""Drives the simulated NovaCarter about for SECONDS of its own clock and keeps what it senses, raw (OUT.npz).

  python ros_record.py OUT.npz SECONDS --simulated

IT DRIVES THE ROBOT: it publishes /cmd_vel itself (up to 0.6 m/s, turning away from what its lidar sees ahead), with
no map and no regard for people. It is for a robot in a simulator. For a real robot, keep the topics this
subscribes to while somebody or the robot's own navigation drives it, and bring them to a source the same way.
"""
import math, sys, time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, LaserScan, Image, CameraInfo
from tf2_msgs.msg import TFMessage

if "--simulated" not in sys.argv[3:]:
    sys.exit("this drives the robot by itself (/cmd_vel): say --simulated to confirm the robot is in a simulator")
out, seconds = sys.argv[1], float(sys.argv[2])
rclpy.init()
n = Node("site_twin_recorder")
stamp = lambda h: h.stamp.sec + h.stamp.nanosec * 1e-9
odom, sweeps, scans, shots, static, info, state = [], [], [], [], {}, {}, {"ahead": 9.0, "left": 9.0, "right": 9.0, "t": None, "shot": -9, "sweep": -9}

def on_odom(m):
    q = m.pose.pose.orientation
    odom.append((stamp(m.header), m.pose.pose.position.x, m.pose.pose.position.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))))
    state["t"] = stamp(m.header)

def on_cloud(m):
    t = stamp(m.header)
    if t - state["sweep"] < 0.2: return
    state["sweep"] = t
    pts = np.frombuffer(bytes(m.data), np.float32).reshape(-1, m.point_step // 4)[:, :3]
    sweeps.append((t, pts.copy()))

def on_scan(m):
    r = np.array(m.ranges, np.float32)
    r[~np.isfinite(r) | (r < m.range_min) | (r > m.range_max)] = 0.0
    scans.append((stamp(m.header), r))
    info["scan"] = (m.angle_min, m.angle_increment, m.header.frame_id)
    a = m.angle_min + m.angle_increment * np.arange(len(r))
    near = lambda lo, hi: float(np.min(r[(a > lo) & (a < hi) & (r > 0)], initial=9.0))
    state["ahead"], state["left"], state["right"] = near(-0.35, 0.35), near(0.35, 1.4), near(-1.4, -0.35)

def on_image(m):
    t = stamp(m.header)
    if t - state["shot"] < 0.5: return
    state["shot"] = t
    shots.append((t, np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width, -1)[:, :, :3].copy(), m.encoding))

def on_info(m):
    info["camera"] = (m.width, m.height, list(m.k), list(m.d), m.header.frame_id, m.distortion_model)

def on_static(m):
    for t in m.transforms:
        tr, q = t.transform.translation, t.transform.rotation
        static[(t.header.frame_id, t.child_frame_id)] = (tr.x, tr.y, tr.z, q.x, q.y, q.z, q.w)

n.create_subscription(Odometry, "/chassis/odom", on_odom, 50)
n.create_subscription(PointCloud2, "/front_3d_lidar/lidar_points", on_cloud, qos_profile_sensor_data)
n.create_subscription(LaserScan, "/front_sick_link/laser_scan", on_scan, qos_profile_sensor_data)
n.create_subscription(Image, "/front_stereo_camera/left/image_raw", on_image, qos_profile_sensor_data)
n.create_subscription(CameraInfo, "/front_stereo_camera/left/camera_info", on_info, qos_profile_sensor_data)
n.create_subscription(TFMessage, "/tf_static", on_static, QoSProfile(depth=50, durability=DurabilityPolicy.TRANSIENT_LOCAL))
n.create_subscription(TFMessage, "/tf", on_static, 50)
cmd = n.create_publisher(Twist, "/cmd_vel", 10)
t0, wall = None, time.time()
while rclpy.ok() and time.time() - wall < 900:
    rclpy.spin_once(n, timeout_sec=0.05)
    if state["t"] is None: continue
    t0 = t0 if t0 is not None else state["t"]
    dt = state["t"] - t0
    if dt > seconds: break
    v = Twist()
    if dt < 14:  # first a look all round, then on wherever there is room
        v.angular.z = 0.5
    elif state["ahead"] < 1.5:
        v.angular.z = 0.6 if state["left"] >= state["right"] else -0.6
    else:
        v.linear.x = 0.6
        v.angular.z = 0.25 * (min(state["left"], 2.0) - min(state["right"], 2.0))
    cmd.publish(v)
for _ in range(10):
    cmd.publish(Twist()); rclpy.spin_once(n, timeout_sec=0.05)
frames = {k: v for k, v in static.items() if "odom" not in k and "map" not in k}
np.savez_compressed(out, odom=np.array(odom), sweep_t=np.array([t for t, _ in sweeps]), sweep_n=np.array([len(p) for _, p in sweeps]),
                    sweep_points=np.vstack([p for _, p in sweeps]) if sweeps else np.zeros((0, 3), np.float32),
                    scan_t=np.array([t for t, _ in scans]), scan_ranges=np.array([r for _, r in scans]), scan_info=np.array(info.get("scan", (0, 0, "")), dtype=object),
                    shot_t=np.array([t for t, _, _ in shots]), shots=np.array([s for _, s, _ in shots]), shot_encoding=shots[0][2] if shots else "",
                    camera=np.array(info.get("camera", ()), dtype=object), frames=np.array(list(frames.items()), dtype=object))
print(len(odom), "poses", len(sweeps), "sweeps", len(scans), "scans", len(shots), "shots", sorted(frames))
