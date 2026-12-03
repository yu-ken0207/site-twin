"""The recording of the simulated NovaCarter (raw.npz) made two sources: one with its 3D lidar, one with its planar.

  python ros_record_to_source.py RAW.npz OUT_DIR MAP.yaml START_X,START_Y,START_YAW

MAP.yaml: the Nav2 map the robot was on; START: where on it the robot stood when its odometry began (what Nav2 is
told as its initial pose).
"""
import sys, math, csv
from pathlib import Path
import numpy as np, yaml
from PIL import Image
raw, out, map_yaml = sys.argv[1], Path(sys.argv[2]), Path(sys.argv[3])
START = tuple(float(v) for v in sys.argv[4].split(","))
z = np.load(raw, allow_pickle=True)
frames = {tuple(k): np.array(v, float) for k, v in z["frames"]}
def Rt(child):
    x, y, zz, qx, qy, qz, qw = frames[("base_link", child)]
    R = np.array([[1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
                  [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
                  [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)]])
    return R.round(6).tolist(), [float(x), float(y), float(zz)]
o = z["odom"]
c, s = math.cos(START[2]), math.sin(START[2])
poses = np.column_stack((o[:, 0], START[0] + c * o[:, 1] - s * o[:, 2], START[1] + s * o[:, 1] + c * o[:, 2], o[:, 3] + START[2]))[::10]
meta = yaml.safe_load(map_yaml.read_text())
png = np.array(Image.open(map_yaml.parent / meta["image"]).convert("L"), float)
occ = (255 - png) / 255
pgm = np.full(png.shape, 205, np.uint8); pgm[occ > meta["occupied_thresh"]] = 0; pgm[occ < meta["free_thresh"]] = 254
w, h, K, D, cam_frame, model = z["camera"]
# the simulation renders the same lens into a smaller, wider frame: scaled alike both ways, cut top and bottom
# (checked by laying the 3D lidar's points over the photos: the pillars' edges fall on the jumps in range)
sx = z["shots"].shape[2] / w
K = [K[0] * sx, 0.0, K[2] * sx, 0.0, K[4] * sx, z["shots"].shape[1] / 2 + (K[5] - h / 2) * sx, 0.0, 0.0, 1.0]
zed_R, zed_t = Rt("front_zed_link")
for name, lidar in (("nova3d", "front_3d_lidar"), ("nova2d", "front_sick_link")):
    d = out / name; run = d / "runs" / "drive1"
    (d / "map").mkdir(parents=True, exist_ok=True); (run / "photos").mkdir(parents=True, exist_ok=True)
    Image.fromarray(pgm).save(d / "map" / "map.pgm")
    (d / "map" / "map.yaml").write_text(yaml.safe_dump({"image": "map.pgm", "mode": "trinary", "resolution": float(meta["resolution"]),
        "origin": [float(v) for v in meta["origin"]], "negate": 0, "occupied_thresh": 0.65, "free_thresh": 0.25}))
    R, t = Rt(lidar)
    (d / "site.yaml").write_text(yaml.safe_dump({"name": name, "robot": {"body": [-0.6, 0.3, -0.3, 0.3], "lidar_height": float(round(frames[("base_link", "front_sick_link")][2], 4))},
        "start": [float(v) for v in poses[0, 1:]],
        "sensors": {"lidar": {"R": R, "t": t},
                    "front": {"width": int(z["shots"].shape[2]), "height": int(z["shots"].shape[1]), "K": [float(k) for k in K], "D": [float(d) for d in D],
                              "mount": [zed_t[0], zed_t[1], zed_t[2], 0.0, 0.0, 0.0]}},
        "from": {"recorder": "the simulated NovaCarter in Isaac (novacarter-agent-sim, BizLink B1), odometry as the pose"}}, sort_keys=False))
    with (run / "poses.csv").open("w", newline="") as f:
        csv.writer(f).writerows([["t", "x", "y", "yaw"], *poses.tolist()])
    if name == "nova3d":
        np.savez_compressed(run / "scans.npz", t=z["sweep_t"], counts=z["sweep_n"], points=z["sweep_points"])
    else:
        a0, da, _ = z["scan_info"]
        np.savez_compressed(run / "scans.npz", t=z["scan_t"], angle_min=float(a0), angle_step=float(da), ranges=z["scan_ranges"])
    with (run / "photos.csv").open("w", newline="") as f:
        wr = csv.writer(f); wr.writerow(["file", "camera", "t"])
        for i, (t_, img) in enumerate(zip(z["shot_t"], z["shots"])):
            Image.fromarray(img).save(run / "photos" / f"front-{i:05d}.jpg", quality=90); wr.writerow([f"front-{i:05d}.jpg", "front", float(t_)])
    print(name, len(poses), "poses")
