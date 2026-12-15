"""A ROS 2 recording (rosbag2) of a robot going about a place, made a source (docs/INPUT_SPEC.md): any robot whose
bag has where it was on a map, a lidar, and, for the full grade, a camera.

  python -m site_twin from-rosbag BAG SOURCE --map MAP.yaml --body X0,X1,Y0,Y1 [--name NAME] [--run RUN]
         [--scan TOPIC | --points TOPIC] [--image TOPIC --camera-info TOPIC] [--depth TOPIC --depth-info TOPIC]
         [--fixed map] [--base base_link]

Read without ROS installed (the `rosbags` package: pip install 'site-twin[rosbag]').

What the bag has to hold:
  /tf, /tf_static       the robot's base on the map (FIXED to BASE), and how the lidar and the camera are mounted
  a lidar               sensor_msgs/LaserScan, or sensor_msgs/PointCloud2 (--points)
  a camera (optional)   sensor_msgs/Image or CompressedImage, with its sensor_msgs/CameraInfo
  depth (optional)      sensor_msgs/Image, 16UC1 (millimetres) or 32FC1 (metres), with its CameraInfo: named by
                        --depth and --depth-info, since a bag's images are not told apart by their type
MAP.yaml is the Nav2 map the robot was localised on.

THE ROBOT HAS TO HAVE BEEN LOCALISING while it was recorded (AMCL, a SLAM in localisation mode, ...): the bag must
say where its base is on the map. With wheel odometry alone the pose drifts and walls come out bent and doubled;
then the frame `map` is missing from /tf, and this refuses rather than build on it (--fixed odom overrides, for a
simulator whose odometry is exact). `site-twin compare` takes such bags as their odometry has it, and judges by
them only where they show they did not drift (compare.py).

Topics are found by their message type; where a bag has several of a type, name the one meant.
"""
from __future__ import annotations

import csv
import io
import math
import sys
from pathlib import Path

import numpy as np
import yaml
from PIL import Image

PHOTO_EVERY_S = 0.5  # a photo is kept this long after the last one kept
DEPTH_EVERY_S = 0.5  # and a depth frame
POSE_EVERY_S = 0.1


def _mat(p, q) -> np.ndarray:
    """A translation and a quaternion (x, y, z, w) as a 4x4 matrix."""
    x, y, z, w = q / np.linalg.norm(q)
    m = np.eye(4)
    m[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    m[:3, 3] = p
    return m


class Frames:
    """The bag's transforms: each (parent, child) as it was over time (or once, the static ones), and the way from
    one frame to another at a time."""

    def __init__(self):
        self.edges: dict[tuple[str, str], list[tuple[float, np.ndarray, np.ndarray]]] = {}

    def add(self, msg, t_of) -> None:
        for tf in msg.transforms:
            parent, child = tf.header.frame_id.lstrip("/"), tf.child_frame_id.lstrip("/")
            t, q = tf.transform.translation, tf.transform.rotation
            self.edges.setdefault((parent, child), []).append((t_of(tf.header), np.array([t.x, t.y, t.z]), np.array([q.x, q.y, q.z, q.w])))

    def sorted(self) -> None:
        for rows in self.edges.values():
            rows.sort(key=lambda r: r[0])
        self.times = {k: np.array([r[0] for r in rows]) for k, rows in self.edges.items()}

    def path(self, a: str, b: str) -> list[tuple[tuple[str, str], bool]] | None:
        """The edges from frame A to frame B, each with whether it is gone along backwards."""
        seen, queue = {a: []}, [a]
        while queue:
            at = queue.pop(0)
            if at == b:
                return seen[at]
            for parent, child in self.edges:
                for near, far, back in ((parent, child, False), (child, parent, True)):
                    if near == at and far not in seen:
                        seen[far] = [*seen[at], ((parent, child), back)]
                        queue.append(far)
        return None

    def at(self, path, t: float) -> np.ndarray:
        """B's pose in A at time T: each edge as it was then, between the two times it was said nearest."""
        m = np.eye(4)
        for edge, back in path:
            rows, times = self.edges[edge], self.times[edge]
            k = int(np.searchsorted(times, t))
            if k <= 0 or k >= len(rows):
                _, p, q = rows[min(len(rows) - 1, max(0, k))]
            else:
                (ta, pa, qa), (tb, pb, qb) = rows[k - 1], rows[k]
                share = (t - ta) / (tb - ta) if tb > ta else 0.0
                qb = -qb if qa @ qb < 0 else qb  # the short way round
                p, q = pa + share * (pb - pa), qa + share * (qb - qa)
            here = _mat(p, q)
            m = m @ (np.linalg.inv(here) if back else here)
        return m


def _mount(R: np.ndarray, t: np.ndarray) -> list[float]:
    """A camera's optical frame in the robot's, as a source says it: x, y, z, then how it is turned left, tilted
    down and rolled (source.mount_R's angles)."""
    # R's columns: the optical axes (right, down, ahead) in the robot's frame
    ahead, down = R[:, 2], R[:, 1]
    yaw, pitch = math.atan2(ahead[1], ahead[0]), math.asin(max(-1.0, min(1.0, -ahead[2])))
    from .source import mount_R
    level = mount_R(yaw, pitch, 0.0)
    roll = math.atan2(float(down @ -level[:, 0]), float(down @ level[:, 1]))  # how far "down" is turned towards the camera's left
    return [round(float(v), 6) for v in (*t, yaw, pitch, roll)]


def _the(reader, kinds: tuple[str, ...], named: str | None, what: str, needed: bool = True):
    found = [c for c in reader.connections if c.msgtype in kinds]
    if named:
        found = [c for c in reader.connections if c.topic == named]
        if not found:
            sys.exit(f"the bag has no topic {named}")
        return found[0]
    if len({c.topic for c in found}) > 1:
        sys.exit(f"the bag has several topics that could be {what}: {sorted({c.topic for c in found})}. Name the one meant.")
    if not found and needed:
        sys.exit(f"the bag has no {what} ({' or '.join(kinds)})")
    return found[0] if found else None


def _points(msg) -> np.ndarray:
    """A PointCloud2's points (x, y, z), those that are numbers."""
    at = {f.name: (f.offset, f.datatype) for f in msg.fields}
    if any(at[n][1] != 7 for n in "xyz"):  # 7: FLOAT32
        sys.exit("the point cloud's x, y, z are not 32-bit floats")
    raw = np.frombuffer(bytes(msg.data), np.uint8).reshape(-1, msg.point_step)
    pts = np.column_stack([raw[:, at[n][0]:at[n][0] + 4].copy().view("<f4" if not msg.is_bigendian else ">f4").reshape(-1) for n in "xyz"])
    return pts[np.isfinite(pts).all(axis=1)].astype(np.float32)


def write(bag: Path, out: Path, map_yaml: Path | None, body: tuple[float, ...], name: str, run: str = "run1", scan: str | None = None,
          points: str | None = None, image: str | None = None, camera_info: str | None = None, fixed: str | None = "map",
          base: str = "base_link", depth: str | None = None, depth_info: str | None = None, nearest: float | None = None) -> dict:
    try:
        from rosbags.highlevel import AnyReader
    except ImportError:
        sys.exit("reading a rosbag needs the rosbags package: pip install 'site-twin[rosbag]'")
    stamp = lambda h: h.stamp.sec + h.stamp.nanosec * 1e-9
    with AnyReader([bag]) as reader:
        frames = Frames()
        for c, _, raw in reader.messages([c for c in reader.connections if c.msgtype == "tf2_msgs/msg/TFMessage"]):
            frames.add(reader.deserialize(raw, c.msgtype), stamp)
        frames.sorted()
        if fixed is None:  # the map if the bag has it, odometry if not
            fixed = "map" if frames.path("map", base) is not None else "odom"
        way = frames.path(fixed, base)
        if way is None:
            known = sorted({f for e in frames.edges for f in e})
            sys.exit(f"the bag does not say where {base} is in {fixed} (frames in /tf: {', '.join(known) or 'none'}). The robot has to "
                     "have been localising on a map while it was recorded; see this file's top.")
        lidar = _the(reader, ("sensor_msgs/msg/PointCloud2",), points, "the 3D lidar") if points else \
            _the(reader, ("sensor_msgs/msg/LaserScan",), scan, "the lidar")
        if bool(depth) != bool(depth_info):
            sys.exit("depth is named by both its topics: --depth and --depth-info")
        colour = [c for c in reader.connections if c.msgtype in ("sensor_msgs/msg/Image", "sensor_msgs/msg/CompressedImage") and c.topic != depth]
        if not image and len({c.topic for c in colour}) == 1:
            image = colour[0].topic
        infos = [c for c in reader.connections if c.msgtype == "sensor_msgs/msg/CameraInfo" and c.topic != depth_info]
        if not camera_info and len({c.topic for c in infos}) == 1:
            camera_info = infos[0].topic
        cam = _the(reader, ("sensor_msgs/msg/Image", "sensor_msgs/msg/CompressedImage"), image, "the camera", needed=False) if image or not depth else None
        info = _the(reader, ("sensor_msgs/msg/CameraInfo",), camera_info, "the camera's calibration", needed=cam is not None)
        dest = out / "runs" / run
        (dest / "photos").mkdir(parents=True, exist_ok=True)

        t_scan, rows, first, lidar_frame, counts = [], [], None, None, []
        for c, _, raw in reader.messages([lidar]):
            m = reader.deserialize(raw, c.msgtype)
            lidar_frame = m.header.frame_id.lstrip("/")
            t_scan.append(stamp(m.header))
            if points:
                rows.append(_points(m))
                counts.append(len(rows[-1]))
            else:
                first = first or (float(m.angle_min), float(m.angle_increment), float(m.range_min), float(m.range_max))
                r = np.array(m.ranges, np.float32)
                r[~np.isfinite(r) | (r < first[2]) | (r > first[3])] = 0.0  # nothing met: no return (INPUT_SPEC 4.4)
                rows.append(r)
        if not rows:
            sys.exit(f"the bag has no message on {lidar.topic}")
        if points:
            np.savez_compressed(dest / "scans.npz", t=np.array(t_scan), counts=np.array(counts), points=np.vstack(rows))
        else:
            np.savez_compressed(dest / "scans.npz", t=np.array(t_scan), angle_min=first[0], angle_step=first[1], ranges=np.vstack(rows))

        t0, t1 = min(t_scan), max(t_scan)
        poses = []
        for t in np.arange(t0, t1 + POSE_EVERY_S, POSE_EVERY_S):
            m = frames.at(way, float(t))
            poses.append((float(t), m[0, 3], m[1, 3], math.atan2(m[1, 0], m[0, 0])))
        with (dest / "poses.csv").open("w", newline="", encoding="utf-8") as f:
            csv.writer(f).writerows([["t", "x", "y", "yaw"], *poses])

        on_robot = lambda frame: frames.at(frames.path(base, frame) or sys.exit(f"/tf does not say how {frame} is mounted on {base}"), t0)
        mounted = on_robot(lidar_frame)
        sensors = {"lidar": {"R": mounted[:3, :3].round(6).tolist(), "t": [float(v) for v in mounted[:3, 3]],
                             **({"range": [nearest, None]} if points and nearest else {} if points else {"range": [first[2], first[3]]})}}
        shots = 0
        if cam is not None:
            c, _, raw = next(reader.messages([info]))
            ci = reader.deserialize(raw, c.msgtype)
            last, listed = -math.inf, []
            cam_frame = None
            for c, _, raw in reader.messages([cam]):
                m = reader.deserialize(raw, c.msgtype)
                t = stamp(m.header)
                if t - last < PHOTO_EVERY_S:
                    continue
                last, cam_frame = t, m.header.frame_id.lstrip("/")
                if c.msgtype.endswith("CompressedImage"):
                    jpg = bytes(m.data)
                    if not m.format.lower().startswith(("jpeg", "jpg")) and "jpeg" not in m.format.lower():
                        jpg = _jpeg(Image.open(io.BytesIO(jpg)).convert("RGB"))
                else:
                    if m.encoding not in ("rgb8", "bgr8", "rgba8", "bgra8", "mono8"):
                        sys.exit(f"the camera's images are {m.encoding}: rgb8, bgr8, rgba8, bgra8 or mono8 are read")
                    n = {"mono8": 1, "rgb8": 3, "bgr8": 3}.get(m.encoding, 4)
                    a = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.step)[:, :m.width * n].reshape(m.height, m.width, n)
                    a = a[..., :3][..., ::-1] if m.encoding.startswith("bgr") else a[..., :3] if n > 1 else a[..., 0]
                    jpg = _jpeg(Image.fromarray(np.ascontiguousarray(a)).convert("RGB"))
                fname = f"front-{len(listed):05d}.jpg"
                (dest / "photos" / fname).write_bytes(jpg)
                listed.append((fname, "front", t))
            with (dest / "photos.csv").open("w", newline="", encoding="utf-8") as f:
                csv.writer(f).writerows([["file", "camera", "t"], *listed])
            shots = len(listed)
            if shots:
                at_cam = on_robot(cam_frame)
                sensors["front"] = {"width": int(ci.width), "height": int(ci.height), "K": [float(v) for v in ci.k],
                                    "D": [float(v) for v in ci.d], "mount": _mount(at_cam[:3, :3], at_cam[:3, 3])}
        deep = 0
        if depth:
            import cv2
            c, _, raw = next(reader.messages([_the(reader, (), depth_info, "the depth camera's calibration")]))
            di = reader.deserialize(raw, c.msgtype)
            (dest / "depth").mkdir(exist_ok=True)
            last, listed, depth_frame = -math.inf, [], None
            for c, _, raw in reader.messages([_the(reader, (), depth, "the depth camera")]):
                m = reader.deserialize(raw, c.msgtype)
                t = stamp(m.header)
                if t - last < DEPTH_EVERY_S:
                    continue
                last, depth_frame = t, m.header.frame_id.lstrip("/")
                kind = {"16UC1": "<u2", "mono16": "<u2", "32FC1": "<f4"}.get(m.encoding)
                if kind is None:
                    sys.exit(f"the depth images are {m.encoding}: 16UC1 (millimetres) or 32FC1 (metres) are read")
                a = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.step)[:, :m.width * int(kind[2])].copy().view(
                    kind.replace("<", ">") if m.is_bigendian else kind).reshape(m.height, m.width)
                mm = a if kind == "<u2" else np.clip(np.nan_to_num(a, nan=0.0, posinf=0.0, neginf=0.0) * 1000.0, 0, 65535)
                fname = f"depth-{len(listed):05d}.png"
                cv2.imwrite(str(dest / "depth" / fname), mm.astype(np.uint16))
                listed.append((fname, "depth", t))
            with (dest / "depth.csv").open("w", newline="", encoding="utf-8") as f:
                csv.writer(f).writerows([["file", "camera", "t"], *listed])
            deep = len(listed)
            if deep:
                at_depth = on_robot(depth_frame)
                sensors["depth"] = {"width": int(di.width), "height": int(di.height), "K": [float(v) for v in di.k],
                                    "D": [float(v) for v in di.d], "R": at_depth[:3, :3].round(6).tolist(),
                                    "t": [float(v) for v in at_depth[:3, 3]]}

    if map_yaml is not None:
        meta = yaml.safe_load(map_yaml.read_text(encoding="utf-8"))
        drawn = np.array(Image.open(map_yaml.parent / meta["image"]).convert("L"), float)
        occ = drawn / 255 if meta.get("negate") else (255 - drawn) / 255
        pgm = np.full(drawn.shape, 205, np.uint8)
        pgm[occ > meta.get("occupied_thresh", 0.65)] = 0
        pgm[occ < meta.get("free_thresh", 0.25)] = 254
        resolution, origin = float(meta["resolution"]), [float(v) for v in meta["origin"]]
    else:
        pgm, resolution, origin = _map_in(bag)
    if pgm is not None:
        (out / "map").mkdir(parents=True, exist_ok=True)
        Image.fromarray(pgm).save(out / "map" / "map.pgm")
        (out / "map" / "map.yaml").write_text(yaml.safe_dump(
            {"image": "map.pgm", "mode": "trinary", "resolution": resolution, "origin": origin,
             "negate": 0, "occupied_thresh": 0.65, "free_thresh": 0.25}), encoding="utf-8")
    (out / "site.yaml").write_text(yaml.safe_dump(
        {"name": name, "robot": {"body": [float(v) for v in body], "lidar_height": round(float(mounted[2, 3]), 4)},
         "start": [round(float(v), 4) for v in poses[0][1:]], "sensors": sensors,
         "from": {"recorder": f"a ROS 2 recording ({bag.name}); the pose is {base} in {fixed} as /tf had it"}}, sort_keys=False), encoding="utf-8")
    return {"source": str(out), "run": run, "fixed": fixed, "poses": len(poses), "scans": len(t_scan), "photos": shots, "depth_frames": deep,
            "seconds": round(t1 - t0, 1),
            "lidar": lidar.topic, "camera": cam.topic if cam is not None else None}


def _map_in(bag: Path):
    """The last map a bag holds (nav_msgs/OccupancyGrid, as a map server or a SLAM publishes it) as a Nav2 picture,
    its resolution and origin; None for each when it holds none. Only a measure needs no map."""
    from rosbags.highlevel import AnyReader
    with AnyReader([bag]) as reader:
        grids = [c for c in reader.connections if c.msgtype == "nav_msgs/msg/OccupancyGrid"]
        last = None
        for c, _, raw in reader.messages(grids) if grids else ():  # asked for none, the reader gives every message
            last = reader.deserialize(raw, c.msgtype)
    if last is None:
        return None, None, None
    cells = np.array(last.data, np.int16).reshape(last.info.height, last.info.width)
    pgm = np.full(cells.shape, 205, np.uint8)
    pgm[cells >= 65], pgm[(cells >= 0) & (cells < 25)] = 0, 254
    o = last.info.origin
    yaw = math.atan2(2 * (o.orientation.w * o.orientation.z), 1 - 2 * o.orientation.z ** 2)
    return np.flipud(pgm), float(last.info.resolution), [float(o.position.x), float(o.position.y), round(yaw, 6)]


def _jpeg(img: Image.Image) -> bytes:
    out = io.BytesIO()
    img.save(out, "JPEG", quality=90)
    return out.getvalue()
