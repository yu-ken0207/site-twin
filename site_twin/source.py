"""What a site is built from, as docs/INPUT_SPEC.md lays it out: a folder with site.yaml, map/ and runs/<name>/.

Everything in it is in one frame (the map's), in metres, radians and seconds. A converter brings a recorder's own
records to this (from_cockpit.py for amr-cockpit's); the rest of site_twin reads only this.
"""
from __future__ import annotations

import csv
import math
import os
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml
from PIL import Image

from . import cells

FREE, OCCUPIED, UNKNOWN = 254, 0, 205  # a Nav2 map's greys
OWN_M = 0.05  # a 3D lidar's return within this of the robot's own box is taken for the robot
KACHAKA_BODY = (-0.150, 0.237, -0.120, 0.120)  # the Kachaka's collision box (its URDF), as amr-cockpit's adapter has it
KACHAKA_LIDAR_M = 0.10  # how high its lidar looks
# its lidar: 0.156 m ahead of its middle, seeing 241 degrees (its body hides the rest) in beams 0.935 degrees apart,
# from 0.1 to 10 m; amr-cockpit counts a scan of it every half second (recording.SCAN_S)
KACHAKA_LIDAR = {"mount": [0.156, 0.0, KACHAKA_LIDAR_M, 0.0, 0.0, 0.0], "sees": [math.radians(-110.85), math.radians(128.51)],
                 "step": math.radians(0.935), "range": [0.1, 10.0], "every": 0.5}
# its cameras' calibration and mounting, as the office's robot gave them (Nov 2026); another unit's differs a little
KACHAKA_CAMERAS = {
    "front": {"width": 1280, "height": 720, "K": [509.36894408117126, 0.0, 651.0712637699171, 0.0, 504.4181193556055, 383.02808672911146, 0.0, 0.0, 1.0], "D": [-0.27418008467610777, 0.10055318716541471, 0.0008283887127056775, -0.0004869802352620679, -0.019560342034032712], "z": 0.0749, "pitch": 0.03700098014227979, "roll": 0.008377580409572781},
    "back": {"width": 1280, "height": 720, "K": [506.4583341749715, 0.0, 648.1605901218244, 0.0, 501.1783928100739, 356.4924636430213, 0.0, 0.0, 1.0], "D": [-0.28682066529645234, 0.10844849755577857, 0.00040901786104645383, 0.0006751399363320687, -0.02182267770859915], "z": 0.07, "pitch": 0.0, "roll": 0.0},
}


@dataclass
class Map:
    """A Nav2 map: occupancy by cell (0 free, 1 occupied, 2 unknown; row 0 is the top), a cell's side and the lower
    left corner's place."""
    occupancy: np.ndarray
    resolution: float
    origin_x: float
    origin_y: float


def _rows(path: Path) -> list[dict]:
    with path.open(newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def write_csv(path: Path, head: list[str], rows) -> None:
    with path.open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(head)
        w.writerows(rows)


def link(to: Path, at: Path) -> None:
    """AT made a link to TO (a night's photos are gigabytes: linked, not copied)."""
    if at.is_symlink() or at.exists():
        at.unlink()
    os.symlink(to.resolve(), at)


def write_ply(path: Path, points: np.ndarray) -> None:
    head = f"ply\nformat binary_little_endian 1.0\nelement vertex {len(points)}\nproperty float x\nproperty float y\nproperty float z\nend_header\n"
    path.write_bytes(head.encode("ascii") + points.astype("<f4").tobytes())


def read_ply(ply: Path) -> np.ndarray:
    """The points (x, y, z in metres) of a binary PLY of three floats a vertex."""
    raw = ply.read_bytes()
    end = raw.index(b"end_header\n") + len(b"end_header\n")
    head = raw[:end].decode("ascii").split("\n")
    if "format binary_little_endian 1.0" not in head or [h for h in head if h.startswith("property")] != [
            "property float x", "property float y", "property float z"]:
        raise SystemExit(f"{ply} is not a binary PLY of x, y, z floats")
    n = int(next(h for h in head if h.startswith("element vertex")).split()[-1])
    return np.frombuffer(raw, "<f4", n * 3, end).reshape(n, 3).astype(float)


def at(poses: np.ndarray, t: np.ndarray) -> np.ndarray:
    """Where the robot was (x, y, yaw) at each of the times T, between the POSES (t, x, y, yaw) kept: straight
    from one to the next, turning the short way round."""
    t = np.clip(np.asarray(t, float), poses[0, 0], poses[-1, 0])
    k = np.clip(np.searchsorted(poses[:, 0], t, side="right") - 1, 0, max(len(poses) - 2, 0))
    a, b = poses[k], poses[np.minimum(k + 1, len(poses) - 1)]
    span = b[:, 0] - a[:, 0]
    f = np.divide(t - a[:, 0], span, out=np.zeros_like(span), where=span > 0)
    turn = (b[:, 3] - a[:, 3] + np.pi) % (2 * np.pi) - np.pi
    return np.column_stack((a[:, 1] + f * (b[:, 1] - a[:, 1]), a[:, 2] + f * (b[:, 2] - a[:, 2]), a[:, 3] + f * turn))


def mount_R(yaw: float, pitch: float, roll: float) -> np.ndarray:
    """A camera's optical frame (x right, y down, z ahead) to the robot's (x ahead, y left, z up), mounted turned
    YAW left, tilted down by PITCH and rolled by ROLL (as views.pixels has them)."""
    cy, sy, cp, sp, cr, sr = math.cos(yaw), math.sin(yaw), math.cos(pitch), math.sin(pitch), math.cos(roll), math.sin(roll)
    turned = np.array([[cy, sy, 0], [-sy, cy, 0], [0, 0, 1]])  # the robot's frame to one turned with the camera
    tilted = np.array([[cp, 0, -sp], [0, 1, 0], [sp, 0, cp]])  # ahead, left, up: tilted down
    rolled = np.array([[1, 0, 0], [0, cr, sr], [0, -sr, cr]])
    optical = np.array([[0, -1, 0], [0, 0, -1], [1, 0, 0]])  # (ahead, left, up) to (right, down, ahead)
    return (optical @ rolled @ tilted @ turned).T


def space_R(q) -> np.ndarray:
    """A quaternion (x, y, z, w) as the rotation it stands for: a sensor's frame to the map's."""
    x, y, z, w = (float(v) for v in q)
    n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def space_q(R: np.ndarray) -> tuple[float, float, float, float]:
    """A rotation as the quaternion (x, y, z, w) space_R reads."""
    w = math.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = math.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2
    y = math.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2
    z = math.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2
    big = max((w, "w"), (x, "x"), (y, "y"), (z, "z"))[1]  # the others' signs from the largest, never near zero
    if big == "w":
        x, y, z = math.copysign(x, R[2, 1] - R[1, 2]), math.copysign(y, R[0, 2] - R[2, 0]), math.copysign(z, R[1, 0] - R[0, 1])
    elif big == "x":
        w, y, z = math.copysign(w, R[2, 1] - R[1, 2]), math.copysign(y, R[0, 1] + R[1, 0]), math.copysign(z, R[0, 2] + R[2, 0])
    elif big == "y":
        w, x, z = math.copysign(w, R[0, 2] - R[2, 0]), math.copysign(x, R[0, 1] + R[1, 0]), math.copysign(z, R[1, 2] + R[2, 1])
    else:
        w, x, y = math.copysign(w, R[1, 0] - R[0, 1]), math.copysign(x, R[0, 2] + R[2, 0]), math.copysign(y, R[1, 2] + R[2, 1])
    return x, y, z, w


def held(row: dict) -> tuple[np.ndarray, np.ndarray] | None:
    """A photo's or depth frame's own place in space, where its row gives one (x, y, z and a quaternion: the
    camera's optical frame, x right, y down, z ahead, to the map's): R and t. A sensor held in the hand has no
    robot under it to be mounted on."""
    if row.get("qw") in (None, ""):
        return None
    return space_R([row[k] for k in ("qx", "qy", "qz", "qw")]), np.array([float(row[k]) for k in ("x", "y", "z")])


DEPTH_RANGE_M = (0.05, 3.0)  # a depth frame's pixels nearer or farther than this say nothing (a sensor may say its own)
CLOUD_Z_M = (0.02, 2.5)  # points of the floor itself and of the ceiling are left out
CLOUD_CELL_M = 0.02  # a point is kept for every cube this large
CLOUD_FRAMES = 3000  # of a run with more depth frames, this many evenly spread


class Run:
    """One outing's records (runs/<name>/). SITE: the source's site.yaml (how the sensors are mounted)."""

    def __init__(self, path: Path, site: dict | None = None):
        if not path.is_dir():
            raise FileNotFoundError(f"no run {path.name} in {path.parent}")
        self.dir, self.name, self.site = path, path.name, site or {}

    def _sensor(self, name: str) -> dict:
        return (self.site.get("sensors") or {}).get(name) or {}

    def poses(self) -> np.ndarray:
        """poses.csv: t, x, y, yaw a row (t is 0 where the recorder kept none)."""
        rows = _rows(self.dir / "poses.csv")
        if rows and "qw" in rows[0]:
            raise ValueError(f"{self.dir / 'poses.csv'}: a pose in space belongs in the rows of photos.csv and depth.csv "
                             "(docs/INPUT_SPEC.md 4.7); poses.csv is where a robot on the floor was")
        return np.array([(float(p["t"] or 0), float(p["x"]), float(p["y"]), float(p["yaw"])) for p in rows], float).reshape(-1, 4)

    def lidar(self) -> dict[str, np.ndarray]:
        """The lidar as cells (hits, free: i, j, how often) and where the robot was (track: x, y, yaw). Scans kept
        as they came (ranges) are counted into cells here."""
        scans = self.dir / "scans.npz"
        if not scans.exists():
            if (self.dir / "depth.csv").exists():
                rows = cells.band(self._depth_seen(), self._lidar_height())  # a depth camera's frames, cut like a 3D lidar
            elif (self.dir / "depth.ply").exists():
                rows = cells.levelled(read_ply(self.dir / "depth.ply"), self._lidar_height())
            else:
                raise FileNotFoundError(f"{self.name} kept neither a lidar's scans (scans.npz), depth frames (depth.csv) nor a point cloud (depth.ply)")
            if (self.dir / "poses.csv").exists():
                rows["track"] = self.poses()[:, 1:]
            return rows
        poses = self.poses()
        near, far = self._sensor("lidar").get("range") or (0.0, None)  # returns nearer or farther say nothing
        far = far or cells.FREE_M  # no farthest given: a return counts from as near as a ray is traced free. A pose
        # is some hundredths of a radian out, which is centimetres at 5 m and half a metre at 50: the garage's lidar
        # reaches 90 m, and its far returns left cells strewn beside every wall (2026-11-25)
        with np.load(scans) as z:
            if "hits" in z.files:
                rows = {k: z[k] for k in ("hits", "free")}
            elif "ranges" in z.files:
                r = np.asarray(z["ranges"], float)
                r = np.where((r >= near) & ((r <= far) if far else True), r, 0.0)
                rows = cells.planar(float(z["angle_min"]), float(z["angle_step"]), r, at(poses, z["t"]), self._lidar_mount())
            elif "points" in z.files:
                rows = cells.band(self._swept(z, poses, near), self._lidar_height(), far)
            else:
                raise ValueError(f"{scans}: neither cells (hits, free), a planar lidar's scans (ranges) nor a 3D lidar's (points, counts)")
        rows["track"] = poses[:, 1:]
        return rows

    def _swept(self, z, poses: np.ndarray, near: float):
        """A 3D lidar's sweeps, each its points and the lidar itself in the map's frame: those taken turning slowly
        enough, without the returns nearer than NEAR or from within the robot's own box (which are the robot)."""
        still = self._still(poses, z["t"])
        R, t = (np.asarray(v, float) for v in self._lidar_mount())
        x0, x1, y0, y1 = (self.site.get("robot") or {}).get("body") or (0.0, 0.0, 0.0, 0.0)
        for p, pose, ok in zip(self._sweeps(z), at(poses, z["t"]), still):
            if ok:
                p = np.asarray(p, float)
                on = p[:, :2] @ R[:2, :2].T + t[:2]
                p = p[(np.linalg.norm(p, axis=1) >= near) & ~((on[:, 0] >= x0 - OWN_M) & (on[:, 0] <= x1 + OWN_M)
                                                              & (on[:, 1] >= y0 - OWN_M) & (on[:, 1] <= y1 + OWN_M))]
                yield cells.on_the_map(p, pose, R, t)

    def low(self) -> dict[str, np.ndarray] | None:
        """What the run's 3D lidar met standing lower than the slice at its height (cells.low: hits, free, tops), and
        where the robot was (track). None for a run with no points in space from a lidar, or a lidar so low that
        nothing in a robot's way stands under its slice."""
        scans = self.dir / "scans.npz"
        if not scans.exists():
            return None
        with np.load(scans) as z:
            if "points" not in z.files or self._lidar_height() - cells.SLICE_M <= cells.LOW_M:
                return None
            poses = self.poses()
            near, far = self._sensor("lidar").get("range") or (0.0, None)
            rows = cells.low(self._swept(z, poses, near), cells.LOW_M, self._lidar_height() - cells.SLICE_M, far or cells.FREE_M)
        rows["track"] = poses[:, 1:]
        return rows

    def _lidar_height(self) -> float:
        high = (self.site.get("robot") or {}).get("lidar_height")
        if high is None:
            raise SystemExit("points in space are cut at the height of the lidar of the robot to be simulated: "
                             "site.yaml has no robot.lidar_height")
        return float(high)

    def _lidar_mount(self):
        """The lidar's frame to the robot's: R and t as site.yaml gives them, or from mount (x, y, z, yaw)."""
        lidar = self._sensor("lidar")
        if "R" in lidar:
            return lidar["R"], lidar["t"]
        m = lidar.get("mount") or [0.0] * 6
        if m[4] or m[5]:
            raise SystemExit("a lidar mounted tilted: give its R and t in site.yaml, not pitch and roll")
        return cells.turn_z(m[3]), m[:3]

    @staticmethod
    def _sweeps(z):
        counts, points = z["counts"], z["points"]  # read once: an .npz unpacks an array each time it is asked for
        ends = np.cumsum(counts)
        return (points[a:b] for a, b in zip(ends - counts, ends))

    @staticmethod
    def _still(poses: np.ndarray, t: np.ndarray) -> np.ndarray:
        """Which sweeps were taken turning no faster than cells.TURN_MAX."""
        a, b = at(poses, t - 0.25), at(poses, t + 0.25)
        return np.abs((b[:, 2] - a[:, 2] + np.pi) % (2 * np.pi) - np.pi) / 0.5 <= cells.TURN_MAX

    def _lidar_3d(self) -> bool:
        scans = self.dir / "scans.npz"
        if not scans.exists():
            return False
        with np.load(scans) as z:
            return "points" in z.files

    def photos(self) -> list[dict]:
        """Each photo with its camera and where that was and looked (x, y, yaw): as photos.csv says, or worked out
        from where the robot was then and how the camera is mounted."""
        listed = self.dir / "photos.csv"
        if not listed.exists():
            return []
        rows = _rows(listed)
        if rows and held(rows[0]):
            for p in rows:  # where the camera was and how it looked, as views.pixels takes them
                R, _ = held(p)
                ahead, right = R[:, 2], R[:, 0]
                p["yaw"] = math.atan2(ahead[1], ahead[0])
                p["pitch"] = math.atan2(-ahead[2], math.hypot(ahead[0], ahead[1]))
                left = np.array([-math.sin(p["yaw"]), math.cos(p["yaw"]), 0.0])  # level, to the camera's left
                p["roll"] = math.atan2(float(-right @ np.cross(ahead, left)), float(-right @ left))
        elif rows and rows[0].get("x") in (None, ""):
            was = at(self.poses(), np.array([float(p["t"]) for p in rows]))
            for p, (x, y, yaw) in zip(rows, was):
                m = self._sensor(p["camera"]).get("mount") or [0.0] * 6
                c, s = math.cos(yaw), math.sin(yaw)
                p["x"], p["y"], p["yaw"] = x + c * m[0] - s * m[1], y + s * m[0] + c * m[1], math.remainder(yaw + m[3], math.tau)
        return [{"photo": p["file"], "camera": p["camera"], "t": float(p["t"] or 0), "x": float(p["x"]), "y": float(p["y"]),
                 "yaw": float(p["yaw"]), "run": self.name, "path": self.dir / "photos" / p["file"],
                 **({k: float(p[k]) for k in ("z", "pitch", "roll")} if "pitch" in p else {})} for p in rows]

    def has_depth(self) -> bool:
        return (self.dir / "depth.ply").exists() or (self.dir / "depth.csv").exists() or self._lidar_3d()

    def depth_points(self) -> np.ndarray:
        """The run's depth as points in the map's frame (x, y, z): its point cloud (depth.ply), its depth frames
        (depth/ and depth.csv; 16 bit PNGs in millimetres) put together, or its 3D lidar's sweeps: a point for
        every cube of CLOUD_CELL_M."""
        if (self.dir / "depth.ply").exists():
            return read_ply(self.dir / "depth.ply")
        if not (self.dir / "depth.csv").exists():  # a 3D lidar's points say how high things stand as well
            with np.load(self.dir / "scans.npz") as z:
                poses = self.poses()
                still = self._still(poses, z["t"])
                return cells.cloud((p for p, ok in zip(self._sweeps(z), still) if ok), at(poses, z["t"][still]), self._lidar_mount(),
                                   CLOUD_CELL_M, CLOUD_Z_M)
        keep, pts = set(), []
        for p, _ in self._depth_seen():
            p = p[(p[:, 2] > CLOUD_Z_M[0]) & (p[:, 2] < CLOUD_Z_M[1])]
            for cube, q in zip(map(tuple, np.floor(p / CLOUD_CELL_M).astype(np.int64).tolist()), p):
                if cube not in keep:
                    keep.add(cube)
                    pts.append(q)
        return np.asarray(pts, dtype="<f4").astype(float).reshape(-1, 3)

    def _depth_seen(self):
        """Each depth frame's points and the camera itself in the map's frame (of a run with more than CLOUD_FRAMES,
        that many evenly spread). A frame is placed by its own pose in space, or by where the robot was then (the
        x, y, yaw its row gives, else poses.csv), the camera mounted on it as site.yaml says."""
        import cv2
        frames = _rows(self.dir / "depth.csv")
        if not frames:
            raise SystemExit(f"{self.dir / 'depth.csv'} lists no depth frames")
        if held(frames[0]):
            was = [None] * len(frames)
        elif frames[0].get("x") not in (None, ""):
            was = np.array([(float(f["x"]), float(f["y"]), float(f["yaw"])) for f in frames])
        else:
            was = at(self.poses(), np.array([float(f["t"]) for f in frames]))
        rays = {}
        for f, pose in list(zip(frames, was))[::max(1, math.ceil(len(frames) / CLOUD_FRAMES))]:
            cam = self._sensor(f["camera"])
            if f["camera"] not in rays:
                k = np.array(cam["K"], float).reshape(3, 3)
                u, v = np.meshgrid(np.arange(cam["width"]) + 0.5, np.arange(cam["height"]) + 0.5)
                n = cv2.undistortPoints(np.stack([u, v], -1).reshape(-1, 1, 2).astype(np.float64), k,
                                        np.array(cam.get("D") or [0.0] * 5, float)).reshape(cam["height"], cam["width"], 2)
                ray = np.concatenate([n, np.ones((cam["height"], cam["width"], 1))], -1)
                if cam.get("depth", "z") == "range":  # the distance along the ray, not along the camera's axis
                    ray = ray / np.linalg.norm(ray, axis=2, keepdims=True)
                rays[f["camera"]] = ray.astype(np.float32)
            d = cv2.imread(str(self.dir / "depth" / f["file"]), cv2.IMREAD_UNCHANGED)
            if d is None:
                continue
            d = d.astype(np.float32) / 1000.0
            near, far = cam.get("range") or DEPTH_RANGE_M
            ok = (d > near) & (d < far)
            p = (rays[f["camera"]][ok] * d[ok][:, None]).astype(float)
            if pose is None:
                R, t = held(f)
                yield p @ R.T + t, t
            else:
                m = cam.get("mount") or [0.0] * 6
                yield cells.on_the_map(p, pose, np.array(cam["R"]) if "R" in cam else mount_R(m[3], m[4], m[5]),
                                        np.array(cam["t"]) if "t" in cam else np.array(m[:3], float))

class Source:
    def __init__(self, path: Path):
        self.dir = Path(path)
        try:
            self.site = yaml.safe_load((self.dir / "site.yaml").read_text(encoding="utf-8"))
        except FileNotFoundError:
            raise SystemExit(f"{path} is no source of a site (docs/INPUT_SPEC.md): it has no site.yaml")

    def map(self) -> Map:
        meta = yaml.safe_load((self.dir / "map" / "map.yaml").read_text(encoding="utf-8"))
        pgm = np.array(Image.open(self.dir / "map" / meta["image"]))
        occupancy = np.where(pgm == OCCUPIED, 1, np.where(pgm == FREE, 0, 2)).astype(np.uint8)
        return Map(occupancy, float(meta["resolution"]), float(meta["origin"][0]), float(meta["origin"][1]))

    def run(self, name: str) -> Run:
        return Run(self.dir / "runs" / name, self.site)

    def cameras(self) -> dict[str, dict]:
        """The cameras by name: pixels, K and D as OpenCV has them, and how each is mounted (z, pitch, roll)."""
        mounts = {name: s.get("mount") or [0.0] * 6 for name, s in (self.site.get("sensors") or {}).items()}
        return {name: {**s, "z": mounts[name][2], "pitch": mounts[name][4], "roll": mounts[name][5]}
                for name, s in (self.site.get("sensors") or {}).items() if "K" in s}

    @property
    def body(self) -> tuple[float, float, float, float]:
        return tuple(float(v) for v in self.site["robot"]["body"])
