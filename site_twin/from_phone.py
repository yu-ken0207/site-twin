"""A phone's scan (an iPhone or iPad with a lidar) brought to a source folder (docs/INPUT_SPEC.md 4.5): each photo
and depth frame with the camera's own pose in space, no map, no robot.

The apps keep ARKit's frames: the world with y up and its origin where the scan began, the camera looking down its
own -z with y up. Here the world is turned to z up, the floor found and put at z = 0, and the camera's frame is the
optical one (x right, y down, z ahead). Photos are linked, not copied. Depth frames are written again with what
the phone was not sure of left out: the source's layout has no place for a confidence.
"""
from __future__ import annotations

import json
import math
from datetime import datetime
from pathlib import Path

import numpy as np
import yaml

from . import source

UP = np.array([[0, 0, 1.0], [1, 0, 0], [0, 1, 0]])  # ARKit's world (y up) to one with z up
OPTICAL = np.diag([1.0, -1.0, -1.0])  # ARKit's camera (y up, looking down -z) from the optical frame
DEPTH_RANGE_M = (0.1, 5.0)  # an iPhone's lidar
FLOOR_BIN_M, FLOOR_SHARE = 0.02, 0.3
# the phone's own height drifts as it is carried (in an office room of 8 m the floor came out 7 cm higher at one end
# than at the other, 2026-11-24: floor taken for something standing at a lidar 10 cm up), so each frame's floor is
# found by itself near the scan's: among its points within FLOOR_NEAR_M of that, if it has FLOOR_PIXELS of them;
# then evened out over FLOOR_FRAMES frames each way, frames that saw no floor taking their neighbours'
FLOOR_NEAR_M, FLOOR_PIXELS, FLOOR_FRAMES = 0.15, 1500, 4
# ...and each frame is tilted a little by itself (the same room: about a degree either way, 5 cm at 3 m), so a
# frame that saw floor FLOOR_SPREAD_M wide both ways is stood upright on the plane through it, within FLOOR_FLAT_M;
# a plane tilted more than FLOOR_TILT_MAX is no floor
FLOOR_SPREAD_M, FLOOR_FLAT_M, FLOOR_TILT_MAX = 0.3, 0.03, math.radians(4)


def polycam(folder: Path) -> list[dict]:
    """Polycam's raw data (Developer Mode): keyframes/ with images, cameras (fx, fy, cx, cy, width, height and the
    camera's pose t_00..t_23), depth and confidence, a file of each by the same name: the phone's own clock in
    microseconds, counted from when it was switched on. The images and cameras the app corrected after the scan
    are taken where it kept them; the hour of the day is in the cameras as the phone wrote them (exif)."""
    keys = folder / "keyframes"
    images, cams = ((keys / a if (keys / a).is_dir() else keys / b) for a, b in (("corrected_images", "images"), ("corrected_cameras", "cameras")))
    frames, began = [], None
    for path in sorted(cams.glob("*.json"), key=lambda p: int(p.stem)):
        c = json.loads(path.read_text(encoding="utf-8"))
        pose = np.array([[c[f"t_{i}{j}"] for j in range(4)] for i in range(3)], float)
        if began is None:  # the first frame's time of day, less its time on the phone's clock
            began = _taken(json.loads((keys / "cameras" / path.name).read_text(encoding="utf-8")).get("exif") or {}) - int(path.stem) / 1e6
        frames.append({"name": path.stem, "t": round(began + int(path.stem) / 1e6, 3), "pose": pose,
                       "K": [c["fx"], 0, c["cx"], 0, c["fy"], c["cy"], 0, 0, 1], "size": (int(c["width"]), int(c["height"])),
                       "photo": images / f"{path.stem}.jpg", "depth": keys / "depth" / f"{path.stem}.png",
                       "confidence": keys / "confidence" / f"{path.stem}.png"})
    return frames


def _taken(exif: dict) -> float:
    """When a photo was taken (seconds since 1970) as its exif says, 0 when it does not."""
    if "DateTimeOriginal" not in exif:
        return 0.0
    at = datetime.strptime(exif["DateTimeOriginal"] + exif.get("OffsetTimeOriginal", "+00:00").replace(":", ""), "%Y:%m:%d %H:%M:%S%z")
    return at.timestamp() + float("0." + exif.get("SubsecTimeOriginal", "0"))


def scanner_app(folder: Path) -> list[dict]:
    """3D Scanner App's All Data: frame_N.jpg with frame_N.json (cameraPoseARFrame, the pose's 16 numbers row by
    row; intrinsics, K's 9), depth_N.png and conf_N.png."""
    frames = []
    for path in sorted(folder.glob("frame_*.json")):
        c, n = json.loads(path.read_text(encoding="utf-8")), path.stem.split("_", 1)[1]
        frames.append({"name": n, "t": float(c.get("time", len(frames))), "pose": np.array(c["cameraPoseARFrame"], float).reshape(4, 4)[:3],
                       "K": [float(v) for v in c["intrinsics"]], "size": None, "photo": folder / f"frame_{n}.jpg",
                       "depth": folder / f"depth_{n}.png", "confidence": folder / f"conf_{n}.png"})
    return frames


APPS = {"polycam": polycam, "3dscanner": scanner_app}


def sure(depth: np.ndarray, confidence: Path) -> np.ndarray:
    """The depth with what the phone was not sure of set to nothing: ARKit's confidence is low, medium or high (0,
    1, 2; some apps stretch that to 0..255), and only high is kept."""
    import cv2
    c = cv2.imread(str(confidence), cv2.IMREAD_UNCHANGED) if confidence.exists() else None
    if c is None:
        return depth
    if c.shape != depth.shape:
        c = cv2.resize(c, depth.shape[::-1], interpolation=cv2.INTER_NEAREST)
    return np.where(c >= (2 if c.max() <= 2 else 200), depth, 0).astype(np.uint16)


def write(app: str, folder: Path, out: Path, name: str, run: str, body: tuple[float, float, float, float],
          lidar_height: float) -> dict:
    """BODY, LIDAR_HEIGHT: of the robot to be simulated in the scene (its box in its own frame, how high its lidar
    looks). One scan is one source: the next begins somewhere else, in a frame of its own."""
    import cv2
    from PIL import Image
    if (Path(out) / "site.yaml").exists():
        raise SystemExit(f"{out} is a source already: a phone's scan is a source of its own (each begins in its own "
                         "frame), put into a site's frame with place")
    frames = [f for f in APPS[app](Path(folder)) if f["depth"].exists()]
    if not frames:
        raise SystemExit(f"{folder} holds no {app} frames with depth")
    for f in frames:  # the pose in a world with z up, the camera's frame the optical one
        f["R"], f["at"] = UP @ f["pose"][:, :3] @ OPTICAL, UP @ f["pose"][:, 3]
        if f["size"] is None and f["photo"].exists():
            f["size"] = Image.open(f["photo"]).size
    first = cv2.imread(str(frames[0]["depth"]), cv2.IMREAD_UNCHANGED)
    dh, dw = first.shape[:2]
    pw, ph = next(f["size"] for f in frames if f["size"])
    k = np.median([f["K"] for f in frames], axis=0)  # the phone refocuses: K moves a little from frame to frame
    kd = k * np.array([dw / pw, 1, dw / pw, 1, dh / ph, dh / ph, 1, 1, 1])
    u, v = np.meshgrid(np.arange(dw) + 0.5, np.arange(dh) + 0.5)
    rays = np.stack([(u - kd[2]) / kd[0], (v - kd[5]) / kd[4], np.ones_like(u)], -1)
    run_dir = Path(out) / "runs" / run
    (run_dir / "depth").mkdir(parents=True, exist_ok=True)
    (run_dir / "photos").mkdir(exist_ok=True)
    seen = []
    for f in frames:
        d = sure(cv2.imread(str(f["depth"]), cv2.IMREAD_UNCHANGED), f["confidence"])
        cv2.imwrite(str(run_dir / "depth" / f"{f['name']}.png"), d)
        m = d.astype(float) / 1000.0
        ok = (m > DEPTH_RANGE_M[0]) & (m < DEPTH_RANGE_M[1])
        seen.append(((rays[ok] * m[ok][:, None]) @ f["R"].T + f["at"]).astype(np.float32))
    floors = floor_by_frame([p[:, 2] for p in seen], floor_height(np.concatenate([p[:, 2] for p in seen])))
    rows, shots, upright = [], [], 0
    for f, points, floor in zip(frames, seen, floors):
        (x, y, z), stood = f["at"] - [0, 0, floor], stood_upright(points.astype(float), f["at"], floor)
        if stood is not None:
            f["R"], z, upright = stood[0] @ f["R"], stood[1], upright + 1
        pose = [f["t"], round(x, 4), round(y, 4), round(z, 4), *(round(float(q), 6) for q in source.space_q(f["R"]))]
        rows.append([f"{f['name']}.png", "phone_depth", *pose])
        if f["photo"].exists():
            source.link(f["photo"], run_dir / "photos" / f"{f['name']}.jpg")
            shots.append([f"{f['name']}.jpg", "phone", *pose])
    head = ["file", "camera", "t", "x", "y", "z", "qx", "qy", "qz", "qw"]
    source.write_csv(run_dir / "depth.csv", head, rows)
    source.write_csv(run_dir / "photos.csv", head, shots)
    ahead = frames[0]["R"][:, 2]
    (Path(out) / "site.yaml").write_text(yaml.safe_dump({
        "name": name, "from": {"app": app, "held": True},
        "start": [round(float(frames[0]["at"][0]), 3), round(float(frames[0]["at"][1]), 3), round(math.atan2(ahead[1], ahead[0]), 3)],
        "robot": {"body": [float(v) for v in body], "lidar_height": float(lidar_height)},
        "sensors": {"phone": {"width": int(pw), "height": int(ph), "K": [float(v) for v in k], "D": [0.0] * 5},
                    "phone_depth": {"width": int(dw), "height": int(dh), "K": [float(v) for v in kd], "D": [0.0] * 5,
                                    "depth": "z", "range": list(DEPTH_RANGE_M)}}}, sort_keys=False, allow_unicode=True), encoding="utf-8")
    return {"source": str(out), "run": run, "app": app, "frames": len(frames), "photos": len(shots),
            "floor_below_where_the_scan_began_m": round(-float(floors[0]), 3),
            "floor_drifted_m": round(float(floors.max() - floors.min()), 3), "frames_stood_upright_on_their_floor": upright}


def floor_height(z: np.ndarray) -> float:
    """How high the floor is in the app's own frame: the lowest level that many of the points lie on (the ceiling
    and the table tops are levels too, higher up)."""
    count, edges = np.histogram(z, bins=np.arange(z.min(), z.max() + FLOOR_BIN_M, FLOOR_BIN_M))
    low = int(np.argmax(count >= FLOOR_SHARE * count.max()))
    peak = low + int(np.argmax(count[low:low + 5]))  # the level's middle, not its lower edge
    return float(edges[peak] + FLOOR_BIN_M / 2)


def floor_by_frame(heights: list[np.ndarray], floor: float) -> np.ndarray:
    """The floor's height in the app's frame at each frame: the middle of that frame's points near the scan's
    FLOOR, evened out over the frames round it; a frame that saw no floor takes what its neighbours found."""
    own = np.full(len(heights), np.nan)
    for i, z in enumerate(heights):
        near = z[np.abs(z - floor) <= FLOOR_NEAR_M]
        if len(near) >= FLOOR_PIXELS:
            own[i] = np.median(near)
    seen = np.flatnonzero(~np.isnan(own))
    if not len(seen):
        return np.full(len(heights), floor)
    own = np.interp(np.arange(len(own)), seen, own[seen])
    return np.array([np.median(own[max(0, i - FLOOR_FRAMES):i + FLOOR_FRAMES + 1]) for i in range(len(own))])


def stood_upright(points: np.ndarray, at: np.ndarray, floor: float) -> tuple[np.ndarray, float] | None:
    """A frame stood upright on the floor it saw: the turn that levels the plane through its points near FLOOR
    (about the camera, AT), and how high the camera then is above it. None when it saw too little floor to say."""
    import cv2
    near = points[np.abs(points[:, 2] - floor) <= FLOOR_NEAR_M]
    if len(near) < FLOOR_PIXELS:
        return None
    A = np.column_stack((near[:, :2] - at[:2], np.ones(len(near))))
    if np.sqrt(np.linalg.eigvalsh(np.cov(A[:, :2].T))[0]) < FLOOR_SPREAD_M:
        return None
    for within in (FLOOR_FLAT_M, FLOOR_FLAT_M / 2, None):  # the plane through them, then through those that lie on it
        (a, b, c), *_ = np.linalg.lstsq(A, near[:, 2], rcond=None)  # (the foot of a wall is near the floor too)
        if within is None:
            break
        flat = np.abs(near[:, 2] - A @ (a, b, c)) <= within
        if flat.sum() < FLOOR_PIXELS:
            return None
        A, near = A[flat], near[flat]
    if math.atan(math.hypot(a, b)) > FLOOR_TILT_MAX:
        return None
    up = np.array([-a, -b, 1.0]) / math.sqrt(a * a + b * b + 1)  # the plane's own up
    axis = np.cross(up, [0, 0, 1.0])
    lean = np.linalg.norm(axis)
    turn = cv2.Rodrigues(axis / lean * math.asin(lean))[0] if lean > 1e-9 else np.eye(3)
    return turn, float((at[2] - c) * up[2])
