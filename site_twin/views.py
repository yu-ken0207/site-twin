"""The photos each piece candidate is judged from: the few patrol and capture photos that see it best, people
masked.

A photo sees a candidate when the candidate's middle is in front of the camera, well inside the frame, near enough
to make out and with nothing standing in between on the scene's map; a photo too dark to make anything out (a
night photo by a camera the lamps do not light) is passed over. The best few from different sides are kept, and
the candidate's footprint is drawn on each where the camera's calibration puts it on the floor, so whoever judges
knows which of the things in the photo is meant.
Before a photo is written here every person in it is masked again, with the second person detector (people.py) on the whole
frame and on its tiles (docs/decisions/photos-masked-before-judging.md: nothing unmasked goes to who judges); without that detector nothing is
written at all.
"""
from __future__ import annotations

import io
import json
import math
from pathlib import Path

import numpy as np
import yaml
from PIL import Image, ImageDraw

from . import navmap, people
from .source import Source

HALF_VIEW = math.radians(38)  # of the cameras' about 100 degrees across: the candidate well inside the frame
NEAR_M, FAR_M, BEST_M = 0.8, 5.0, 2.0
PER_CANDIDATE = 3
DARK = 20.0  # the mean brightness (of 255) of a photo's upper three fifths, where things stand: below, too dark
WELL_LIT = 70.0  # ...and from here up, a photo taken by day or under the lights: taken before one by the robot's lamp
BEST_FEW = 30  # a well lit photo is looked for among this many of the best placed
OUTLINE = (255, 40, 200)
APART = math.radians(50)  # kept photos look at the candidate from sides at least this far apart, while there are such


class Floor:
    """The scene's Nav2 map, to tell whether something stands between a camera and a candidate."""

    def __init__(self, site: Path):
        self.pgm = np.array(Image.open(site / "nav" / "map.pgm"))
        meta = yaml.safe_load((site / "nav" / "map.yaml").read_text(encoding="utf-8"))
        self.res, (self.ox, self.oy, _) = float(meta["resolution"]), meta["origin"]

    def cell(self, x: float, y: float) -> tuple[int, int]:
        return self.pgm.shape[0] - 1 - int(math.floor((y - self.oy) / self.res)), int(math.floor((x - self.ox) / self.res))

    def clear(self, a: tuple[float, float], b: tuple[float, float], own: set[tuple[int, int]]) -> bool:
        """Nothing stands on the line from a to b before it reaches the candidate's own cells: the middle of a
        stretch of wall that turns a corner lies behind the stretch, among whatever the lidar saw through it."""
        n = max(1, int(math.hypot(b[0] - a[0], b[1] - a[1]) / (self.res / 2)))
        for i in range(n + 1):
            r, c = self.cell(a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n)
            if not (0 <= r < self.pgm.shape[0] and 0 <= c < self.pgm.shape[1]):
                return False
            if (r, c) in own:
                return True
            if self.pgm[r, c] == navmap.OCCUPIED:
                return False
        return True


def brightness(path: Path) -> float:
    grey = np.asarray(Image.open(path).convert("L"), float)
    return float(grey[:grey.shape[0] * 3 // 5].mean())


def pixels(cam: dict, shot: dict, points: np.ndarray) -> np.ndarray:
    """Where points on the floor (x, y in the scene) fall in a photo; NaN for those not in front of the camera."""
    import cv2
    dx, dy = points[:, 0] - shot["x"], points[:, 1] - shot["y"]
    c, s = math.cos(shot["yaw"]), math.sin(shot["yaw"])
    z, pitch, roll = (shot.get(k, cam.get(k)) for k in ("z", "pitch", "roll"))  # a camera held in the hand: its own
    ahead, left, up = c * dx + s * dy, -s * dx + c * dy, np.full(len(points), -z)
    cp, sp = math.cos(pitch), math.sin(pitch)  # tilted down by pitch, about the axis to its left
    ahead, up = cp * ahead - sp * up, sp * ahead + cp * up
    cr, sr = math.cos(roll), math.sin(roll)
    left, up = cr * left + sr * up, -sr * left + cr * up
    optical = np.column_stack((-left, -up, ahead))
    front = ahead > 0.15
    out = np.full((len(points), 2), np.nan)
    if front.any():
        k = np.array(cam["K"], float).reshape(3, 3)
        uv, _ = cv2.projectPoints(optical[front], np.zeros(3), np.zeros(3), k, np.array(cam["D"], float))
        out[front] = uv.reshape(-1, 2)
    return out


def outlined(jpg: bytes, cam: dict, shot: dict, candidate: dict) -> bytes:
    """The photo with the candidate's footprint drawn on the floor."""
    c, s = math.cos(candidate["yaw"]), math.sin(candidate["yaw"])
    corners = [(a * candidate["length"] / 2, b * candidate["width"] / 2) for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
    edge = []
    for (ax, ay), (bx, by) in zip(corners, corners[1:] + corners[:1]):  # a lens bends lines: drawn in short pieces
        for t in np.linspace(0, 1, 20, endpoint=False):
            u, v = ax + (bx - ax) * t, ay + (by - ay) * t
            edge.append((candidate["x"] + c * u - s * v, candidate["y"] + s * u + c * v))
    uv = pixels(cam, shot, np.array(edge))
    im = Image.open(io.BytesIO(jpg)).convert("RGB")
    sx, sy = im.width / cam["width"], im.height / cam["height"]
    d = ImageDraw.Draw(im)
    for a, b in zip(uv, np.roll(uv, -1, axis=0)):
        if not (np.isnan(a).any() or np.isnan(b).any()):
            d.line((a[0] * sx, a[1] * sy, b[0] * sx, b[1] * sy), fill=OUTLINE, width=3)
    buf = io.BytesIO()
    im.save(buf, "JPEG", quality=90)
    return buf.getvalue()


def choose(candidate: dict, shots: list[dict], floor: Floor, lit=lambda path: 255.0) -> list[dict]:
    """LIT(path): how bright a photo is (brightness), asked only of those that would be kept."""
    own = {floor.cell(x, y) for x, y in candidate["cell_middles"]}
    cx, cy = candidate["x"], candidate["y"]
    seen = []
    for f in shots:
        d = math.hypot(cx - f["x"], cy - f["y"])
        if not NEAR_M <= d <= FAR_M:
            continue
        off = math.remainder(math.atan2(cy - f["y"], cx - f["x"]) - f["yaw"], math.tau)
        if abs(off) > HALF_VIEW or not floor.clear((f["x"], f["y"]), (cx, cy), own):
            continue
        seen.append((abs(d - BEST_M) + abs(off) / HALF_VIEW, d, off, f))
    seen.sort(key=lambda s: s[0])
    kept: list[tuple] = []
    # the well lit of the best placed first, then any not too dark; each time from different sides first
    for among, least, apart in ((seen[:BEST_FEW], WELL_LIT, APART), (seen[:BEST_FEW], WELL_LIT, 0.0), (seen, DARK, APART), (seen, DARK, 0.0)):
        for s in among:
            side = math.atan2(s[3]["y"] - cy, s[3]["x"] - cx)
            if len(kept) < PER_CANDIDATE and s not in kept and all(
                    abs(math.remainder(side - math.atan2(k[3]["y"] - cy, k[3]["x"] - cx), math.tau)) >= apart
                    for k in kept) and lit(s[3]["path"]) >= least:
                kept.append(s)
    return [{"run": f["run"], "photo": f["photo"], "camera": f["camera"], "distance_m": round(d, 2),
             "off_centre_deg": round(math.degrees(off), 1), "shot": f} for _, d, off, f in kept]


def write(src: Source, site: Path, more: list[str] = (), models: Path | None = None) -> dict:
    """MORE: runs of the source whose photos count too, beside those of the runs the scene was built from.
    MODELS: where the people detector's model is kept, if not people.MODEL_DIR. Without the detector no photo is
    written."""
    detector, how = people.load(models), "YOLOX-nano, the whole frame and its tiles"
    manifest = json.loads((site / "site.json").read_text(encoding="utf-8"))
    found = json.loads((site / "candidates.json").read_text(encoding="utf-8"))["candidates"]
    if (site / "surfaces.json").exists():  # a table top is judged too, and the lidar has no candidate where it found no legs
        found = found + json.loads((site / "surfaces.json").read_text(encoding="utf-8"))["surfaces"]
    found = found + json.loads((site / "candidates.json").read_text(encoding="utf-8"))["walls"]  # a stretch of wall is judged too
    runs = [src.run(r) for r in [*manifest["runs"], *(r for r in more if r not in manifest["runs"])]]
    shots = [f for run in runs for f in run.photos()]
    floor = Floor(site)
    cams = src.cameras()
    shots = [f for f in shots if f["camera"] in cams]  # a photo is no use here without its camera's calibration
    is_lit: dict[Path, float] = {}

    def lit(path: Path) -> float:
        if path not in is_lit:
            is_lit[path] = brightness(path)
        return is_lit[path]
    out = site / "views"
    out.mkdir(exist_ok=True)
    for old in out.glob("*.jpg"):
        old.unlink()
    masked: dict[Path, tuple[bytes, int]] = {}
    views, people_masked = {}, 0
    for c in found:
        rows = []
        for i, v in enumerate(choose(c, shots, floor, lit), 1):
            shot = v.pop("shot")
            src = shot["path"]
            if src not in masked:
                jpg = src.read_bytes()
                boxes = detector(jpg)
                masked[src] = (people.mask(jpg, boxes) if boxes else jpg, len(boxes))
                people_masked += len(boxes)
            name = f"{c['id']}-{i}.jpg"
            (out / name).write_bytes(outlined(masked[src][0], cams[shot["camera"]], shot, c))
            rows.append({**v, "file": f"views/{name}", "people_masked": masked[src][1]})
        views[c["id"]] = rows
    (site / "views.json").write_text(json.dumps({"masked_with": how, "runs": [r.name for r in runs], "views": views}, ensure_ascii=False, indent=1),
                                     encoding="utf-8")
    return {"candidates": len(found), "with_photos": sum(1 for v in views.values() if v),
            "photos": sum(len(v) for v in views.values()), "people_masked": people_masked}
