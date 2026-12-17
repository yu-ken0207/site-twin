"""amr-cockpit's records brought to a source folder (docs/INPUT_SPEC.md): the map the robot is on now, its dock,
its cameras and the runs asked for (patrols and captures), everything in the frame of the map as it is now.

A run from before the map was drawn again is moved into that frame by the moves somebody confirmed since. Photos
and depth clouds already in that frame are linked, not copied: a night's captures are gigabytes.
"""
from __future__ import annotations

import json
import sys
import urllib.error
import urllib.request
from pathlib import Path

import numpy as np
import yaml
from amr_cockpit.maps import MapArchive, Move
from PIL import Image

from . import source


def to_now(archive: MapArchive, run: dict) -> Move | None:
    """From the frame a run's poses are in to the map's as it is now. The robot's map is drawn again now and then
    under the same id, the drawing before kept as <id>.v<when>: a run from before that is on that drawing, and the
    moves somebody confirmed since lead from it to now. None when no such move is kept."""
    now = archive.current()
    earlier = sorted((float(p.name.rsplit(".v", 1)[1]), p.name) for p in archive.dir.glob(f"{run['map_id']}.v*"))
    on = next((name for kept, name in earlier if run["started"] < kept), run["map_id"])
    return archive.move_between(on, now)


def cameras(cockpit: str) -> dict:
    """The cameras' calibration and mounting, asked of the cockpit of the robot that took the photos."""
    def get(path):
        with urllib.request.urlopen(cockpit.rstrip("/") + path, timeout=10) as r:
            return json.load(r)
    out = {}
    for cam in get("/api/robot")["capabilities"]["cameras"]:
        try:
            info = get(f"/api/camera_info/{cam['id']}")
        except urllib.error.HTTPError:  # a camera that is off does not say (the Kachaka's back one, on its dock)
            print(f"the robot does not give camera {cam['id']}'s calibration now", file=sys.stderr)
            continue
        out[cam["id"]] = {**{k: info[k] for k in ("width", "height", "K", "D")},
                          **{k: cam[k] for k in ("z", "pitch", "roll")}}
    return out


def chosen_cameras(given: str | None, said=print) -> dict:
    """The cameras for --cameras GIVEN: a cockpit's address to ask, a cameras.json kept earlier or, not given, the
    Kachaka's. Without a camera's calibration no photo can be placed: compare's report would show none."""
    if not given:
        said("cameras: the Kachaka's calibration (another unit's differs a little; --cameras asks this robot's cockpit for its own)")
        return {k: dict(v) for k, v in source.KACHAKA_CAMERAS.items()}
    if Path(given).is_file():
        return json.loads(Path(given).read_text(encoding="utf-8"))
    return cameras(given)


def run(archive: MapArchive, run_dir: Path, out: Path, depth: str = "cloud") -> dict:
    """One run (data/patrol/runs/<id> or data/capture/runs/<id>) into OUT/runs/<id>. DEPTH: "cloud", the point
    cloud the cockpit made of the run's depth frames, or "frames", the frames themselves."""
    meta = json.loads((run_dir / "run.json").read_text(encoding="utf-8"))
    move = to_now(archive, meta)
    if move is None:
        sys.exit(f"{run_dir.name} ran on a map ({meta['map_id']}) no confirmed move leads from to the one now")
    still = (move.x, move.y, move.theta) == (0.0, 0.0, 0.0)

    def now(at: dict) -> tuple[float, float, float]:
        """A pose the run kept (x, y, yaw), in the map's frame as it is now."""
        return (at["x"], at["y"], at["yaw"]) if still else (*move.point(at["x"], at["y"]), move.yaw(at["yaw"]))
    to = out / "runs" / run_dir.name
    to.mkdir(parents=True, exist_ok=True)
    track = json.loads((run_dir / "track.json").read_text(encoding="utf-8"))
    source.write_csv(to / "poses.csv", ["t", "x", "y", "yaw"],
         [(p.get("t", ""), *now(p)) for p in track["points"]])
    got = {"poses": len(track["points"]), "lidar": False, "photos": 0, "depth": False}
    lidar = next((f for f in (run_dir / "scan.npz", run_dir / "scans.npz") if f.exists()), None)
    if lidar is not None and still and meta["map_id"] == archive.current():  # cells do not turn with a map drawn again
        with np.load(lidar) as z:
            np.savez_compressed(to / "scans.npz", hits=z["hits"], free=z["free"])
        got["lidar"] = True
    shots = [f for f in track.get("frames", []) if f.get("photo")]
    if shots:
        source.write_csv(to / "photos.csv", ["file", "camera", "t", "x", "y", "yaw"],
             [(f["photo"], f["camera"], f["t"], *now(f)) for f in shots])
        source.link(run_dir / "photos", to / "photos")
        got["photos"] = len(shots)
    ply = run_dir / "tof_points.ply"
    if depth == "frames" and track.get("tof") and track.get("tof_camera"):
        source.write_csv(to / "depth.csv", ["file", "camera", "t", "x", "y", "yaw"],
             [(f["file"], "tof", f["t"], *now(f)) for f in track["tof"]])
        source.link(run_dir / "tof", to / "depth")
        got["depth"], got["depth_camera"] = True, track["tof_camera"]
    elif ply.exists():
        if still:
            source.link(ply, to / "depth.ply")
        else:
            points = source.read_ply(ply)
            points[:, :2] = move.points(points[:, :2])
            source.write_ply(to / "depth.ply", points)
        got["depth"] = True
    (to / "run.yaml").write_text(yaml.safe_dump({"name": meta.get("name") or run_dir.name, "started": meta.get("started"),
                                                 "ended": meta.get("ended"), "from": str(run_dir)}, allow_unicode=True), encoding="utf-8")
    return got


def write(cockpit_data: Path, run_ids: list[str], out: Path, name: str, cams: dict,
          body: tuple[float, float, float, float], lidar_height: float, depth: str = "cloud") -> dict:
    """CAMS: the cameras as cameras() gives them (or as an earlier site kept them, cameras.json)."""
    archive = MapArchive(cockpit_data)
    map_id = archive.current()
    m = archive.load(map_id) if map_id else None
    if m is None:
        sys.exit(f"no current map kept in {cockpit_data}/maps")
    (out / "map").mkdir(parents=True, exist_ok=True)
    pgm = np.full(m.occupancy.shape, source.UNKNOWN, np.uint8)
    pgm[m.occupancy == 0] = source.FREE
    pgm[m.occupancy == 1] = source.OCCUPIED
    Image.fromarray(pgm).save(out / "map" / "map.pgm")
    (out / "map" / "map.yaml").write_text(yaml.safe_dump(
        {"image": "map.pgm", "mode": "trinary", "resolution": float(m.resolution),
         "origin": [float(m.origin_x), float(m.origin_y), 0.0], "negate": 0, "occupied_thresh": 0.65, "free_thresh": 0.25}), encoding="utf-8")
    dock = next((p for p in archive.places(map_id) or [] if p.id == "home"), None)
    site = {"name": name, "robot": {"body": [float(v) for v in body], "lidar_height": float(lidar_height)},
            "sensors": {cam: {**{k: c[k] for k in ("width", "height", "K", "D")},
                              "mount": [0.0, 0.0, float(c["z"]), 0.0, float(c["pitch"]), float(c["roll"])]}
                        for cam, c in cams.items()} | {"lidar": dict(source.KACHAKA_LIDAR)},
            "from": {"recorder": "amr-cockpit", "map_id": map_id}}
    if dock is not None:
        site["dock"] = [float(dock.x), float(dock.y), float(dock.theta)]
    runs = {}
    for rid in run_ids:
        d = next((d for d in (cockpit_data / kind / "runs" / rid for kind in ("patrol", "capture")) if d.exists()), None)
        if d is None:
            sys.exit(f"no run {rid} among {cockpit_data}'s patrols and captures")
        runs[rid] = run(archive, d, out, depth)
        tof = runs[rid].pop("depth_camera", None)
        if tof:  # the Kachaka's ToF: a pixel is the distance along its ray; its mounting is kept as a matrix
            site["sensors"]["tof"] = {**{k: tof[k] for k in ("width", "height", "K", "D", "R", "t")}, "depth": "range"}
    (out / "site.yaml").write_text(yaml.safe_dump(site, allow_unicode=True, sort_keys=False), encoding="utf-8")
    return {"source": str(out), "map_id": map_id, "runs": runs}
