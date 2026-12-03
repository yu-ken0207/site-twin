import json
from dataclasses import dataclass

import numpy as np

from site_twin import navmap, occupancy, structure


@dataclass
class MapData:
    """A map as site_twin takes one (amr-cockpit's own has these fields: no test needs that project for it)."""
    map_id: str
    png: bytes
    occupancy: np.ndarray
    resolution: float
    origin_x: float
    origin_y: float
    version: str | None


def room() -> MapData:
    """A 2 m room on 5 cm cells: walls round it, and a box drawn in the middle that is no longer there."""
    occ = np.zeros((40, 40), np.uint8)
    occ[0, :] = occ[-1, :] = occ[:, 0] = occ[:, -1] = 1
    occ[18:22, 18:22] = 1
    return MapData(map_id="room", png=b"", occupancy=occ, resolution=0.05, origin_x=0.0, origin_y=0.0, version=None)


def run(name, hits, free):
    def rows(cells):
        return np.array([(i, j, 50) for i, j in cells], np.int32).reshape(-1, 3)
    return name, {"hits": rows(hits), "free": rows(free)}


def cockpit(tmp_path, moved=False):
    """A cockpit's data folder: the map "room" (drawn again at 2000 and moved by (1, 0.5) if MOVED), its dock, a
    patrol and a capture with photos and depth."""
    import pytest
    pytest.importorskip("amr_cockpit")  # the cockpit's converter is an extra: its tests want the cockpit
    from amr_cockpit.adapters.base import Place
    from amr_cockpit.maps import MapArchive, MapData as Theirs
    archive = MapArchive(tmp_path / "data")
    archive.keep(Theirs(**vars(room())))
    archive.keep_places("room", [Place("home", "dock", 0.2, 1.0, 0.0)])
    (archive.dir / "current.json").write_text(json.dumps({"map_id": "room", "at": 2100}))
    if moved:
        (archive.dir / "room.v2000").mkdir()
        (archive.dir / "moves.json").write_text(json.dumps(
            [{"from": "room.v2000", "to": "room", "x": 1.0, "y": 0.5, "theta": 0.0, "share": 0.99, "at": 2100}]))
    cells = np.array([(3, 4, 9)], np.int32)
    for folder, name, rid in (("patrol", "scan.npz", "p1"), ("capture", "scans.npz", "c1")):
        d = tmp_path / "data" / folder / "runs" / rid
        (d / "photos").mkdir(parents=True)
        np.savez(d / name, hits=cells, free=cells + 1, box=np.zeros(4, np.int64))
        (d / "run.json").write_text(json.dumps({"map_id": "room", "started": 1500, "ended": 1600, "name": rid}))
        (d / "track.json").write_text(json.dumps({"points": [{"t": 1500.0, "x": 0.1, "y": 0.2, "yaw": 0.3}], "frames": [
            {"t": 1501.0, "camera": "front", "x": 0.15, "y": 0.2, "yaw": 0.3, "photo": "front-00001.jpg"}]}))
        (d / "photos" / "front-00001.jpg").write_bytes(b"jpg")
    pts = np.array([[1.0, 2.0, 0.5], [1.0, 2.0, 2.5]], "<f4")
    head = b"ply\nformat binary_little_endian 1.0\nelement vertex 2\nproperty float x\nproperty float y\nproperty float z\nend_header\n"
    (tmp_path / "data" / "capture" / "runs" / "c1" / "tof_points.ply").write_bytes(head + pts.tobytes())
    return tmp_path / "data"


CAMS = {"front": {"width": 4, "height": 3, "K": [1, 0, 2, 0, 1, 1.5, 0, 0, 1], "D": [0, 0, 0, 0, 0], "z": 0.07, "pitch": 0.04, "roll": 0.0}}


def a_room_with_a_cabinet(tmp_path):
    """A built site with one judged, measured cabinet, cut into pieces and assembled as found."""
    from site_twin import candidates, inventory, scene
    occ = np.zeros((80, 80), np.uint8)
    occ[:10, :] = occ[-10:, :] = occ[:, :10] = occ[:, -10:] = 2
    occ[10, 10:70] = occ[69, 10:70] = occ[10:70, 10] = occ[10:70, 69] = 1
    occ[30:38, 30:38] = 1
    m = MapData(map_id="room", png=b"", occupancy=occ, resolution=0.05, origin_x=0.0, origin_y=0.0, version=None)
    o = occupancy.vote(m, [])
    structure.write(o, tmp_path / "structure.usda")
    navmap.write(m, o, tmp_path / "nav")
    candidates.write(tmp_path)
    cid = json.loads((tmp_path / "candidates.json").read_text())["candidates"][0]["id"]
    (tmp_path / "judgments.json").write_text(json.dumps({"candidates": {cid: {"what": ["cabinet"], "sure": "high"}}}))
    (tmp_path / "cloud.json").write_text(json.dumps({"candidates": {cid: {"enough": True, "height_m": 1.2, "points": 90}}}))
    inventory.pieces(tmp_path)
    scene.assemble(tmp_path, "as_found", [])
    return f"cabinet_{cid}"
