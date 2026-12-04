"""The full grade's scene: the site's pieces (inventory.py) and the structure without them, put together with the
moves a scenario asks for (Site Scene Spec, reconfigurability).

  assemble  a scene of the site (scenes/<name>/): scene.usda referencing the shell and every piece where it
            stands (the structure whole, where the site's pieces are not told apart) (and scene_flat.usdc, the same in one file), with the moves applied (a piece put elsewhere, or
            taken out), and the Nav2 map that goes with it. Moves are applied here, before the scene is started.
  rest      what a scene left alone in Isaac did, judged (Site Scene Spec, Physical Plausibility)
"""
from __future__ import annotations

import json
import math
import os
import sys
from pathlib import Path

import numpy as np
import yaml
from PIL import Image
from pxr import Gf, Usd, UsdGeom, UsdUtils

from . import navmap


REST_MOVED_M, REST_LEANED_DEG = 0.02, 2.0  # left alone, a piece that goes or leans further than this is not at rest


def rest(site: Path, name: str, result: Path) -> dict:
    """Records a scene's rest test (Site Scene Spec, Physical Plausibility) in its scene.json: RESULT is what isaac/rest.py wrote with
    the scene left alone in Isaac Sim, or the same said by a simulation of one's own."""
    r = json.loads(result.read_text(encoding="utf-8"))
    path = site / "scenes" / name / "scene.json"
    report = json.loads(path.read_text(encoding="utf-8"))
    pieces = json.loads((site / "pieces.json").read_text(encoding="utf-8"))["pieces"]
    listed = {p["name"] for p in pieces}
    # a piece that moves in itself is several bodies ("piece/body"), and some of them turn freely (a caster, a
    # wheel): that one of those has turned says nothing of a fall
    free = {}
    for p in pieces:
        at = moving_asset(site, p)
        if at and (site / at).parent.parent.joinpath("bodies.json").exists():
            free[p["name"]] = set(json.loads((site / at).parent.parent.joinpath("bodies.json").read_text(encoding="utf-8"))["turn_freely"])
    each = r.get("each", {})
    if each:
        r = {**r, "moved_max_m": max(v["moved_m"] for v in each.values()),
             "leaned_max_deg": max((v["leaned_deg"] for k, v in each.items()
                                    if not ("/" in k and k.split("/", 1)[1] in free.get(k.split("/", 1)[0], ()))), default=0.0)}
    seen = {part for path in each for part in path.split("/") if part in listed}  # a piece that moves in
    ok = (r["errors"] == 0 and (len(seen) if r.get("each") else r.get("count")) == report["pieces"] and r["moved_max_m"] <= REST_MOVED_M  # itself is many bodies
          and r["leaned_max_deg"] <= REST_LEANED_DEG)
    report["rest"] = {"result": "pass" if ok else "fail", **r, "moved_max_allowed_m": REST_MOVED_M,
                      "leaned_max_allowed_deg": REST_LEANED_DEG}
    path.write_text(json.dumps(report, ensure_ascii=False, indent=1), encoding="utf-8")
    return report["rest"]


def placed(listed: list[dict], moves: list[dict]) -> list[dict]:
    """The pieces where the scene has them: each move puts one elsewhere ("to": x, y, yaw), takes it out, or sets a
    door's leaf open or closed ("door")."""
    by_name = {p["name"]: dict(p) for p in listed}
    for m in moves:
        if m["piece"] not in by_name:
            sys.exit(f"the site has no piece {m['piece']!r}")
        if m.get("remove"):
            del by_name[m["piece"]]
        elif "door" in m:
            leaf = by_name[m["piece"]]
            if m["door"] not in leaf.get("door", {}) or m["door"] == "found":
                sys.exit(f"{m['piece']} is no door, or {m['door']!r} is not open or closed")
            leaf.update(dict(zip(("x", "y", "yaw"), leaf["door"][m["door"]])), moved=True)
        else:
            by_name[m["piece"]].update(dict(zip(("x", "y", "yaw"), m["to"])), moved=True)
    return list(by_name.values())


JAMB_CELLS = 4  # a shut door's end is joined on the map to what stands within this many cells of it


def under(p: dict, pgm_shape: tuple[int, int], res: float, ox: float, oy: float) -> np.ndarray:
    """The map's cells whose middle a piece's box covers."""
    rows, cols = np.indices(pgm_shape)
    dx, dy = ox + (cols + 0.5) * res - p["x"], oy + (pgm_shape[0] - 1 - rows + 0.5) * res - p["y"]
    c, s = math.cos(p["yaw"]), math.sin(p["yaw"])
    thin = 0.75 * res  # a door's leaf is thinner than a cell: it still shuts the cells it runs through
    return (np.abs(c * dx + s * dy) <= max(p["length"] / 2, thin)) & (np.abs(-s * dx + c * dy) <= max(p["width"] / 2, thin))


def moving_asset(site: Path, p: dict) -> str | None:
    """The asset of a piece's look as one that moves in itself (a chair on casters, with its joints), if the site
    has it (inventory.MOVING)."""
    look = p.get("look", "")
    at = f"pieces/_moving/{look.split(': ', 1)[1]}/usd/{look.split(': ', 1)[1]}.usda" if look.startswith("from a photo: ") else None
    return at if at and (site / at).exists() else None


def assemble(site: Path, name: str, moves: list[dict], moving: dict | str | None = None,
             shifted: dict[str, list[float]] | None = None, left_out: list[str] | None = None) -> dict:
    """MOVING: which pieces are put in as bodies and joints where their look has them, not as one body: "all", or
    {"within": [x0, y0, x1, y1]} for those standing there, or {"pieces": [NAME, ...]}. The rest are one rigid body
    each, as measured.
    SHIFTED: how far (dx, dy) some of those are put from where they were measured, to stand clear (overlap.clear);
    LEFT_OUT: the prims of the scene that are not in it for that (table legs that were those pieces' own feet)."""
    parted = (site / "pieces.json").exists()  # at the navigation grade nothing is told apart: the scene is the structure
    listed = json.loads((site / "pieces.json").read_text(encoding="utf-8"))["pieces"] if parted else []
    here = placed(listed, moves)
    def moves_in_itself_at(p: dict) -> bool:
        if not moving or not moving_asset(site, p):
            return False
        if moving == "all" or "pieces" in moving:
            return moving == "all" or p["name"] in moving["pieces"]
        return moving["within"][0] <= p["x"] <= moving["within"][2] and moving["within"][1] <= p["y"] <= moving["within"][3]
    jointed = [p["name"] for p in here if moves_in_itself_at(p)] if moving else []
    for p in here:
        if p["name"] in (shifted or {}):
            p["x"], p["y"] = p["x"] + shifted[p["name"]][0], p["y"] + shifted[p["name"]][1]

    out = site / "scenes" / name
    (out / "nav").mkdir(parents=True, exist_ok=True)
    stage = Usd.Stage.CreateNew(str(out / "scene.usda"))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    root = UsdGeom.Xform.Define(stage, "/Scene")
    stage.SetDefaultPrim(root.GetPrim())
    stage.DefinePrim("/Scene/Site", "Xform").GetReferences().AddReference("../../shell.usda" if parted else "../../structure.usda")
    UsdGeom.Xform.Define(stage, "/Scene/Pieces")
    for p in here:
        x = UsdGeom.Xform.Define(stage, f"/Scene/Pieces/{p['name']}")
        x.GetPrim().GetReferences().AddReference(f"../../{moving_asset(site, p) if p['name'] in jointed else p['asset']}")
        x.AddTranslateOp().Set(Gf.Vec3d(p["x"], p["y"], 0.0))
        x.AddRotateZOp().Set(math.degrees(p["yaw"]))
        if "door" in p:  # how it swings, for what runs the scene to open and shut it: its hinge and how far from it
            (xo, yo, ao), (xc, yc, ac) = p["door"]["open"], p["door"]["closed"]  # the leaf's middle is, from its two places
            swung = math.hypot(math.cos(ao) - math.cos(ac), math.sin(ao) - math.sin(ac))
            if swung < 1e-6:
                raise SystemExit(f"{p['name']}: open and shut it is turned the same way, so it has no hinge to swing on")
            reach = math.hypot(xo - xc, yo - yc) / swung
            x.GetPrim().SetCustomDataByKey("door", {
                "hinge": Gf.Vec2d(xo - reach * math.cos(ao), yo - reach * math.sin(ao)), "reach": reach,
                "open_yaw": float(ao), "closed_yaw": float(ac),
                "now": "closed" if [p["x"], p["y"], p["yaw"]] == p["door"]["closed"] else "open"})
    for path in left_out or []:
        stage.OverridePrim(path).SetActive(False)
    stage.GetRootLayer().Save()
    flat = stage.Flatten()  # the same scene in one file, for what takes a single file
    # flattening writes this machine's paths into it, of the file it came from and of every texture: the textures are
    # pointed to from where the file lies instead, so the site can be moved or given away with them still found
    flat.documentation = f"the scene {name} of the site {site.name}, in one file"
    lies = os.path.realpath(out)
    UsdUtils.ModifyAssetPaths(flat, lambda a: os.path.relpath(a, lies) if os.path.isabs(a) else a)
    flat.Export(str(out / "scene_flat.usdc"))

    # the Nav2 map: the site's, free where the pieces stood, occupied where they stand now
    pgm = np.array(Image.open(site / "nav" / "map.pgm"))
    meta = yaml.safe_load((site / "nav" / "map.yaml").read_text(encoding="utf-8"))
    res, (ox, oy, _) = float(meta["resolution"]), meta["origin"]
    def mark(x: float, y: float, value: int) -> None:
        r, c = pgm.shape[0] - 1 - int(math.floor((y - oy) / res)), int(math.floor((x - ox) / res))
        if 0 <= r < pgm.shape[0] and 0 <= c < pgm.shape[1]:
            pgm[r, c] = value
    was = {p["name"]: p for p in listed}
    for p in listed:
        for x, y in p["cells"]:
            mark(x, y, navmap.FREE)
    for p in here:
        if not p.get("stands_on_legs"):
            leaf = under(p, pgm.shape, res, ox, oy)
            if "door" in p and [p["x"], p["y"], p["yaw"]] == p["door"]["closed"]:  # a shut leaf shuts its doorway: on
                stood = pgm == navmap.OCCUPIED  # the map each end is joined to the nearest thing standing within a
                for way in (-1, 1):             # jamb's width (the leaf stops a hand short of it, and where a judgment
                    reach = way * (p["length"] / 2 - res / 2)  # put the hinge is some centimetres out)
                    x, y = p["x"] + reach * math.cos(p["yaw"]), p["y"] + reach * math.sin(p["yaw"])
                    r, c = pgm.shape[0] - 1 - int(math.floor((y - oy) / res)), int(math.floor((x - ox) / res))
                    r0, c0 = max(r - JAMB_CELLS, 0), max(c - JAMB_CELLS, 0)
                    near = np.argwhere(stood[r0:r + JAMB_CELLS + 1, c0:c + JAMB_CELLS + 1]) + (r0, c0)
                    if len(near):
                        tr, tc = near[np.argmin(np.hypot(*(near - (r, c)).T))]
                        while (r, c) != (tr, tc):  # a cell at a time, never corner to corner: no way through is left
                            if abs(tr - r) >= abs(tc - c):
                                r += int(np.sign(tr - r))
                            else:
                                c += int(np.sign(tc - c))
                            leaf[r, c] = True
            pgm[leaf] = navmap.OCCUPIED
            continue
        o = was[p["name"]]  # a table: the map has its legs, not its top; they go where it goes
        c, s = math.cos(p["yaw"] - o["yaw"]), math.sin(p["yaw"] - o["yaw"])
        for x, y in p["cells"]:
            mark(p["x"] + c * (x - o["x"]) - s * (y - o["y"]), p["y"] + s * (x - o["x"]) + c * (y - o["y"]), navmap.OCCUPIED)
    Image.fromarray(pgm).save(out / "nav" / "map.pgm")
    (out / "nav" / "map.yaml").write_text(yaml.safe_dump(meta), encoding="utf-8")
    report = {"scene": name, "pieces": len(here), "moved": sum(1 for p in here if p.get("moved")),
              "taken_out": len(listed) - len(here), "moves": moves, "moving_in_themselves": jointed,
              "put_clear_by_m": shifted or {}, "legs_left_out_as_their_feet": len(left_out or [])}
    (out / "scene.json").write_text(json.dumps(report, ensure_ascii=False, indent=1), encoding="utf-8")
    return report
