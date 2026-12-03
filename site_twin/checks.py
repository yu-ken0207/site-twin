"""The Site Scene Spec's conditions, checked on a built site folder. Each check answers "pass", "fail" or "pending"
(not measured yet: it needs something this build did not do), with what it found."""
from __future__ import annotations

import os
import hashlib
import json
import subprocess
import sys
import tempfile
from collections import Counter
from pathlib import Path

import numpy as np
from PIL import Image
from pxr import Usd, UsdGeom, UsdPhysics, UsdSemantics, UsdShade

from . import navmap, piece

PROFILE, PROFILE_VERSION = "Robotics-Prop", "4.0.0"
# NVIDIA's rules, fetched beside the code (the rules package on PyPI wants MaterialX, which does not build on aarch64)
RULES_REPO, RULES_AT = "https://github.com/NVIDIA/simready-foundation.git", "fd677ad"  # NVIDIA's rules, as of 2026-10-26
RULES_IN = Path("nv_core") / "tiers" / "simready_foundation_tier_core" / "asset_conformance" / "foundation" / "tier_core"


def rules() -> Path:
    """Where NVIDIA's rules are: where SITE_TWIN_SIMREADY_RULES says (a clone of their repository), else where
    get-simready-rules put them, else in this project's own assets."""
    said = os.environ.get("SITE_TWIN_SIMREADY_RULES")
    kept = [Path(said)] if said else [Path.home() / ".cache" / "site-twin" / "simready-foundation",
                                      Path(__file__).resolve().parents[1] / "assets" / "third_party" / "simready-foundation"]
    return next((k / RULES_IN for k in kept if (k / RULES_IN).exists()), kept[0] / RULES_IN)


def fetch_rules() -> Path:
    """NVIDIA's rules fetched once (their repository at the commit this was tried with), for rules() to find."""
    to = Path.home() / ".cache" / "site-twin" / "simready-foundation"
    if not (to / RULES_IN).exists():
        to.parent.mkdir(parents=True, exist_ok=True)
        subprocess.run(["git", "clone", "--quiet", RULES_REPO, str(to)], check=True)
        subprocess.run(["git", "-C", str(to), "checkout", "--quiet", RULES_AT], check=True)
    return to / RULES_IN



def check_form(site: Path) -> dict:
    stage = Usd.Stage.Open(str(site / "structure.usda"))
    found = {"metres_per_unit": UsdGeom.GetStageMetersPerUnit(stage), "up_axis": str(UsdGeom.GetStageUpAxis(stage)),
             "default_prim": str(stage.GetDefaultPrim().GetPath()) if stage.GetDefaultPrim() else None}
    ok = found["metres_per_unit"] == 1.0 and found["up_axis"] == "Z" and found["default_prim"] is not None
    return {"result": "pass" if ok else "fail", "found": found}


FLAT_M = 0.01  # a mesh no higher than this lies on the floor
ON_THE_LINE_M = 1e-4  # a middle this near the line between two cells of the map may count for either


def check_collision(site: Path) -> dict:
    """Everything standing collides and is labelled, and the Nav2 map is occupied exactly under it."""
    stage = Usd.Stage.Open(str(site / "structure.usda"))
    meshes = [p for p in stage.Traverse() if p.IsA(UsdGeom.Mesh)]
    # what lies flat on the floor (a part of it that is of another material) stands in nobody's way: it need not collide
    rises = lambda p: np.ptp(np.array(UsdGeom.Mesh(p).GetPointsAttr().Get(), float)[:, 2]) > FLAT_M
    bare = [str(p.GetPath()) for p in meshes if not p.HasAPI(UsdPhysics.CollisionAPI) and rises(p)]
    unlabelled = [str(p.GetPath()) for p in meshes if not UsdSemantics.LabelsAPI(p, "class").GetLabelsAttr().Get()]
    pts = np.vstack([np.array(UsdGeom.Mesh(p).GetPointsAttr().Get()).reshape(-1, 8, 3)  # Low: what the lidar looks over
                     for p in (stage.GetPrimAtPath(f"/Site/Structure/{name}") for name in ("Standing", "Low")) if p])
    middles = (pts[:, 0, :2] + pts[:, 2, :2]) / 2
    pgm = np.array(Image.open(site / "nav" / "map.pgm"))
    import yaml
    meta = yaml.safe_load((site / "nav" / "map.yaml").read_text(encoding="utf-8"))
    res, (ox, oy, _) = meta["resolution"], meta["origin"]
    # a box's middle may lie on the very line between two of the map's cells (a map whose origin is half a cell
    # off the lidar's grid: the BizLink map), and the layer keeps it in single precision: either cell is its own
    under, held = np.zeros(pgm.shape, bool), np.zeros(len(middles), bool)
    for dx in (-ON_THE_LINE_M, ON_THE_LINE_M):
        for dy in (-ON_THE_LINE_M, ON_THE_LINE_M):
            cols = np.floor((middles[:, 0] + dx - ox) / res).astype(int)
            rows = pgm.shape[0] - 1 - np.floor((middles[:, 1] + dy - oy) / res).astype(int)
            ok = (rows >= 0) & (rows < pgm.shape[0]) & (cols >= 0) & (cols < pgm.shape[1])
            under[rows[ok], cols[ok]] = True
            held[ok] |= pgm[rows[ok], cols[ok]] == navmap.OCCUPIED
            held[~ok] = True  # off the map: counted below
    stray = int(((pgm == navmap.OCCUPIED) & ~under).sum())
    missed = int((~held).sum())
    good = not bare and not unlabelled and stray == 0 and missed == 0
    return {"result": "pass" if good else "fail",
            "found": {"meshes": len(meshes), "without_collider": bare, "without_label": unlabelled,
                      "map_cells_with_nothing_standing": stray, "standing_with_map_free": missed,
                      "off_the_map": int((~ok).sum())},
            "pending": _glass(site)}


def _glass(site: Path) -> list[str]:
    """Glass walls are told apart where a stretch of wall was judged (pieces.json): what is left to say of Collision Completeness."""
    path = site / "pieces.json"
    if not path.exists():
        return ["glass walls are not told apart yet"]
    listed = json.loads(path.read_text(encoding="utf-8"))
    return [f"{len(listed['walls_not_judged'])} of {listed['walls']} stretches of wall are not judged: glass among them is not told apart"] \
        if listed["walls_not_judged"] else []


def navigation(site: Path) -> dict:
    return {"format_conformance": check_form(site), "collision_completeness": check_collision(site),
            "scene_fidelity": {"result": "pending", "found": {}}}


def _labelled(prim: Usd.Prim) -> list[str]:
    """The class a prim is labelled with, its own or the nearest above it."""
    while prim and not prim.IsPseudoRoot():
        got = UsdSemantics.LabelsAPI(prim, "class").GetLabelsAttr().Get()
        if got:
            return list(got)
        prim = prim.GetParent()
    return []


def _colliders(prim: Usd.Prim) -> list[Usd.Prim]:
    return [p for p in Usd.PrimRange(prim) if p.HasAPI(UsdPhysics.CollisionAPI)]


def check_piece_by_piece(site: Path, listed: dict, here: list[dict], stage: Usd.Stage) -> dict:
    names = [p["name"] for p in listed["pieces"]]
    missing = [p["name"] for p in here if not (site / p["asset"]).exists()
               or not _colliders(stage.GetPrimAtPath(f"/Scene/Pieces/{p['name']}"))]
    extra = sorted({p.GetName() for p in stage.GetPrimAtPath("/Scene/Pieces").GetChildren()} - {p["name"] for p in here})
    odd = [p["name"] for p in listed["pieces"] if p["kind"] not in piece.CLASSES]
    shell = stage.GetPrimAtPath("/Scene/Site/Structure/Standing").IsValid()
    left = dict(Counter(listed["left_in_the_structure"].values()))
    bad = missing or extra or odd or len(set(names)) != len(names) or not shell
    pending = [f"{n} candidates still in the structure: {why}" for why, n in sorted(left.items())]
    if listed["against_the_wall"]:
        pending.append(f"{len(listed['against_the_wall'])} stretches of wall hold what is no part of the building: no pieces yet")
    if not names:
        pending.append("no pieces yet")
    return {"result": "fail" if bad else "pending" if pending else "pass",
            "found": {"pieces": len(names), "kinds": dict(Counter(p["kind"] for p in listed["pieces"])),
                      "not_in_the_scene_as_an_asset": missing, "in_the_scene_but_not_listed": extra,
                      "of_no_class_of_ours": odd, "structure_a_layer_of_its_own": shell,
                      "left_in_the_structure": left,
                      "of_the_building": dict(Counter(listed.get("of_the_building", {}).values())),
                      "against_the_wall": listed["against_the_wall"],
                      "area": listed.get("area"), "outside_the_area": len(listed.get("outside_the_area", [])),
                      "too_small": len(listed.get("too_small", []))},
            "pending": pending}


def check_simready(site: Path, listed: dict) -> dict:
    """Every piece through NVIDIA's simready-validate: a piece passes when no feature the profile requires fails."""
    tool = Path(sys.executable).parent / "simready-validate"
    files = {str((site / p["asset"]).resolve()): p["name"] for p in listed["pieces"]}
    for moving in sorted((site / "pieces" / "_moving").glob("*/usd/*.usda")):  # a look as a piece that moves in itself
        files[str(moving.resolve())] = f"_moving/{moving.stem}"
    profile = f"{PROFILE} {PROFILE_VERSION}"
    note = ["the structure has no official profile: not checked against the rules that would apply"]
    RULES = rules()
    if not files or not tool.exists() or not RULES.exists():
        why = ("no pieces yet" if not files else "simready-validate is not installed: pip install 'site-twin[validate]'"
               if not tool.exists() else "NVIDIA's rules are not here: python -m site_twin get-simready-rules")
        return {"result": "pending", "found": {"profile": profile}, "pending": [why, *note]}
    with tempfile.TemporaryDirectory() as tmp:
        (Path(tmp) / "list.txt").write_text("\n".join(files), encoding="utf-8")
        run = subprocess.run([str(tool), "--rules-path", str(RULES / "capabilities"), "--features-path",
                              str(RULES / "features"), "--profiles-path", str(RULES / "profiles"), "--profile", PROFILE,
                              "--version", PROFILE_VERSION, "--asset_list", str(Path(tmp) / "list.txt"),
                              "--output", str(Path(tmp) / "out.json")], capture_output=True, text=True)
        out = Path(tmp) / "out.json"
        got = json.loads(out.read_text(encoding="utf-8")) if out.exists() else {}
    failed = {name: (sorted(k for k, f in got[path]["features_summary"].items() if f["blocking_failure"])
                     if path in got else [f"not validated: {run.stderr.strip()[-200:]}"])
              for path, name in files.items()}
    failed = {name: why for name, why in failed.items() if why}
    version = next((r["simready_validate_version"] for r in got.values()), None)
    return {"result": "fail" if failed else "pass",
            "found": {"profile": profile, "tool": f"simready-validate {version}", "passed": len(files) - len(failed),
                      "failed": failed},
            "pending": note}


def check_labels(stage: Usd.Stage) -> dict:
    meshes = [p for p in stage.Traverse() if p.IsA(UsdGeom.Mesh)]
    classes = Counter(c for p in meshes for c in _labelled(p))
    bare = [str(p.GetPath()) for p in meshes if not _labelled(p)]
    return {"result": "fail" if bare else "pass",
            "found": {"meshes": len(meshes), "without_label": bare, "classes": dict(classes)},
            "pending": ["the structure's classes are not mapped to a public taxonomy yet (the pieces carry Wikidata codes)"]}


def check_rearranging(here: list[dict], stage: Usd.Stage) -> dict:
    """Each piece stands in the scene by a placement of its own, and the list says whether moving it is advised; a
    door's leaf has a place open and a place closed."""
    fixed = [p["name"] for p in here
             if not UsdGeom.Xformable(stage.GetPrimAtPath(f"/Scene/Pieces/{p['name']}")).GetOrderedXformOps()]
    unsaid = [p["name"] for p in here if not p.get("move")]
    doors = {p["name"]: p.get("door", {}).get("found") for p in here if p["kind"] == "door"}
    stuck = [n for n, p in ((p["name"], p) for p in here if p["kind"] == "door")
             if not all(len(p.get("door", {}).get(st, ())) == 3 for st in ("open", "closed"))]
    return {"result": "fail" if fixed or unsaid or stuck else "pass" if here else "pending",
            "found": {"can_be_moved": sum(1 for p in here if p.get("move") == "ok"), "doors": doors,
                      "doors_without_both_places": stuck,
                      "not_advised": {p["name"]: p["move"] for p in here if p.get("move", "ok") != "ok"},
                      "without_a_placement_of_its_own": fixed, "without_advice": unsaid},
            "pending": [] if here else ["no pieces yet"]}


def check_physics(here: list[dict], stage: Usd.Stage, scene: dict) -> dict:
    lacking = {}
    for p in here:
        prim = stage.GetPrimAtPath(f"/Scene/Pieces/{p['name']}")
        solid = _colliders(prim)
        grips = [UsdPhysics.MaterialAPI(UsdShade.MaterialBindingAPI(c).ComputeBoundMaterial("physics")[0].GetPrim())
                 for c in solid]
        # a piece is one body, or (one that moves in itself) the bodies its joints hold together: each has a mass
        bodies = [prim] if prim.HasAPI(UsdPhysics.RigidBodyAPI) else [c for c in prim.GetChildren() if c.HasAPI(UsdPhysics.RigidBodyAPI)]
        lacks = [what for what, has in (
            ("rigid body", bool(bodies)),
            ("mass", bool(bodies) and all((UsdPhysics.MassAPI(b).GetMassAttr().Get() or 0) > 0 for b in bodies)),
            ("collider", bool(solid)),
            ("friction", bool(grips) and all(g.GetStaticFrictionAttr().Get() is not None for g in grips))) if not has]
        if lacks:
            lacking[p["name"]] = lacks
    rest = scene.get("rest")
    pending = ([] if rest else ["the rest test has not been run on this scene"]) + ([] if here else ["no pieces yet"])
    failed = lacking or (rest and rest["result"] != "pass")
    return {"result": "fail" if failed else "pending" if pending else "pass",
            "found": {"lacking": lacking, "mass": "estimated by class and volume, not weighed", "rest": rest},
            "pending": pending}


def check_looks(here: list[dict], stage: Usd.Stage) -> dict:
    """Every piece is seen: it has something drawn, with a material. Its colliders are drawn themselves, or kept
    out of the picture (purpose guide) where the piece has a look of its own; none is left neither."""
    unseen = []
    for p in here:
        prim = stage.GetPrimAtPath(f"/Scene/Pieces/{p['name']}")

        def surfaced(prim: Usd.Prim) -> bool:
            bound = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()[0]
            return bool(bound) and bound.GetSurfaceOutput().HasConnectedSource()

        def drawn(mesh: Usd.Prim) -> bool:
            """Seen, with a material: its own, or one for each of its parts (a look told into parts)."""
            img = UsdGeom.Imageable(mesh)
            parts = [s.GetPrim() for s in UsdGeom.Subset.GetGeomSubsets(UsdGeom.Imageable(mesh), familyName=UsdShade.Tokens.materialBind)]
            return (img.ComputeVisibility() != UsdGeom.Tokens.invisible and img.ComputePurpose() == UsdGeom.Tokens.default_
                    and (surfaced(mesh) or (bool(parts) and all(surfaced(part) for part in parts))))
        meshes = [m for m in Usd.PrimRange(prim) if m.IsA(UsdGeom.Mesh)]
        looks = [m for m in meshes if not m.HasAPI(UsdPhysics.CollisionAPI) and drawn(m)]
        hidden = [c for c in _colliders(prim) if not drawn(c)
                  and not (looks and UsdGeom.Imageable(c).ComputePurpose() == UsdGeom.Tokens.guide)]
        if hidden or not any(drawn(m) for m in meshes):
            unseen += [str(c.GetPath()) for c in hidden] or [str(prim.GetPath())]
    return {"result": "fail" if unseen else "pass" if here else "pending",
            "found": {"looks": dict(Counter(p.get("look", "box") for p in here)), "unseen": unseen},
            "pending": [] if here else ["no pieces yet"]}


def full(site: Path, scene_name: str) -> dict:
    """The full grade's conditions on one of the site's scenes (the one the site is judged by: as found)."""
    from . import scene as scenes
    listed = json.loads((site / "pieces.json").read_text(encoding="utf-8"))
    report = json.loads((site / "scenes" / scene_name / "scene.json").read_text(encoding="utf-8"))
    here = scenes.placed(listed["pieces"], report["moves"])
    stage = Usd.Stage.Open(str(site / "scenes" / scene_name / "scene.usda"))
    return {"object_separability": check_piece_by_piece(site, listed, here, stage), "asset_conformance": check_simready(site, listed), "semantic_labeling": check_labels(stage),
            "reconfigurability": check_rearranging(here, stage), "physical_plausibility": check_physics(here, stage, report), "visual_completeness": check_looks(here, stage),
            "geometric_accuracy": check_true_to_measure(site, here)}


def _as_built(site: Path) -> dict:
    """What the user's approval is given of: the pieces as listed (what each is, where, how large, its cells) and
    how a run found them. What else pieces.json says (which stretches of wall are judged, and as what) is no part
    of it, nor is what a piece looks like: a new material on a chair moves no chair."""
    pieces = [{k: v for k, v in p.items() if k != "look"}
              for p in json.loads((site / "pieces.json").read_text(encoding="utf-8"))["pieces"]]
    return {"pieces": hashlib.sha256(json.dumps(pieces, sort_keys=True).encode()).hexdigest(),
            "measured": hashlib.sha256((site / "measured.json").read_bytes()).hexdigest()}


def approve(site: Path, date: str) -> dict:
    """The user's approval of the site's pieces against their measurement (SITE_DIR/approved.json), on the date they
    gave it. It holds for these pieces and this measurement: a build that changes either waits for it again."""
    got = {"date": date, "of": _as_built(site)}
    (site / "approved.json").write_text(json.dumps(got, indent=1), encoding="utf-8")
    return got


def check_true_to_measure(site: Path, here: list[dict]) -> dict:
    """Each piece where and as large as a run it was not made from finds it (measured.json, site_twin measure), and
    the user's approval of that (approved.json, site_twin approve)."""
    path = site / "measured.json"
    got = json.loads(path.read_text(encoding="utf-8")) if path.exists() else None
    pending, approved = [], None
    off, beside = {}, []  # beside: against the structure, only known to stand there (measure.py)
    if got is None:
        pending.append("each piece's place and size against a measurement it was not made from")
    else:
        for p in here:
            m = got["pieces"].get(p["name"])
            if m is None or m["found"] == "not seen":
                pending.append(f"{p['name']} was not seen by a run it is measured against")
            elif m["found"] != "there":
                off[p["name"]] = m
            elif m.get("beside_structure"):
                beside.append(p["name"])
            elif (m["place_m"] > m.get("max_place_m", got["max_m"])
                  or m["size_m"] > m.get("max_size_m", got["max_m"])):
                off[p["name"]] = m
        given = site / "approved.json"
        given = json.loads(given.read_text(encoding="utf-8")) if given.exists() else None
        if given is None:
            pending.append("the user's approval")
        elif given["of"] != _as_built(site):
            pending.append(f"the user's approval (given on {given['date']} of an earlier build)")
        else:
            approved = given["date"]
    return {"result": "fail" if off else "pending" if pending else "pass",
            "found": {"against_measurement": got, "off": off, "only_seen_there": beside, "approved": approved},
            "pending": pending}

HELD = "built_from_a_sensor_held_in_the_hand"  # in Scene Fidelity's findings: a phone's scan, no robot's lidar
NAVIGATION = ("format_conformance", "collision_completeness", "scene_fidelity")  # what the navigation grade asks
FULL = ("object_separability", "asset_conformance", "semantic_labeling", "reconfigurability", "physical_plausibility", "visual_completeness", "geometric_accuracy")  # and the full grade besides
OVERHEAD = ("format_conformance", "collision_completeness", "asset_conformance", "semantic_labeling", "reconfigurability", "physical_plausibility", "visual_completeness")  # what the overhead grade asks to pass


def grade(checks: dict) -> str | None:
    """The grade the checks give: navigation when Format Conformance, Collision Completeness and Scene Fidelity pass,
    full when the seven conditions on the pieces pass as well. A site built from a sensor held in the hand has a
    grade of its own, overhead: Format Conformance, Collision Completeness and what was told of its pieces (Asset
    Conformance to Visual Completeness) pass; Scene Fidelity, Geometric Accuracy and Object Separability are said as
    found, and asked of nobody: seen from above, what stands low or under a top is not seen."""
    def all_pass(asked: tuple[str, ...]) -> bool:
        got = [checks[k]["result"] for k in asked if k in checks]
        return bool(got) and all(r == "pass" for r in got)
    if checks.get("scene_fidelity", {}).get("found", {}).get(HELD):
        return "overhead" if all(checks.get(k, {}).get("result") == "pass" for k in OVERHEAD) else None
    return None if not all_pass(NAVIGATION) else "full" if all_pass(FULL) else "navigation"
