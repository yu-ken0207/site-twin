"""site-twin: builds a site's scene from what was recorded there, laid out as docs/INPUT_SPEC.md says (SOURCE:
a folder with site.yaml, map/ and runs/<name>/), and measures a scene against the place (docs/SITE_SCENE_SPEC.md).

ALL IN ONE

  python -m site_twin build SOURCE SITE_DIR [--runs A,B] [--tops C,D] [--exam X,Y[,Z...]] [--isaac ...] [--from STEP] [--name NAME]

      Every step below in its order, as far as what is at hand allows (build.py); what is wanting for the rest is
      said. A step done is not done again.

  python -m site_twin demo [--from ARCHIVE_OR_URL] [--into DIR] [--isaac ...]

      The sample site fetched and built.

  site-twin compare SCENE.usd BAG_A [BAG_B] [--out DIR] [--body X0,X1,Y0,Y1] [--placed X,Y,YAW | none]

      A scene against one or two ROS 2 recordings of the place, in one go (compare.py): the verdict in the
      terminal, a report in one HTML file (DIR/report.html). With one recording, judged for reference only.

  python -m site_twin measure-scene SCENE.usd SOURCE RUN OTHER_RUN [--area X0,Y0,X1,Y1] [--placed X,Y,YAW | --placed fit] [--picture PNG]

      A scene made by any means measured as a site's twin is: what it says of itself and its lidar gap
      ratio along the real run RUN, against how far RUN and OTHER_RUN are apart. No simulator.

DATA IN

  python -m site_twin from-rosbag BAG SOURCE --map MAP.yaml --body X0,X1,Y0,Y1 [--scan T | --points T [--nearest M]] [--image T --camera-info T]
                                  [--depth T --depth-info T] [--fixed map] [--base base_link] [--name NAME] [--run RUN]

      A ROS 2 recording of any robot made a SOURCE (from_rosbag.py; needs the rosbag extra). The robot must have
      been localising on MAP.

  python -m site_twin from-phone polycam|3dscanner FOLDER SOURCE --body X0,X1,Y0,Y1 --lidar-height M [--name NAME] [--run RUN]

      A phone's scan made a SOURCE: Polycam's raw data (Developer Mode) or 3D Scanner App's All Data, unpacked in
      FOLDER. The floor is found and put at z = 0; the source has no map (nav draws one) and starts a robot where
      the scan began. --body, --lidar-height: the robot the scene is for (a phone says nothing of one).

  python -m site_twin place SOURCE RUN[,RUN...] ONTO_SITE_DIR

      A source in a frame of its own (a phone's scan) put into the frame of a site already built. Prints how much
      of what it saw lies on the map, and how much would turned otherwise: close together, the fit cannot be trusted.

  python -m site_twin from-cockpit COCKPIT_DATA RUN_ID[,RUN_ID...] SOURCE [--name NAME] [--cameras URL|FILE] [--depth cloud|frames] ...

      The records of amr-cockpit (the recorder the office sample was made with; needs amr-cockpit, not public yet) made a SOURCE.

THE STEPS, ONE BY ONE

  python -m site_twin nav SOURCE RUN[,RUN...] SITE_DIR [--name NAME]

      The navigation grade: the structure layer and its Nav2 map, from the source's map brought up to date by
      those runs' lidar, and site.json with each condition's result. The scene's frame is that map's.

  python -m site_twin task-fidelity SITE_DIR REAL_PATROLS_DIR SCENE_PATROLS_DIR --real ID,... --scene ID,... [--within M]
      Task-level fidelity: one patrol route driven on the spot and in the scene, stop by stop: stops reached,
      time taken, path driven (task.py says how a patrol is kept). Recorded in SITE_DIR/site.json and reported.
  python -m site_twin content SITE_DIR SOURCE [--area X0,Y0,X1,Y1] [--model JUDGMENTS.json] [--counted COUNT.json]
      Content completeness within an area: how much of it the robot saw; with a count made on the spot, object
      recall and precision; with a model's judgments, how alike they are to the approved ones.
  python -m site_twin drift SITE_DIR SOURCE LATEST_RUN OTHER_RUN [--scene NAME] [--area X0,Y0,X1,Y1]
      Scene Drift: the scene against the place as a later run found it, beside how far that run and another of the
      same route are apart. Recorded in SITE_DIR/site.json and reported; asked of nobody.
  python -m site_twin lidar SITE_DIR HELD_OUT_SITE_DIR SOURCE RUN OTHER_RUN [--area X0,Y0,X1,Y1] [--scene NAME]

      The lidar gap ratio, recorded in SITE_DIR/site.json: the lidar a robot would have along the real run
      RUN in the scene of HELD_OUT_SITE_DIR, a site built without RUN (SITE_DIR itself when it was), compared with
      that run's own lidar, against the difference between RUN and OTHER_RUN. --scene: that scene of the site,
      with its pieces, instead of the structure alone. SITE_DIR/checks/lidar_gap.png shows where they differ.

  python -m site_twin candidates SITE_DIR

      What stands free on the floor cut into candidates (candidates.json, candidates.png), to be judged.

  python -m site_twin views SOURCE SITE_DIR [--more RUN[,RUN...]] [--models DIR]

      The photos each thing is judged from (views/, views.json): the few that see it best, every person masked
      first, the thing's footprint drawn on. The detector's model is fetched once: get-people-model.

  python -m site_twin judge SITE_DIR OUT.json [--url URL --model NAME] [--only ID,ID]
  python -m site_twin judge-test SITE_DIR JUDGED.json [--approved FILE] [--kept-apart X0,Y0,X1,Y1]

      A model that reads pictures says what each thing is (docs/JUDGMENTS.md), and its judgments are marked
      against those a person approved. The model: SITE_TWIN_MODEL_URL, SITE_TWIN_MODEL, SITE_TWIN_MODEL_KEY.
      (python -m site_twin.mcp_server SITE_DIR: the same as tools an assistant calls.)

  python -m site_twin cloud SOURCE RUN[,RUN...] SITE_DIR [--tops RUN,...]

      How high things stand, from those runs' depth: each candidate's height (cloud.json), table tops and seats
      (surfaces.json), the highest point above each cell (heights.png).

  python -m site_twin pieces SITE_DIR

      The things judged to be furniture become pieces, each an asset of its own (pieces/), and the structure
      without them is written (shell.usda). Class sizes may be the site's own (classes.json).

  python -m site_twin assemble SITE_DIR SCENE_NAME [--moves MOVES.json]

      A scene of the site (scenes/SCENE_NAME/): the shell and every piece where it stands, with its Nav2 map.
      MOVES.json: {"moves": [{"piece": NAME, "to": [x, y, yaw]}, {"piece": NAME, "remove": true}, {"piece": DOOR, "door": "open"}],
      "moving": "all" | {"within": [x0, y0, x1, y1]} | {"pieces": [...]}}.

  python -m site_twin measure SITE_DIR RUN_DIR[,RUN_DIR...]

      Each piece against runs the site was not built from: where their lidar finds it and how large.

  python -m site_twin rest SITE_DIR SCENE_NAME [RESULT.json] [--isaac ...] [--seconds 30]

      The rest test: the scene left alone in Isaac Sim (isaac/rest.py), or RESULT.json from a simulation of
      one's own. --isaac: /path/to/isaac-sim/python.sh, or docker:NAME; or SITE_TWIN_ISAAC.

  python -m site_twin route SITE_DIR ROUTE [RESULT.json] [--scene NAME] [--run SOURCE RUN | --stops "x,y;x,y"] [--isaac ...]

      A route driven in the scene: planned on the scene's own map through places the real robot was and
      driven in Isaac Sim by a body of the robot's size (route.py, isaac/route.py), or RESULT.json from a
      simulation of one's own.

  python -m site_twin check SITE_DIR [--scene SCENE_NAME]
  python -m site_twin report SITE_DIR
  python -m site_twin approve SITE_DIR DATE

      The full grade's conditions checked and the grade they give written into site.json; the build report
      (report.html); a person's approval with its date, holding until the pieces or their measurement change.

  python -m site_twin get-people-model | get-simready-rules

      Fetched once: the detector that masks people; NVIDIA's rules for Asset Conformance (needs the validate extra and git).
"""
from __future__ import annotations

import argparse
import os
import json
import math
import sys
import time
from pathlib import Path

from . import SPEC, candidates, checks, cloud, inventory, lidar, measure, navmap, occupancy, overlap, people, report, scene, source, structure, views
from .source import Source

START_AHEAD_M = (0.3, 1.5)  # the robot starts ahead of its dock, the nearest it can turn on the spot: within these
TURN_M = 0.27  # what its corners sweep turning there


def start(src: Source, site: Path) -> dict:
    """Where a robot is put into the scene: where the source says (start), or ahead of the dock it names, out of
    whatever bay the dock sits in, on floor free all round."""
    if src.site.get("start"):
        return {"start": [round(float(v), 4) for v in src.site["start"]]}
    dock = src.site.get("dock")
    if dock is None:
        sys.exit(f"{src.dir}/site.yaml names neither a start nor a dock: where is the robot put into the scene?")
    dx, dy, theta = (float(v) for v in dock)
    near, far = START_AHEAD_M
    for step in range(int(round((far - near) / 0.05)) + 1):
        d = near + 0.05 * step
        x, y = dx + d * math.cos(theta), dy + d * math.sin(theta)
        if navmap.clear(site / "nav", x, y, TURN_M):
            return {"dock": [round(dx, 4), round(dy, 4), round(theta, 4)], "start": [round(x, 4), round(y, 4), round(theta, 4)]}
    sys.exit(f"no room to turn within {far} m ahead of the dock at ({dx:.2f}, {dy:.2f})")


def judge_scene_fidelity(manifest: dict) -> dict:
    """Like the place: its result from its two measurements, and the grade from all the checks."""
    like = manifest["checks"]["scene_fidelity"]
    gap, route = like["found"].get("lidar_gap"), like["found"].get("route")
    like["pending"] = [what for what, have in (("the boundary deviation against a real run", gap),
                                             ("the patrol route driven in the scene", route)) if not have]
    failed = (gap and not lidar.within(gap["deviation_cm"])) or (route and route["outcome"] != "completed")
    like["result"] = "fail" if failed else "pending" if like["pending"] else "pass"
    manifest["grade"] = checks.grade(manifest["checks"])
    return like


def robot_body(given: str | None) -> tuple[float, ...]:
    return tuple(float(v) for v in given.split(",")) if given else source.KACHAKA_BODY


def nav(src: Source, runs: list[str], site: Path, name: str) -> dict:
    body, seen = src.body, [(r, src.run(r).lidar()) for r in runs]
    m = src.map() if (src.dir / "map").is_dir() else occupancy.drawn_from(seen, body)  # a phone's scan comes with no map
    map_id = (src.site.get("from") or {}).get("map_id")
    low = [(r, rows) for r, rows in ((r, src.run(r).low()) for r in runs) if rows is not None]
    occ = occupancy.vote(m, seen, body, low)
    site.mkdir(parents=True, exist_ok=True)
    holds = structure.write(occ, site / "structure.usda", height=structure.raised((src.site.get("robot") or {}).get("lidar_height")))
    cells = navmap.write(m, occ, site / "nav")
    manifest = {"spec": SPEC, "site": name, "grade": None,
                "built": time.strftime("%Y-%m-%dT%H:%M:%S%z"), "map_id": map_id, "runs": occ.runs,
                "robot_body": list(body), "layers": {"structure": "structure.usda"}, "nav_map": "nav/map.yaml", **start(src, site),
                "structure": holds, "nav": cells, "checks": checks.navigation(site)}
    if (src.site.get("from") or {}).get("held"):  # no robot's lidar went into it: the report says what may judge it
        manifest["checks"]["scene_fidelity"]["found"][checks.HELD] = True
    judge_scene_fidelity(manifest)
    (site / "site.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=1), encoding="utf-8")
    return manifest




def lidar_gap(site: Path, held_out: Path, src: Source, replayed: str, other: str,
              area: tuple[float, float, float, float] | None = None, scene: str | None = None) -> dict:
    """The lidar gap ratio of SITE, measured on the scene built the same way from other runs (HELD_OUT) along the
    real run REPLAYED, against how far REPLAYED and OTHER are apart: a scene is not judged on the runs it was made of."""
    manifest = json.loads((site / "site.json").read_text(encoding="utf-8"))
    built_from = json.loads((held_out / "site.json").read_text(encoding="utf-8"))["runs"]
    if replayed in built_from:
        sys.exit(f"the held-out scene was built from {built_from}: it cannot be judged on {replayed}")
    # the structure as the navigation grade has it (everything that stands, cell by cell), or a scene put together
    # of it and the pieces (SCENE: what the full grade is judged by)
    measured = held_out / "scenes" / scene / "scene_flat.usdc" if scene else held_out / "structure.usda"
    r = lidar.report(measured, src, replayed, other, area, site / "checks" / "lidar_gap.png")
    (site / "checks" / "lidar_gap.json").write_text(json.dumps(r, ensure_ascii=False, indent=1), encoding="utf-8")
    manifest["checks"]["scene_fidelity"]["found"]["lidar_gap"] = {
        "ratio": round(r["twin"][0]["ratio"], 3), "deviation_max_cm": lidar.DEVIATION_MAX_CM, "tested_on": [replayed], "built_from": built_from,
        "yardstick": r["yardstick"]["runs"], "yardstick_share": round(r["yardstick"]["share"], 4),
        "share": round(r["twin"][0]["share"], 4), "deviation_cm": r["twin"][0]["deviation"],
        "yardstick_deviation_cm": r["yardstick"]["deviation"], **({"area": list(area)} if area else {}),
        "measured_on": f"scene {scene}" if scene else "the structure", **_when(src, replayed, other, built_from)}
    low = lidar.low_report(measured, src, replayed, other, area)  # what the slice does not see; said, and not yet judged
    manifest["checks"]["scene_fidelity"]["found"].pop("low", None)
    if low is not None:
        manifest["checks"]["scene_fidelity"]["found"]["low"] = low
    like = judge_scene_fidelity(manifest)
    (site / "site.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=1), encoding="utf-8")
    return like


def drift(site: Path, src: Source, latest: str, other: str, scene: str | None = None,
          area: tuple[float, float, float, float] | None = None) -> dict:
    """Scene Drift: how far the scene is from the place as a later run (LATEST) found it, against how far LATEST
    and OTHER (the same route, the same days) are apart. What the place itself changed since the scene was built
    is in it: it is said, and asked of nobody."""
    manifest = json.loads((site / "site.json").read_text(encoding="utf-8"))
    measured = site / "scenes" / scene / "scene_flat.usdc" if scene else site / "structure.usda"
    r = lidar.report(measured, src, latest, other, area)
    found = {"run": latest, "deviation_cm": r["twin"][0]["deviation"], "share": round(r["twin"][0]["share"], 4),
             "baseline": r["yardstick"]["runs"], "baseline_deviation_cm": r["yardstick"]["deviation"],
             "baseline_share": round(r["yardstick"]["share"], 4), **({"area": list(area)} if area else {}),
             **{k: v for k, v in _when(src, latest, other, manifest["runs"]).items() if k == "tested_days_after_built"}}
    manifest["checks"]["scene_fidelity"]["found"]["drift"] = found
    (site / "site.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=1), encoding="utf-8")
    return found


def _when(src: Source, replayed: str, other: str, built_from: list[str]) -> dict:
    """How long after the scene was built the tested run was made, and how far apart the yardstick's two runs are
    (days, by the runs' own clocks): two real runs differ mostly by how much the place changed between them, so a
    ratio is only read with these beside it. Left out where a run kept no times or is not in this source."""
    def began(name: str) -> float | None:
        try:
            t = src.run(name).poses()[:, 0]
        except (FileNotFoundError, ValueError):
            return None
        return float(t[0]) if len(t) and t[0] > 1e8 else None  # a clock that counts from 1970, not from the start
    a, b, built = began(replayed), began(other), [t for t in map(began, built_from) if t is not None]
    out = {}
    if a is not None and b is not None:
        out["yardstick_days_apart"] = round(abs(a - b) / 86400, 2)
    if a is not None and built:
        out["tested_days_after_built"] = round((a - max(built)) / 86400, 2)
    return out


def route(site: Path, route_id: str, result: Path) -> dict:
    manifest = json.loads((site / "site.json").read_text(encoding="utf-8"))
    r = json.loads(result.read_text(encoding="utf-8"))
    manifest["checks"]["scene_fidelity"]["found"]["route"] = {"route": route_id, "run": r["run"], "outcome": r["outcome"],
                                                  "stops": r["stops"], "seconds": r["seconds"]}
    like = judge_scene_fidelity(manifest)
    (site / "site.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=1), encoding="utf-8")
    return like


def check(site: Path, scene_name: str) -> dict:
    manifest = json.loads((site / "site.json").read_text(encoding="utf-8"))
    manifest["checks"] = {k: c for k, c in manifest["checks"].items() if k in checks.NAVIGATION} | checks.full(site, scene_name)
    manifest["checks"]["collision_completeness"] = checks.check_collision(site)  # what is left to say of glass changes as walls are judged
    manifest["judged_on_scene"] = scene_name
    manifest["grade"] = checks.grade(manifest["checks"])
    (site / "site.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=1), encoding="utf-8")
    return manifest


def _joined(argv: list[str]) -> list[str]:
    """--body -0.3,0.3,... as --body=-0.3,0.3,...: a value starting with a minus sign is otherwise taken for an option."""
    out, it = [], iter(argv)
    for a in it:
        if a in ("--body", "--placed", "--area", "--kept-apart", "--stops"):
            nxt = next(it, None)
            out.append(a if nxt is None else f"{a}={nxt}")
        else:
            out.append(a)
    return out


def main() -> None:
    sys.argv[1:] = _joined(sys.argv[1:])
    ap = argparse.ArgumentParser(prog="site_twin", description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    fp = sub.add_parser("from-phone")
    fp.add_argument("app", choices=["polycam", "3dscanner"])
    fp.add_argument("folder", type=Path)
    fp.add_argument("source", type=Path)
    fp.add_argument("--name")
    fp.add_argument("--run")
    # the robot to be simulated in the scene. A phone says nothing of it, so it is asked; the cockpit's records are
    # of the robot the cockpit drives (a Kachaka), unless said otherwise
    fp.add_argument("--body", required=True, help="the robot's box in its own frame, x0,x1,y0,y1 in metres")
    fp.add_argument("--lidar-height", type=float, required=True, help="how high above the floor its lidar looks, in metres")
    fc = sub.add_parser("from-cockpit")
    fc.add_argument("--body", help="the robot's box in its own frame, x0,x1,y0,y1 in metres (default: the Kachaka's)")
    fc.add_argument("--lidar-height", type=float, default=source.KACHAKA_LIDAR_M,
                    help="how high above the floor its lidar looks, in metres (default: the Kachaka's)")
    rb = sub.add_parser("from-rosbag")  # any robot's ROS 2 recording made a source (from_rosbag.py)
    rb.add_argument("bag", type=Path)
    rb.add_argument("source", type=Path)
    rb.add_argument("--map", type=Path, help="the Nav2 map (its yaml) the robot was localised on; without it, the one the bag holds (nav_msgs/OccupancyGrid), if any")
    rb.add_argument("--body", required=True, help="the robot's box in its own frame, x0,x1,y0,y1 in metres")
    rb.add_argument("--name")
    rb.add_argument("--run", default="run1")
    rb.add_argument("--scan", help="the planar lidar's topic, where the bag has several")
    rb.add_argument("--points", help="a 3D lidar's topic, instead of a planar one")
    rb.add_argument("--nearest", type=float, help="with --points: returns nearer than this (metres) are the robot itself or the sensor's lower limit, and say nothing (a point cloud does not carry its limits as a scan does)")
    rb.add_argument("--image")
    rb.add_argument("--camera-info")
    rb.add_argument("--depth", help="the depth camera's image topic (16UC1 or 32FC1)")
    rb.add_argument("--depth-info", help="its CameraInfo topic")
    rb.add_argument("--fixed", default="map")
    rb.add_argument("--base", default="base_link")
    pl = sub.add_parser("place")
    pl.add_argument("source", type=Path)
    pl.add_argument("runs")
    pl.add_argument("onto", type=Path)
    fc.add_argument("cockpit_data", type=Path)
    fc.add_argument("runs")
    fc.add_argument("source", type=Path)
    fc.add_argument("--name")
    fc.add_argument("--cameras", help="the cockpit's address to ask the cameras of, or a cameras.json kept earlier")
    fc.add_argument("--depth", choices=("cloud", "frames"), default="cloud")
    b = sub.add_parser("build")  # every step in its order, as far as what is at hand allows (build.py)
    b.add_argument("source", type=Path)
    b.add_argument("site", type=Path)
    b.add_argument("--runs", default="", help="the runs to build from (default: all but the exam)")
    b.add_argument("--exam", default="", help="TESTED,OTHER[,MORE...]: runs to judge the site by; TESTED is none it is built from, OTHER (of the same route) may be")
    b.add_argument("--later", help="a run of the exam's route made days after: how far the place has drifted from the scene since")
    b.add_argument("--tops", default="", help="more runs with depth, looked at for table tops and for photos to judge from, not built from (a capture by day, the chairs pulled out)")
    b.add_argument("--isaac", help="/path/to/isaac-sim/python.sh, or docker:NAME (or SITE_TWIN_ISAAC)")
    b.add_argument("--from", dest="again_from", help="do this step and all after it again")
    b.add_argument("--name")
    dm = sub.add_parser("demo")  # the sample site fetched and built (demo.py)
    dm.add_argument("--from", dest="sample", help="the sample's archive, a file or an address (or SITE_TWIN_SAMPLE; by default the office's, from the release)")
    dm.add_argument("--into", type=Path, default=Path("site_twin_demo"))
    dm.add_argument("--isaac", help="/path/to/isaac-sim/python.sh, or docker:NAME (or SITE_TWIN_ISAAC)")
    p = sub.add_parser("nav")
    p.add_argument("source", type=Path)
    p.add_argument("runs")
    p.add_argument("site", type=Path)
    p.add_argument("--name")
    tf = sub.add_parser("task-fidelity")  # one patrol route on the spot and in the scene, stop by stop (task.py)
    tf.add_argument("site", type=Path)
    tf.add_argument("real_dir", type=Path)
    tf.add_argument("scene_dir", type=Path)
    tf.add_argument("--real", required=True, help="the patrols on the spot: ID,ID,...")
    tf.add_argument("--scene", required=True, help="the patrols in the scene: ID,ID,...")
    tf.add_argument("--within", type=float, default=0.3, help="a stop is reached when the leg to it ends this near it (metres)")
    cc = sub.add_parser("content")  # coverage, objects and semantic accuracy within an area (content.py)
    cc.add_argument("site", type=Path)
    cc.add_argument("source", type=Path)
    cc.add_argument("--area")
    cc.add_argument("--model", type=Path, help="a model's judgments, marked against the site's approved ones")
    cc.add_argument("--counted", type=Path, help='a count made on the spot: {"chair": 7, ...}')
    dr = sub.add_parser("drift")  # how far the scene is from the place as a later run found it
    dr.add_argument("site", type=Path)
    dr.add_argument("source", type=Path)
    dr.add_argument("run")
    dr.add_argument("other_run")
    dr.add_argument("--scene")
    dr.add_argument("--area")
    q = sub.add_parser("lidar")
    q.add_argument("site", type=Path)
    q.add_argument("held_out", type=Path)
    q.add_argument("source", type=Path)
    q.add_argument("run")
    q.add_argument("other_run")
    q.add_argument("--area", help="x0,y0,x1,y1 in metres: only the cells within are compared")
    q.add_argument("--scene", help="measure this scene of the site (the structure with its pieces) instead of the structure alone")
    cp = sub.add_parser("compare")  # a scene against one or two recordings of the place: a verdict and a report
    cp.add_argument("scene", type=Path)
    cp.add_argument("bags", type=Path, nargs="+", help="one or two ROS 2 recordings of the place: the second says how far two real runs are apart")
    cp.add_argument("--out", type=Path, default=Path("compare_out"))
    cp.add_argument("--map", type=Path, help="the Nav2 map the robot was localised on, if the bags do not hold it (only kept beside the runs)")
    cp.add_argument("--body", help="x0,x1,y0,y1: the robot's box in its own frame, metres; what the lidar finds within it is left out")
    cp.add_argument("--scan")
    cp.add_argument("--points")
    cp.add_argument("--image")
    cp.add_argument("--camera-info")
    cp.add_argument("--placed", help="x,y,yaw: where the scene's origin stands on the robot's map; none: as it is; by default found by laying it on what the lidar found")
    ms2 = sub.add_parser("measure-scene")  # a scene made by other means: any USD, against a source's real runs
    ms2.add_argument("scene", type=Path)
    ms2.add_argument("source", type=Path)
    ms2.add_argument("run")
    ms2.add_argument("other_run")
    ms2.add_argument("--area", help="x0,y0,x1,y1 in metres: only the cells within are compared")
    ms2.add_argument("--placed", help="x,y,yaw: where the scene's origin stands on the robot's map (metres, radians); or 'fit': found by "
                                         "laying the scene on what the run's lidar found")
    ms2.add_argument("--picture", type=Path)
    r = sub.add_parser("route")
    r.add_argument("site", type=Path)
    r.add_argument("route", help="a name for the route")
    r.add_argument("result", type=Path, nargs="?", help="what a simulation of one's own found driving it; without it the route is planned and driven here")
    r.add_argument("--scene", default="as_found")
    r.add_argument("--run", nargs=2, metavar=("SOURCE", "RUN"), help="stop where the real robot was on this run")
    r.add_argument("--stops", help="x,y;x,y;... in metres on the map")
    r.add_argument("--isaac", help="/path/to/isaac-sim/python.sh, or docker:NAME (or SITE_TWIN_ISAAC)")
    sub.add_parser("candidates").add_argument("site", type=Path)
    v = sub.add_parser("views")
    v.add_argument("source", type=Path)
    v.add_argument("site", type=Path)
    v.add_argument("--more", default="")
    v.add_argument("--models", type=Path)
    sub.add_parser("get-people-model")
    sub.add_parser("get-simready-rules")  # NVIDIA's rules for Asset Conformance, fetched once
    jd = sub.add_parser("judge")
    jd.add_argument("site", type=Path)
    jd.add_argument("out", type=Path)
    jt = sub.add_parser("judge-test")
    jt.add_argument("site", type=Path)
    jt.add_argument("judged", type=Path)
    jt.add_argument("--approved", type=Path)
    jt.add_argument("--kept-apart", help="x0,y0,x1,y1: a part of the site nobody tunes the asking on, marked apart")
    for m in (jd,):  # the model that reads pictures: its address, its name; its key by SITE_TWIN_MODEL_KEY
        m.add_argument("--url", default=os.environ.get("SITE_TWIN_MODEL_URL"), required="SITE_TWIN_MODEL_URL" not in os.environ)
        m.add_argument("--model", default=os.environ.get("SITE_TWIN_MODEL"), required="SITE_TWIN_MODEL" not in os.environ)
        m.add_argument("--only", default="")
    c = sub.add_parser("cloud")
    c.add_argument("source", type=Path)
    c.add_argument("run")
    c.add_argument("site", type=Path)
    c.add_argument("--tops", default="")
    sub.add_parser("pieces").add_argument("site", type=Path)
    asm = sub.add_parser("assemble")
    asm.add_argument("site", type=Path)
    asm.add_argument("name")
    asm.add_argument("--moves", type=Path)
    rs = sub.add_parser("rest")
    rs.add_argument("site", type=Path)
    rs.add_argument("name")
    rs.add_argument("result", type=Path, nargs="?", help="what a simulation of one's own found; without it Isaac Sim is started here")
    rs.add_argument("--isaac", help="/path/to/isaac-sim/python.sh, or docker:NAME (or SITE_TWIN_ISAAC)")
    rs.add_argument("--seconds", type=float, default=30.0)
    ms = sub.add_parser("measure")
    ms.add_argument("site", type=Path)
    ms.add_argument("run")
    ck = sub.add_parser("check")
    ck.add_argument("site", type=Path)
    ck.add_argument("--scene", default="as_found")
    sub.add_parser("report").add_argument("site", type=Path)
    ok = sub.add_parser("approve")
    ok.add_argument("site", type=Path)
    ok.add_argument("date")
    a = ap.parse_args()
    if a.cmd == "demo":
        from . import demo
        print(json.dumps(demo.demo(a.sample, a.into, a.isaac, lambda line: print(line, file=sys.stderr)), ensure_ascii=False, indent=1))
        return
    if a.cmd == "build":
        from . import build
        split = lambda given: [r for r in given.split(",") if r]
        print(json.dumps(build.build(a.source, a.site, split(a.runs), split(a.exam), a.isaac, a.again_from, a.name,
                                     lambda line: print(line, file=sys.stderr), split(a.tops), a.later), ensure_ascii=False, indent=1))
        return
    if a.cmd == "get-simready-rules":
        print(checks.fetch_rules())
        return
    if a.cmd == "get-people-model":
        print(people.fetch_model())
        return
    if a.cmd == "measure":
        print(json.dumps(measure.write(a.site, [Path(r) for r in a.run.split(",") if r]), ensure_ascii=False))
        return
    if a.cmd == "check":
        m = check(a.site, a.scene)
        print(json.dumps({"site": m["site"], "grade": m["grade"]}, ensure_ascii=False))
        for k, c in m["checks"].items():
            print(k, c["result"], json.dumps(c["found"], ensure_ascii=False), *(c.get("pending") or []), sep=" | ")
        return
    if a.cmd == "approve":
        print(json.dumps(checks.approve(a.site, a.date)))
        return
    if a.cmd == "report":
        print(report.write(a.site))
        return
    if a.cmd == "rest":
        if a.result is None:
            from . import isaac
            a.result = a.site / "scenes" / a.name / "rest_result.json"
            a.result.write_text(json.dumps(isaac.run(isaac.where(a.isaac), "rest.py", a.site, a.name, [str(a.seconds)])), encoding="utf-8")
        print(json.dumps({k: v for k, v in scene.rest(a.site, a.name, a.result).items() if k != "each"}, ensure_ascii=False))
        return
    if a.cmd == "pieces":
        print(json.dumps(inventory.pieces(a.site), ensure_ascii=False))
        return
    if a.cmd == "assemble":
        asked = json.loads(a.moves.read_text(encoding="utf-8")) if a.moves else {}
        made = scene.assemble(a.site, a.name, asked.get("moves", []), asked.get("moving"))
        flat = a.site / "scenes" / a.name / "scene_flat.usdc"
        listed = json.loads((a.site / "pieces.json").read_text(encoding="utf-8"))["pieces"] if (a.site / "pieces.json").exists() else []
        # a chair is made by its class where its feet were found, and at its true size one moving in itself: some start
        # inside the table they were pushed under, a wall or the chair beside them
        standing, moving = overlap.find(flat), made["moving_in_themselves"]
        clearing = [*moving, *(p["name"] for p in listed if p["kind"] == "chair" and p["name"] in standing and p["name"] not in moving)]
        if clearing:
            way, feet = overlap.clear(flat, clearing, {p["name"] for p in listed if p["kind"] in ("table", "desk")})
            stuck = [k for k, v in way.items() if v is None]  # no clear place: one moving in itself stays one body, as measured
            if way or feet:
                made = scene.assemble(a.site, a.name, asked.get("moves", []), {"pieces": [k for k in moving if k not in stuck]},
                                      {k: v for k, v in way.items() if v}, feet)
            made["one_body_for_want_of_a_clear_place"] = [k for k in stuck if k in moving]
        made["standing_in_something"] = overlap.find(flat)
        print(json.dumps(made, ensure_ascii=False))
        return
    if a.cmd == "cloud":
        print(json.dumps(cloud.write(Source(a.source), [r for r in a.run.split(",") if r], a.site, [r for r in a.tops.split(",") if r])))
        return
    if a.cmd == "judge":
        from . import judge
        print(json.dumps(judge.judge(a.site, {"url": a.url, "name": a.model, "key": os.environ.get("SITE_TWIN_MODEL_KEY", "")}, a.out,
                                     [t for t in a.only.split(",") if t], lambda line: print(line, file=sys.stderr)), ensure_ascii=False))
        return
    if a.cmd == "judge-test":
        from . import judge
        print(json.dumps(judge.marks(a.site, a.judged, a.approved, kept_apart=tuple(float(v) for v in a.kept_apart.split(",")) if a.kept_apart else None),
                         ensure_ascii=False, indent=1))
        return
    if a.cmd == "views":
        print(json.dumps(views.write(Source(a.source), a.site, [r for r in a.more.split(",") if r], a.models), ensure_ascii=False))
        return
    if a.cmd == "from-phone":
        from . import from_phone
        print(json.dumps(from_phone.write(a.app, a.folder, a.source, a.name or a.source.name, a.run or a.app, robot_body(a.body), a.lidar_height), ensure_ascii=False))
        return
    if a.cmd == "from-rosbag":
        from . import from_rosbag
        print(json.dumps(from_rosbag.write(a.bag, a.source, a.map, robot_body(a.body), a.name or a.source.name, a.run, a.scan, a.points,
                                           a.image, a.camera_info, a.fixed, a.base, a.depth, a.depth_info, a.nearest), ensure_ascii=False))
        return
    if a.cmd == "place":
        from . import place
        print(json.dumps(place.write(Source(a.source), [r for r in a.runs.split(",") if r], a.onto), ensure_ascii=False))
        return
    if a.cmd == "from-cockpit":
        from . import from_cockpit  # needs amr-cockpit (not public yet); nothing else here does
        cams = a.cameras or ""
        cams = json.loads(Path(cams).read_text(encoding="utf-8")) if cams and Path(cams).is_file() else from_cockpit.cameras(cams) if cams else {}
        print(json.dumps(from_cockpit.write(a.cockpit_data, [r for r in a.runs.split(",") if r], a.source, a.name or a.source.name,
                                            cams, robot_body(a.body), a.lidar_height, a.depth), ensure_ascii=False))
        return
    if a.cmd == "candidates":
        print(json.dumps(candidates.write(a.site), ensure_ascii=False))
        return
    if a.cmd in ("task-fidelity", "content"):
        manifest = json.loads((a.site / "site.json").read_text(encoding="utf-8"))
        if a.cmd == "task-fidelity":
            from . import task
            got = task.compare(a.real_dir, a.real.split(","), a.scene_dir, a.scene.split(","), a.within)
            manifest.setdefault("measured", {})["task_fidelity"] = got
        else:
            from . import content
            counted = json.loads(a.counted.read_text(encoding="utf-8")) if a.counted else None
            got = content.measure(a.site, Source(a.source), tuple(float(v) for v in a.area.split(",")) if a.area else None, a.model, counted)
            manifest.setdefault("measured", {})["content"] = got
        (a.site / "site.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=1), encoding="utf-8")
        print(json.dumps(got, ensure_ascii=False))
        return
    if a.cmd == "drift":
        area = tuple(float(v) for v in a.area.split(",")) if a.area else None
        print(json.dumps(drift(a.site, Source(a.source), a.run, a.other_run, a.scene, area), ensure_ascii=False))
        return
    if a.cmd == "lidar":
        area = tuple(float(v) for v in a.area.split(",")) if a.area else None
        print(json.dumps(lidar_gap(a.site, a.held_out, Source(a.source), a.run, a.other_run, area, a.scene), ensure_ascii=False))
        return
    if a.cmd == "compare":
        from . import compare
        placed = None if a.placed is None else "none" if a.placed == "none" else tuple(float(v) for v in a.placed.split(","))
        got = compare.compare(a.scene, a.bags, a.out, a.map, tuple(float(v) for v in a.body.split(",")) if a.body else None,
                              a.scan, a.points, a.image, a.camera_info, placed, lambda line: print(line, file=sys.stderr))
        print(compare.verdict(got))
        return
    if a.cmd == "measure-scene":
        from . import any_scene
        nums = lambda given: tuple(float(v) for v in given.split(",")) if given else None
        fitted = any_scene.placed_by_fit(a.scene, Source(a.source), a.run) if a.placed == "fit" else None
        got = any_scene.measure(a.scene, Source(a.source), a.run, a.other_run, nums(a.area),
                                tuple(fitted["placed"]) if fitted else nums(a.placed), a.picture)
        print(json.dumps({**got, **({"placed_by_fit": fitted} if fitted else {})}, ensure_ascii=False, indent=1))
        return
    if a.cmd == "route" and a.result is None:
        from . import isaac, route as routes
        if bool(a.run) == bool(a.stops):
            sys.exit("where the route stops: --run SOURCE RUN (where the real robot was), or --stops x,y;x,y;...")
        stops = routes.stops_of(Source(Path(a.run[0])).run(a.run[1])) if a.run else [[float(v) for v in s.split(",")] for s in a.stops.split(";")]
        where = isaac.where(a.isaac)
        routes.plan(a.site, a.scene, stops, f"run {a.run[1]}" if a.run else "given")
        plan = a.site.resolve() / "scenes" / a.scene / "route_plan.json"
        found = isaac.run(where, "route.py", a.site, a.scene, [f"{isaac.IN_DOCKER}/{a.site.resolve().name}/scenes/{a.scene}/route_plan.json"
                                                                if where.startswith("docker:") else str(plan)])
        a.result = a.site / "checks" / f"route_{a.route}.json"
        a.result.write_text(json.dumps({"run": f"a body of the robot's size, stops from {'run ' + a.run[1] if a.run else 'those given'}, scene {a.scene}",
                                        **found}, ensure_ascii=False, indent=1), encoding="utf-8")
    if a.cmd == "route":
        print(json.dumps(route(a.site, a.route, a.result), ensure_ascii=False))
        return
    m = nav(Source(a.source), [r for r in a.runs.split(",") if r], a.site, a.name or a.site.name)
    print(json.dumps({k: m[k] for k in ("site", "grade", "map_id", "runs", "start", "structure", "nav")}, ensure_ascii=False))
    for k, c in m["checks"].items():
        print(k, c["result"], json.dumps(c["found"], ensure_ascii=False), *(c.get("pending") or []), sep=" | ")


if __name__ == "__main__":
    main()
