"""Does the lidar gap ratio tell a wrong scene from a right one? A built site's scene is spoilt on purpose (pieces
taken out, pieces shifted) and measured each time against the same real run.

  python tools/lidar_sensitivity.py SITE SOURCE RUN OTHER_RUN [--isaac ...]

Works in a copy of SITE (kept with --keep DIR, to do more with the spoilt scenes). With --isaac, the route planned on the scene as found is also driven in each spoilt scene:
whether a robot that believes the right map gets through the wrong scene.
"""
import argparse
import json
import math
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from site_twin import any_scene, isaac, route  # noqa: E402
from site_twin.source import Source  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("site", type=Path)
ap.add_argument("source", type=Path)
ap.add_argument("run")
ap.add_argument("other")
ap.add_argument("--isaac")
ap.add_argument("--keep", type=Path, help="leave the copy with its spoilt scenes here")
a = ap.parse_args()
with tempfile.TemporaryDirectory() as tmp:
    site = (a.keep or Path(tmp)) / a.site.name
    shutil.copytree(a.site, site, ignore=shutil.ignore_patterns("views", "cockpit", "*.bak*"))
    pieces = [p for p in json.loads((site / "pieces.json").read_text())["pieces"] if p["kind"] != "door"]
    rng = np.random.default_rng(0)
    turn = rng.uniform(0, 2 * math.pi, len(pieces))  # each piece's own way to be shifted, the same for every distance
    spoilt = {"as_found": [],
              "no_chairs": [{"piece": p["name"], "remove": True} for p in pieces if p["kind"] in ("chair", "stool")],
              "no_tables": [{"piece": p["name"], "remove": True} for p in pieces if p["kind"] in ("table", "desk")],
              "no_pieces": [{"piece": p["name"], "remove": True} for p in pieces]}
    for cm in (5, 10, 20, 40, 80):
        spoilt[f"shifted_{cm}cm"] = [{"piece": p["name"], "to": [p["x"] + cm / 100 * math.cos(t), p["y"] + cm / 100 * math.sin(t), p["yaw"]]}
                                     for p, t in zip(pieces, turn)]
    src, rows = Source(a.source), []
    stops = route.stops_of(src.run(a.run))
    for name, moves in spoilt.items():
        if moves:
            (site / f"{name}.json").write_text(json.dumps({"moves": moves}))
            got = subprocess.run([sys.executable, "-m", "site_twin", "assemble", str(site), name, "--moves", str(site / f"{name}.json")],
                                 capture_output=True, text=True)
            if got.returncode:
                sys.exit(got.stderr[-800:])
        gap = any_scene.measure(site / "scenes" / name / "scene_flat.usdc", src, a.run, a.other)["scene_fidelity"]["found"]["lidar_gap"]
        row = {"scene": name, "ratio": gap["ratio"], "share": gap["share"], "scene_only": gap["scene_only_cells"], "real_only": gap["real_only_cells"]}
        if a.isaac:
            route.plan(site, "as_found", stops)  # the way a robot that believes the scene as found would go
            if name != "as_found":
                shutil.copy(site / "scenes" / "as_found" / "route_plan.json", site / "scenes" / name / "route_plan.json")
            where = f"{isaac.IN_DOCKER}/{site.name}/scenes/{name}/route_plan.json" if a.isaac.startswith("docker:") else str(site / "scenes" / name / "route_plan.json")
            drove = isaac.run(a.isaac, "route.py", site, name, [where])
            row.update(route=drove["outcome"], stops=drove["stops"], touched=len(drove["touched"]))
        rows.append(row)
        print(json.dumps(row), flush=True)
