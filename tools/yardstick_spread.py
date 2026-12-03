"""How far apart real runs of one place are from each other, pair by pair: the yardstick the lidar gap ratio is
measured by, and how much it varies with which two runs are taken.

  python tools/yardstick_spread.py SOURCE RUN,RUN,RUN[,...] [SCENE.usd]

Prints each pair's gap (the share of cells one found occupied where the other saw the floor clear). With SCENE,
also the scene's gap along each run, and so the ratio it would get with each choice of the two runs: a ratio that
swings with the choice says the threshold is only as firm as the yardstick.
"""
import itertools
import json
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from site_twin import cells, lidar  # noqa: E402
from site_twin.source import Source  # noqa: E402

src, names = Source(Path(sys.argv[1])), sys.argv[2].split(",")
scene = Path(sys.argv[3]) if len(sys.argv) > 3 else None
runs = {n: src.run(n) for n in names}
paths = {n: r.poses()[:, 1:3] for n, r in runs.items()}
lo = np.vstack(list(paths.values())).min(axis=0) - lidar.REACH_M - 0.5
hi = np.vstack(list(paths.values())).max(axis=0) + lidar.REACH_M + 0.5
box = tuple(math.floor(v / cells.CELL) for v in (*lo, *hi))
near = {n: lidar.near_path(box, paths[n], lidar.REACH_M) for n in names}
snap = {n: cells.Snapshot.of(n, runs[n].lidar(), box) for n in names}
pair = {}
for a, b in itertools.combinations(names, 2):
    pair[(a, b)] = pair[(b, a)] = lidar.apart(snap[a], snap[b], near[a], near[b])["share"]
    began = [float(runs[n].poses()[0, 0]) for n in (a, b)]
    print(json.dumps({"runs": [a, b], "gap": round(pair[(a, b)], 4), **({"hours_apart": round(abs(began[0] - began[1]) / 3600, 1)} if min(began) > 1e8 else {})}))
gaps = np.array([pair[k] for k in itertools.combinations(names, 2)])
print(json.dumps({"pairs": len(gaps), "least": round(float(gaps.min()), 4), "median": round(float(np.median(gaps)), 4), "most": round(float(gaps.max()), 4)}))
if scene:
    for a in names:
        twin = cells.Snapshot.of("scene", lidar.scanned(scene, runs[a]), box)
        got = lidar.apart(twin, snap[a], near[a], near[a])["share"]
        ratios = [got / pair[(a, b)] for b in names if b != a]
        print(json.dumps({"scene_along": a, "gap": round(got, 4), "ratio_least": round(min(ratios), 2), "ratio_most": round(max(ratios), 2)}))
