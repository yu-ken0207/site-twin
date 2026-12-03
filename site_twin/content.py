"""Content completeness of a site within an area (Site Scene Spec): how much of the area the robot saw, what was
made of what it found there, and how alike a model's judgments are to the approved ones.

  coverage           of the area's box: the floor a robot can reach and that the lidar of the runs the site was built
                     from saw clear, what stands, and what was never seen (behind what stands, or outside the walls)
  semantic accuracy  of the things in the area a person judged, the share a model called by the same words

Object recall and precision need a count made on the spot by a person (COUNTED: {"class": how many}); without it
what the scene holds is given and the two are left unmeasured.
"""
from __future__ import annotations

import json
import math
from collections import Counter
from pathlib import Path

import numpy as np

from . import cells, judge
from .source import Source


def coverage(src: Source, runs: list[str], area) -> dict:
    x0, y0, x1, y1 = area
    box = tuple(math.floor(v / cells.CELL) for v in (x0, y0, x1, y1))
    seen = [cells.Snapshot.of(r, src.run(r).lidar(), box) for r in runs]
    occ = np.any([s.occ for s in seen], axis=0)
    free = np.any([s.free for s in seen], axis=0) & ~occ
    inside = np.zeros_like(occ)  # the floor a robot could be on: what is reached from where it drove without crossing what stands
    todo = []
    for r in runs:
        for x, y in src.run(r).poses()[::20, 1:3]:
            i, j = math.floor(x / cells.CELL) - box[0], math.floor(y / cells.CELL) - box[1]
            if 0 <= i < occ.shape[0] and 0 <= j < occ.shape[1] and not occ[i, j]:
                todo.append((i, j))
    while todo:
        i, j = todo.pop()
        if inside[i, j]:
            continue
        inside[i, j] = True
        for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            a, b = i + di, j + dj
            if 0 <= a < occ.shape[0] and 0 <= b < occ.shape[1] and not occ[a, b] and not inside[a, b]:
                todo.append((a, b))
    floor = int(inside.sum())
    neither = ~occ & ~free  # within the area's box and never seen: behind what stands, or outside the walls
    return {"floor_m2": round(floor * cells.CELL ** 2, 1), "seen_clear_share": round(float((inside & free).sum() / max(floor, 1)), 3),
            "never_seen_m2": round(float((inside & ~free).sum()) * cells.CELL ** 2, 2),
            "box_m2": round(occ.size * cells.CELL ** 2, 1), "box_standing_m2": round(float(occ.sum()) * cells.CELL ** 2, 1),
            "box_never_seen_m2": round(float(neither.sum()) * cells.CELL ** 2, 1)}


def measure(site: Path, src: Source, area: tuple[float, float, float, float] | None = None, model: Path | None = None,
            counted: dict[str, int] | None = None) -> dict:
    manifest = json.loads((site / "site.json").read_text(encoding="utf-8"))
    listed = json.loads((site / "pieces.json").read_text(encoding="utf-8"))
    area = tuple(area or listed["area"])
    inside = lambda t: area[0] <= t["x"] <= area[2] and area[1] <= t["y"] <= area[3]
    pieces = Counter(q["kind"] for q in listed["pieces"] if inside(q))
    out = {"area": list(area), "coverage": coverage(src, manifest["runs"], area), "pieces": dict(pieces)}
    if counted is not None:  # of each class: what is there, what the scene holds, and the lesser of the two as found
        there, held = sum(counted.values()), sum(pieces.values())
        found = sum(min(n, pieces.get(k, 0)) for k, n in counted.items())
        out["objects"] = {"counted": counted, "recall": round(found / max(there, 1), 3), "precision": round(found / max(held, 1), 3)}
    if model:
        known = {tid for tid, t in judge.things(site).items() if inside(t)}
        right = json.loads((site / "judgments.json").read_text(encoding="utf-8"))["candidates"]
        told = json.loads(model.read_text(encoding="utf-8"))["candidates"]
        rows = [(tid, right[tid]["what"], (told.get(tid) or {}).get("what")) for tid in sorted(known) if tid in right]
        out["semantic_accuracy"] = {"model": model.stem, "things": len(rows), "alike": sum(bool(m) and set(m) == set(w) for _, w, m in rows),
                                    "differ": [{"id": t, "approved": w, "model": m} for t, w, m in rows if not m or set(m) != set(w)]}
    return out
