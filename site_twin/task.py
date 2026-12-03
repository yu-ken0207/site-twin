"""Task-level fidelity of a scene (Site Scene Spec): one patrol route driven on the spot and in the scene, compared
stop by stop.

Both sides are patrols kept as a folder each: run.json ({"id", "started", "stops": [{"id", "x", "y", "state", "at"}]},
times in seconds) and track.json ({"points": [{"t", "x", "y"}]}), which is how amr-cockpit records a patrol. What is
compared, each stop a point:

  goal-reach agreement         the share of stops whose usual outcome is the same, a stop counting as reached when
                               the leg to it ends within WITHIN of it on either side (what each side's software
                               said is given beside it: the two do not ask the same nearness)
  traversal-time correlation   Pearson's r of the mean time of the leg to each stop, real against scene
  path deviation               the mean distance from where the robot went in the scene to where it went on the
                               spot, leg by leg; beside it the same between real runs (the baseline)

The robot's navigation on the spot may be its maker's and in the scene another (Nav2): the differences found hold
both the scene's and the software's.

What is asked (Site Scene Spec, Task-level fidelity; provisional, set on one office and one simulated garage):
every stop's outcome the same on both sides, and the path deviation over what the place differs by from itself
(the excess) at most EXCESS_MAX_M["mean"] over the stops and EXCESS_MAX_M["leg"] on any one leg.
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np


EXCESS_MAX_M = {"mean": 0.10, "leg": 0.25}


def judged(got: dict) -> dict:
    """Whether what compare found is within what the spec asks: the excess over the stops and the worst leg's, and
    pass, fail, or pending where the place's own runs give no baseline (fewer than two of them reached a stop)."""
    legs = [(r["stop"], round(r["path_deviation_m"] - r["path_baseline_m"], 3)) for r in got["by_stop"]
            if r["path_deviation_m"] is not None and r["path_baseline_m"] is not None]
    if got["goal_reach_agreement"] != 1.0 and not legs:  # a stop that comes out otherwise fails it, paths or none
        return {"result": "fail", "excess_max_m": EXCESS_MAX_M}
    if not legs or got["path_deviation_m"] is None or got["path_baseline_m"] is None:
        return {"result": "pending", "excess_max_m": EXCESS_MAX_M}
    worst = max(legs, key=lambda leg: leg[1])
    mean = round(got["path_deviation_m"] - got["path_baseline_m"], 3)
    ok = got["goal_reach_agreement"] == 1.0 and mean <= EXCESS_MAX_M["mean"] and worst[1] <= EXCESS_MAX_M["leg"]
    return {"result": "pass" if ok else "fail", "path_excess_m": mean, "path_excess_worst_m": worst[1],
            "path_excess_worst_stop": worst[0], "excess_max_m": EXCESS_MAX_M}


def patrol(folder: Path, within: float) -> dict:
    run = json.loads((folder / "run.json").read_text(encoding="utf-8"))
    track = json.loads((folder / "track.json").read_text(encoding="utf-8"))["points"]
    t = np.array([p["t"] for p in track])
    xy = np.array([[p["x"], p["y"]] for p in track])
    legs, since = {}, run["started"]
    for s in run["stops"]:
        on = (t >= since) & (t <= s["at"])
        short = float(np.hypot(*(xy[on][-1] - (s["x"], s["y"])))) if on.any() else float("inf")
        legs[s["id"]] = {"name": s.get("name", s["id"]), "said": s["state"] == "reached", "short_m": short, "reached": short <= within,
                         "seconds": s["at"] - since, "path": xy[on]}
        since = s["at"]
    return {"id": run["id"], "legs": legs}


def off(path: np.ndarray, other: np.ndarray) -> float:
    """The mean distance from PATH's points to the line OTHER went along."""
    if len(path) == 0 or len(other) < 2:
        return float("nan")
    a, ab = other[:-1], other[1:] - other[:-1]
    long2 = np.maximum((ab * ab).sum(axis=1), 1e-12)
    s = np.clip(((path[:, None, :] - a[None]) * ab[None]).sum(axis=2) / long2[None], 0.0, 1.0)
    return float(np.linalg.norm(path[:, None, :] - (a[None] + s[..., None] * ab[None]), axis=2).min(axis=1).mean())


def compare(real_dir: Path, real_ids: list[str], scene_dir: Path, scene_ids: list[str], within: float = 0.3) -> dict:
    real = [patrol(real_dir / r, within) for r in real_ids]
    sim = [patrol(scene_dir / r, within) for r in scene_ids]
    stops, rows = list(real[0]["legs"]), []
    for s in stops:
        r, m = [x["legs"][s] for x in real], [x["legs"][s] for x in sim]
        got_r, got_m = [x for x in r if x["reached"]], [x for x in m if x["reached"]]
        between = [off(x["path"], y["path"]) for x in got_m for y in got_r]
        among = [off(x["path"], y["path"]) for i, x in enumerate(got_r) for j, y in enumerate(got_r) if i != j]
        ends = lambda legs: round(float(np.median([x["short_m"] for x in legs if np.isfinite(x["short_m"])])), 2)
        mean = lambda legs: round(float(np.mean([x["seconds"] for x in legs])), 1) if legs else None
        rows.append({"stop": s, "name": r[0]["name"], "real_said_reached": f"{sum(x['said'] for x in r)}/{len(r)}",
                     "scene_said_reached": f"{sum(x['said'] for x in m)}/{len(m)}",
                     "real_ends_short_m": ends(r), "scene_ends_short_m": ends(m),
                     "real_reached": f"{len(got_r)}/{len(r)}", "scene_reached": f"{len(got_m)}/{len(m)}",
                     "agree": (len(got_r) * 2 > len(r)) == (len(got_m) * 2 > len(m)),
                     "real_seconds": mean(got_r), "real_seconds_sd": round(float(np.std([x["seconds"] for x in got_r])), 1) if got_r else None,
                     "scene_seconds": mean(got_m),
                     "path_deviation_m": round(float(np.nanmean(between)), 3) if between else None,
                     "path_baseline_m": round(float(np.nanmean(among)), 3) if among else None})
    both = np.array([(x["real_seconds"], x["scene_seconds"]) for x in rows if x["real_seconds"] and x["scene_seconds"]])
    over = lambda k: round(float(np.mean(had)), 3) if (had := [r[k] for r in rows if r[k] is not None]) else None
    got = {"real_runs": real_ids, "scene_runs": scene_ids, "stops": len(stops), "within_m": within,
            "goal_reach_agreement": round(sum(r["agree"] for r in rows) / len(rows), 3),
            "traversal_time_correlation": round(float(np.corrcoef(*both.T)[0, 1]), 3) if len(both) > 2 else None,
            "traversal_time_scene_to_real": round(float(both[:, 1].sum() / both[:, 0].sum()), 3) if len(both) else None,
            "path_deviation_m": over("path_deviation_m"), "path_baseline_m": over("path_baseline_m"), "by_stop": rows}
    return {**got, **judged(got)}
