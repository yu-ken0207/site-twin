"""A route for a robot to drive in a scene (Site Scene Spec, Scene Fidelity: "the patrol route is driven to its end, every stop
reached"): where it stops, and the way between, planned on the scene's own navigation map.

No navigation software is asked: the question is whether the scene can be driven where the real robot drove, not
how well some planner does it. The stops are places the real robot was, taken from one of its runs, or given.
The way is the shortest on the map's free cells that keeps the robot's sides clear of what stands; isaac/route.py
then drives a body of the robot's size along it and says what it met.
"""
from __future__ import annotations

import heapq
import json
import math
from pathlib import Path

import numpy as np
import yaml
from PIL import Image

from .source import FREE, Run

STOPS_APART_M = 3.0  # a stop is taken this far along the real robot's way from the last
CLEAR_M = 0.05  # the way keeps the robot's sides this clear of what stands
NEAR_M = 0.4  # a stop on a cell that is not clear is moved to the nearest that is, within this
SPEED, TURN = 0.4, 1.2  # m/s, rad/s: how fast the body is driven


def stops_of(run: Run, apart: float = STOPS_APART_M) -> list[list[float]]:
    """Places the real robot was on RUN, one every APART metres of its way, and where it ended."""
    xy = run.poses()[:, 1:3]
    went = np.r_[0.0, np.cumsum(np.hypot(*np.diff(xy, axis=0).T))]
    at = [int(np.searchsorted(went, d)) for d in np.arange(apart, went[-1], apart)]
    return [[round(float(v), 3) for v in xy[k]] for k in dict.fromkeys([*at, len(xy) - 1])]


class Floor:
    """A navigation map's cells a robot's middle may be on: free, and half the robot's width and CLEAR_M from all
    that is not."""

    def __init__(self, nav: Path, half_width: float):
        pgm = np.array(Image.open(nav / "map.pgm"))
        meta = yaml.safe_load((nav / "map.yaml").read_text(encoding="utf-8"))
        self.res, (self.ox, self.oy, _), self.h = float(meta["resolution"]), meta["origin"], pgm.shape[0]
        blocked, reach = pgm != FREE, int(math.ceil((half_width + CLEAR_M) / self.res))
        grown = blocked.copy()
        for dr in range(-reach, reach + 1):  # grown by a disc: what is within the robot's half width of a blocked cell
            for dc in range(-reach, reach + 1):
                if dr * dr + dc * dc <= reach * reach:
                    grown |= np.roll(np.roll(blocked, dr, 0), dc, 1)
        self.ok = ~grown
        self.ok[[0, -1], :] = self.ok[:, [0, -1]] = False

    def cell(self, x: float, y: float) -> tuple[int, int]:
        return self.h - 1 - int(math.floor((y - self.oy) / self.res)), int(math.floor((x - self.ox) / self.res))

    def middle(self, cell: tuple[int, int]) -> list[float]:
        return [round(self.ox + (cell[1] + 0.5) * self.res, 3), round(self.oy + (self.h - 1 - cell[0] + 0.5) * self.res, 3)]

    def nearest(self, x: float, y: float) -> tuple[int, int] | None:
        r, c = self.cell(x, y)
        n = int(NEAR_M / self.res)
        near = [(dr * dr + dc * dc, (r + dr, c + dc)) for dr in range(-n, n + 1) for dc in range(-n, n + 1)
                if 0 <= r + dr < self.ok.shape[0] and 0 <= c + dc < self.ok.shape[1] and self.ok[r + dr, c + dc]]
        return min(near)[1] if near else None

    def way(self, a: tuple[int, int], b: tuple[int, int]) -> list[tuple[int, int]] | None:
        """The shortest way from cell A to cell B over cells that are ok (A*, eight ways a cell)."""
        steps = [(dr, dc, math.hypot(dr, dc)) for dr in (-1, 0, 1) for dc in (-1, 0, 1) if dr or dc]
        cost, came, open_ = {a: 0.0}, {}, [(math.hypot(a[0] - b[0], a[1] - b[1]), a)]
        while open_:
            _, at = heapq.heappop(open_)
            if at == b:
                out = [b]
                while out[-1] in came:
                    out.append(came[out[-1]])
                return out[::-1]
            for dr, dc, d in steps:
                to = (at[0] + dr, at[1] + dc)
                if not self.ok[to] or (dr and dc and not (self.ok[at[0] + dr, at[1]] and self.ok[at[0], at[1] + dc])):
                    continue  # no cutting a corner between two blocked cells
                if cost[at] + d < cost.get(to, math.inf):
                    cost[to], came[to] = cost[at] + d, at
                    heapq.heappush(open_, (cost[to] + math.hypot(to[0] - b[0], to[1] - b[1]), to))
        return None

    def straight(self, a: tuple[int, int], b: tuple[int, int]) -> bool:
        n = int(max(abs(a[0] - b[0]), abs(a[1] - b[1])) * 2) + 1
        return all(self.ok[int(round(a[0] + (b[0] - a[0]) * k / n)), int(round(a[1] + (b[1] - a[1]) * k / n))] for k in range(n + 1))

    def few(self, way: list[tuple[int, int]]) -> list[tuple[int, int]]:
        """The way by its corners only: each the farthest cell seen straight from the last."""
        out, k = [way[0]], 0
        while k < len(way) - 1:
            far = next(j for j in range(len(way) - 1, k, -1) if j == k + 1 or self.straight(way[k], way[j]))
            out.append(way[far])
            k = far
        return out


def plan(site: Path, scene: str, stops: list[list[float]], stops_from: str = "given") -> dict:
    """The route in SCENE of SITE from where a robot is put into it through STOPS: for each stop the corners of the
    way to it from the one before, or that no way was found. Written beside the scene (route_plan.json)."""
    manifest = json.loads((site / "site.json").read_text(encoding="utf-8"))
    body, start = manifest["robot_body"], manifest["start"]
    floor = Floor(site / "scenes" / scene / "nav", max(abs(body[2]), abs(body[3])))
    at, legs = floor.nearest(start[0], start[1]), []
    if at is None:
        raise SystemExit(f"where the robot is put into the scene ({start[0]}, {start[1]}) is not clear on its map")
    for k, (x, y) in enumerate(stops):
        to = floor.nearest(x, y)
        way = floor.way(at, to) if to else None
        if way is None:
            legs.append({"stop": k, "at": [x, y], "way": None, "why": "not clear on the map" if to is None else "no way to it on the map"})
            continue
        legs.append({"stop": k, "at": floor.middle(to), "way": [floor.middle(c) for c in floor.few(way)]})
        at = to
    out = {"scene": scene, "body": body, "start": start, "stops_from": stops_from, "speed": SPEED, "turn": TURN, "legs": legs}
    (site / "scenes" / scene / "route_plan.json").write_text(json.dumps(out, indent=1), encoding="utf-8")
    return out
