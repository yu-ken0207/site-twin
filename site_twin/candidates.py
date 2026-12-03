"""Piece candidates: what stands free on a built site's floor, cut into groups (the full grade's first step).

A candidate is a group of occupied cells of the scene's Nav2 map lying within GAP_M of one another, with floor all
round it: the four legs of a chair, a row of desks with the chairs pushed under them, a pillar. What touches the
edge of the known floor (unknown space at least BEYOND_M2 large: smaller patches are what the lidar never saw
under a desk or inside a cabinet) is taken for the site's shell (its outer walls and what stands against them: lidar at the
robot's height does not tell a cabinet from the wall behind it) and stays with the structure. What a candidate is,
which belong together and which are split is judged afterwards (judge.py, docs/JUDGMENTS.md): this only measures.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np
import yaml
from PIL import Image, ImageDraw

from . import navmap

GAP_M = 0.25  # cells this near one another are one candidate: a chair's legs, a desk's
BEYOND_M2 = 1.0  # unknown space this large is beyond the known floor


def grown(a: np.ndarray, r: int) -> np.ndarray:
    """Cells within r (a square) of a set one."""
    out = a.copy()
    for d in range(1, r + 1):
        out[d:, :] |= a[:-d, :]
        out[:-d, :] |= a[d:, :]
    a = out.copy()
    for d in range(1, r + 1):
        out[:, d:] |= a[:, :-d]
        out[:, :-d] |= a[:, d:]
    return out


def grouped(a: np.ndarray) -> np.ndarray:
    """Each set cell's group (1, 2, ...; 0 where unset): cells touching, corners too, are one group."""
    labels = np.zeros(a.shape, np.int32)
    h, w = a.shape
    n = 0
    for r0, c0 in zip(*np.nonzero(a)):
        if labels[r0, c0]:
            continue
        n += 1
        labels[r0, c0] = n
        stack = [(int(r0), int(c0))]
        while stack:
            r, c = stack.pop()
            for rr in range(max(r - 1, 0), min(r + 2, h)):
                for cc in range(max(c - 1, 0), min(c + 2, w)):
                    if a[rr, cc] and not labels[rr, cc]:
                        labels[rr, cc] = n
                        stack.append((rr, cc))
    return labels


def boxed(points: np.ndarray) -> dict:
    """The smallest upright box round the cells' middles (its middle, sides and turn), a cell's width added."""
    best = None
    for deg in range(0, 90, 2):
        t = math.radians(deg)
        u = points @ np.array([math.cos(t), math.sin(t)])
        v = points @ np.array([-math.sin(t), math.cos(t)])
        area = (np.ptp(u) or 0.0) * (np.ptp(v) or 0.0)
        if best is None or area < best[0] - 1e-9:
            best = (area, t, (u.min() + u.max()) / 2, (v.min() + v.max()) / 2, np.ptp(u), np.ptp(v))
    _, t, cu, cv, su, sv = best
    return {"x": cu * math.cos(t) - cv * math.sin(t), "y": cu * math.sin(t) + cv * math.cos(t),
            "length": float(su), "width": float(sv), "yaw": t}


def find(site: Path) -> list[dict]:
    pgm = np.array(Image.open(site / "nav" / "map.pgm"))
    meta = yaml.safe_load((site / "nav" / "map.yaml").read_text(encoding="utf-8"))
    res, (ox, oy, _) = float(meta["resolution"]), meta["origin"]
    occupied = pgm == navmap.OCCUPIED
    reach = max(1, int(round(GAP_M / 2 / res)))
    labels = grouped(grown(occupied, reach))
    unknown = grouped(pgm == navmap.UNKNOWN)
    large = np.nonzero(np.bincount(unknown.ravel()) * res * res >= BEYOND_M2)[0]
    beyond = np.isin(unknown, large[large > 0])
    shell = np.unique(labels[grown(beyond, reach + 1) & (labels > 0)])
    labels[~occupied] = 0
    walls = _stretches(np.isin(labels, shell) & grown(pgm == navmap.FREE, reach + 1), res, ox, oy)
    around = sum(np.roll(np.roll(occupied.astype(int), dr, 0), dc, 1) for dr in (-1, 0, 1) for dc in (-1, 0, 1)) - occupied
    out = []
    for g in np.unique(labels):
        if g == 0 or g in shell:
            continue
        rows, cols = np.nonzero(labels == g)
        mid = np.column_stack((ox + (cols + 0.5) * res, oy + (pgm.shape[0] - 1 - rows + 0.5) * res))
        box = boxed(mid)
        out.append({"cells": int(len(rows)), "legs": int((around[rows, cols] <= 1).sum()),
                    "x": round(box["x"], 3), "y": round(box["y"], 3), "length": round(box["length"] + res, 3),
                    "width": round(box["width"] + res, 3), "yaw": round(box["yaw"], 4),
                    "cell_middles": [[round(float(x), 3), round(float(y), 3)] for x, y in mid]})
    out.sort(key=lambda c: (-c["y"], c["x"]))
    for i, c in enumerate(out, 1):
        c["id"] = f"c{i:03d}"
    return [{"id": c.pop("id"), **c} for c in out], walls


STRETCH_M = 3.0  # the shell is looked at in stretches: what of it lies in one square this wide and hangs together
STRETCH_FEW = 10  # fewer cells than this (a quarter metre of wall) are no stretch to look at


def _stretches(faces: np.ndarray, res: float, ox: float, oy: float) -> list[dict]:
    """The shell where it faces floor the robot went over (FACES, as the map's rows and columns), cut into
    stretches to be judged from photos as the candidates are: a wall, a glass wall, what stands against one. The
    lidar tells none of these apart."""
    rows, cols = np.nonzero(faces)
    x, y = ox + (cols + 0.5) * res, oy + (faces.shape[0] - 1 - rows + 0.5) * res
    tile = np.floor(x / STRETCH_M).astype(int) * 100003 + np.floor(y / STRETCH_M).astype(int)
    reach = max(1, int(round(GAP_M / 2 / res)))
    out = []
    for t in np.unique(tile):
        a = np.zeros_like(faces)
        a[rows[tile == t], cols[tile == t]] = True
        groups = grouped(grown(a, reach))
        groups[~a] = 0
        for g in range(1, groups.max() + 1):
            r, c = np.nonzero(groups == g)
            if len(r) < STRETCH_FEW:
                continue
            mid = np.column_stack((ox + (c + 0.5) * res, oy + (faces.shape[0] - 1 - r + 0.5) * res))
            box = boxed(mid)
            out.append({"cells": int(len(r)), "x": round(box["x"], 3), "y": round(box["y"], 3),
                        "length": round(box["length"] + res, 3), "width": round(box["width"] + res, 3),
                        "yaw": round(box["yaw"], 4), "cell_middles": [[round(float(u), 3), round(float(v), 3)] for u, v in mid]})
    out.sort(key=lambda w: (-w["y"], w["x"]))
    return [{"id": f"w{i:03d}", **w} for i, w in enumerate(out, 1)]


PART_ON_M = 0.15  # a part's place ("at") is on the thing it is a part of: one of its cells is this near


def part(j: dict, things: list[dict], res: float) -> dict | None:
    """What a judgment of a part ("at": a place on it, "within_m": how far round, or how far along x and along y) is
    of: the cells within reach of what stands there (candidates, stretches of wall: a cabinet may stand across the
    line two stretches were cut at), boxed as a candidate is; "of" is whose cells they were."""
    if not any(math.hypot(x - j["at"][0], y - j["at"][1]) <= PART_ON_M for t in things for x, y in t["cell_middles"]):
        return None
    if isinstance(j["within_m"], list):
        reach = lambda xy: abs(xy[0] - j["at"][0]) <= j["within_m"][0] and abs(xy[1] - j["at"][1]) <= j["within_m"][1]
    else:
        reach = lambda xy: math.hypot(xy[0] - j["at"][0], xy[1] - j["at"][1]) <= j["within_m"]
    of = [t["id"] for t in things if any(reach(xy) for xy in t["cell_middles"])]
    mid = [xy for t in things for xy in t["cell_middles"] if reach(xy)]
    box = boxed(np.array(mid, float))
    return {"of": of, "cells": len(mid), "x": round(box["x"], 3), "y": round(box["y"], 3), "length": round(box["length"] + res, 3),
            "width": round(box["width"] + res, 3), "yaw": round(box["yaw"], 4), "cell_middles": mid}


def write(site: Path) -> dict:
    found, walls = find(site)
    (site / "candidates.json").write_text(json.dumps({"gap_m": GAP_M, "candidates": found, "walls": walls}, ensure_ascii=False, indent=1),
                                          encoding="utf-8")
    picture(site, found)
    return {"candidates": len(found), "cells": sum(c["cells"] for c in found), "stretches_of_wall": len(walls)}


def picture(site: Path, found: list[dict], scale: int = 6) -> None:
    """candidates.png: the map with each candidate's box and id, to look them over."""
    pgm = np.array(Image.open(site / "nav" / "map.pgm"))
    meta = yaml.safe_load((site / "nav" / "map.yaml").read_text(encoding="utf-8"))
    res, (ox, oy, _) = float(meta["resolution"]), meta["origin"]
    grey = np.where(pgm == navmap.OCCUPIED, 150, pgm).astype(np.uint8)
    im = Image.fromarray(grey).convert("RGB").resize((pgm.shape[1] * scale, pgm.shape[0] * scale), Image.NEAREST)
    d = ImageDraw.Draw(im)

    def px(x, y):
        return (x - ox) / res * scale, (pgm.shape[0] - (y - oy) / res) * scale
    for c in found:
        for x, y in c["cell_middles"]:
            u, v = px(x - res / 2, y + res / 2)
            d.rectangle((u, v, u + scale - 1, v + scale - 1), fill=(220, 60, 40))
        cs, sn = math.cos(c["yaw"]), math.sin(c["yaw"])
        corners = [px(c["x"] + cs * a * c["length"] / 2 - sn * b * c["width"] / 2,
                      c["y"] + sn * a * c["length"] / 2 + cs * b * c["width"] / 2)
                   for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
        d.polygon(corners, outline=(0, 90, 230))
        d.text(px(c["x"], c["y"]), c["id"][1:], fill=(0, 60, 160))
    im.save(site / "candidates.png")
