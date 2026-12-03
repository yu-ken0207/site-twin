"""What each candidate, stretch of wall and table top is, told from its photos by a model that reads pictures, and
how well a model tells it (docs/JUDGMENTS.md: the file this writes).

  judge   every thing that has photos (views/) is shown to the model with what was measured of it, and what the
          model says is written as a judgment
  marks   judgments set against those a person approved for the same site: how many it told alike

The model is any that answers the chat interface most of them share (OpenAI's "chat/completions": the cloud ones,
and Ollama, llama.cpp, vLLM on one's own machine), given by its address, its name and, where it wants one, a key.

Not told here yet: a part of a thing apart from the rest of it, a door's hinge and swing, where each stool of a
blob stands. Those are judged from several photos and the map together (the MCP tools, site_twin.mcp_server, and the skill
in skills/site-twin-judge).
"""
from __future__ import annotations

import base64
import json
import math
import urllib.request
from pathlib import Path

import numpy as np

from . import piece, structure

FURNITURE = [k for k in piece.CLASSES if k not in ("door", "unknown")]
BUILDING = [k for k in structure.DRAWN]
WORDS = {
    "chair": "an office chair or any seat with a back", "desk": "a desk one person works at",
    "table": "a table several people sit round", "cabinet": "a box with doors or drawers, a pedestal, a locker",
    "shelf": "open shelving", "stool": "a bar stool, a seat without a back",
    "wall": "a solid wall, or the solid sill below a window", "column": "a pillar of the building",
    "glass_wall": "a partition of glass one sees through, framed or not",
    "shut_door": "a door found shut, in a wall", "fixture": "something fixed to the floor: a bar, a counter, a planter",
    "unknown": "it cannot be told from these photos",
}
SURE = ("high", "medium", "low")
OF = {"c": "a blob the robot's lidar found standing on the floor, clear of the walls",
      "w": "a stretch of what the lidar took for wall",
      "t": "a flat top the depth camera found at table height"}
ASKED = """You are shown photos taken by a small robot whose cameras are about 10 cm above the floor, so everything is seen from below.
One thing is meant: {of}. Its footprint on the floor is drawn on each photo as a magenta outline.
Measured of it: {measured}.

Say what stands inside that outline. Use only these words:
{words}

Answer with one JSON object and nothing else:
{{"what": [one word, or several when several things stand in the outline together],
  "split": true when it is several things that should be told apart, else false,
  "sure": "high", "medium" or "low",
  "note": one sentence: what you see that makes you say so}}
Do not guess: when the photos do not show it, say "unknown" and "low"."""


def ask(model: dict, text: str, photos: list[Path]) -> dict:
    """The model's answer to TEXT and PHOTOS, as the JSON object it was asked for. MODEL: url (up to ".../v1"),
    name, key (may be empty)."""
    shown = [{"type": "image_url", "image_url": {"url": "data:image/jpeg;base64," + base64.b64encode(p.read_bytes()).decode()}}
             for p in photos]
    body = {"model": model["name"], "temperature": 0, "response_format": {"type": "json_object"},
            "messages": [{"role": "user", "content": [{"type": "text", "text": text}, *shown]}]}
    req = urllib.request.Request(model["url"].rstrip("/") + "/chat/completions", json.dumps(body).encode(),
                                 {"Content-Type": "application/json", **({"Authorization": f"Bearer {model['key']}"} if model.get("key") else {})})
    with urllib.request.urlopen(req, timeout=model.get("wait_s", 300)) as r:
        said = json.loads(r.read())["choices"][0]["message"]["content"]
    return json.loads(said[said.index("{"):said.rindex("}") + 1])


def sound(said: dict, allowed: list[str]) -> dict | None:
    """What the model said, as a judgment's fields, or nothing when it is not one (a word nobody gave it, no word)."""
    what = said.get("what")
    what = [what] if isinstance(what, str) else what
    if not isinstance(what, list) or not what or any(w not in allowed for w in what):
        return None
    return {"what": list(dict.fromkeys(what)), "sure": said.get("sure") if said.get("sure") in SURE else "low",
            **({"split": True} if said.get("split") is True and len(set(what)) > 1 else {}), "note": str(said.get("note", ""))[:300]}


def things(site: Path) -> dict:
    """Every thing of the site a judgment may be of, by its id: what was measured of it."""
    found = json.loads((site / "candidates.json").read_text(encoding="utf-8"))
    tops = json.loads((site / "surfaces.json").read_text(encoding="utf-8"))["surfaces"] if (site / "surfaces.json").exists() else []
    return {t["id"]: t for t in [*found["candidates"], *found["walls"], *tops]}


def on_it(t: dict) -> list[float]:
    """A place on the thing: the middle of the cell of it nearest its own middle."""
    return list(min(t["cell_middles"], key=lambda xy: math.hypot(xy[0] - t["x"], xy[1] - t["y"])))


def words_for(tid: str) -> list[str]:
    """The words a thing may be called, by which kind of thing it is (a candidate, a stretch of wall, a top)."""
    return {"c": [*FURNITURE, "fixture", "column", "unknown"], "w": [*BUILDING, "cabinet", "shelf", "unknown"],
            "t": ["table", "desk", "fixture", "unknown"]}[tid[0]]


def measured_of(t: dict) -> str:
    return f"{t['length']:.2f} m long, {t['width']:.2f} m wide" + (f", {t['height_m']:.2f} m above the floor" if "height_m" in t else "")


def waiting(site: Path) -> list[dict]:
    """The things of the site that have photos and no judgment yet (in its judgments.json): for whoever judges one
    at a time (an assistant by the MCP tools, a person)."""
    views = json.loads((site / "views.json").read_text(encoding="utf-8"))["views"]
    known = things(site)
    have = site / "judgments.json"
    judged = _by_thing(json.loads(have.read_text(encoding="utf-8"))["candidates"], known, 0.15) if have.exists() else {}
    return [{"id": tid, "is": OF[tid[0]], "measured": measured_of(known[tid]), "at": on_it(known[tid]), "photos": len(photos),
             "words": words_for(tid)} for tid, photos in views.items() if photos and tid in known and tid not in judged]


def put(site: Path, tid: str, said: dict, by: str) -> dict:
    """One judgment written into the site's judgments.json, if it is one (docs/JUDGMENTS.md): of a thing the site
    has, in the words that kind of thing may be called. A judgment already there of the same thing is replaced."""
    known = things(site)
    if tid not in known:
        raise ValueError(f"the site has no thing {tid!r}")
    got = sound(said, words_for(tid))
    if got is None:
        raise ValueError(f"not a judgment of {tid}: 'what' is to be one or several of {', '.join(words_for(tid))}")
    have = site / "judgments.json"
    all_ = json.loads(have.read_text(encoding="utf-8")) if have.exists() else {"by": by, "candidates": {}}
    old = _by_thing(all_["candidates"], known, 0.15).get(tid)  # by where it stands: its key may be of an earlier build
    all_["candidates"] = {k: j for k, j in all_["candidates"].items() if j is not old}
    all_["candidates"][tid] = {**got, "at": on_it(known[tid])}
    have.write_text(json.dumps(all_, ensure_ascii=False, indent=1), encoding="utf-8")
    return all_["candidates"][tid]


def _all(site: Path, by: str) -> dict:
    have = site / "judgments.json"
    return json.loads(have.read_text(encoding="utf-8")) if have.exists() else {"by": by, "candidates": {}}


def put_part(site: Path, name: str, said: dict, by: str) -> dict:
    """A part told from the rest of a thing (docs/JUDGMENTS.md 5, 6), written if it is one: NAME ("p_..."), one
    word in "what", "at" on something that stands, "within_m" (a number, or two: along x, along y); a door with
    its hinge, width, how it lies open and closed and how it was found."""
    from . import candidates
    found = json.loads((site / "candidates.json").read_text(encoding="utf-8"))
    if not name.startswith("p_"):
        raise ValueError("a part's name begins with p_")
    what = said.get("what")
    what = [what] if isinstance(what, str) else what
    if not isinstance(what, list) or len(what) != 1 or what[0] not in [*FURNITURE, *BUILDING, "door"]:
        raise ValueError(f"a part is one thing: 'what' is one of {', '.join([*FURNITURE, *BUILDING, 'door'])}")
    at, within = said.get("at"), said.get("within_m")
    ok_within = isinstance(within, (int, float)) or (isinstance(within, list) and len(within) == 2)
    if not (isinstance(at, list) and len(at) == 2) or not ok_within:
        raise ValueError("'at' is a point [x, y] on the part; 'within_m' how far round it reaches (one number, or [along x, along y])")
    got = candidates.part({"at": at, "within_m": within}, [*found["candidates"], *found["walls"]], 0.05)
    if got is None:
        raise ValueError(f"nothing stands within {candidates.PART_ON_M} m of {at}: 'at' has to be on the thing the part is of")
    j = {"what": what, "part": True, "sure": said.get("sure") if said.get("sure") in SURE else "low", "note": str(said.get("note", ""))[:400],
         "at": [float(v) for v in at], "within_m": within}
    if what[0] == "door":
        d = said.get("door") or {}
        lacking = [k for k in ("hinge", "width_m", "open_yaw", "closed_yaw") if k not in d]
        if lacking or d.get("found") not in ("open", "closed"):
            raise ValueError(f"a door says its hinge [x, y], width_m, open_yaw, closed_yaw (radians, the way from hinge to latch) and "
                             f"found ('open' or 'closed'); lacking: {', '.join(lacking) or 'found'}")
        j["door"] = {"hinge": [float(v) for v in d["hinge"]], "width_m": float(d["width_m"]), "open_yaw": float(d["open_yaw"]),
                     "closed_yaw": float(d["closed_yaw"]), "found": d["found"], **({"made_of": str(d["made_of"])} if d.get("made_of") else {})}
    all_ = _all(site, by)
    all_["candidates"][name] = j
    (site / "judgments.json").write_text(json.dumps(all_, ensure_ascii=False, indent=1), encoding="utf-8")
    return {**j, "cells": got["cells"], "of": got["of"]}


def put_stools(site: Path, tid: str, stools_at: list, by: str) -> dict:
    """Where each stool of a blob stands (docs/JUDGMENTS.md 4), added to the judgment of that blob, which has to
    say "stool" already."""
    known = things(site)
    all_ = _all(site, by)
    j = _by_thing(all_["candidates"], known, 0.15).get(tid)
    if j is None or "stool" not in j["what"]:
        raise ValueError(f"{tid} is not judged to hold stools yet: judge it first, with 'stool' in what")
    if not stools_at or any(not (isinstance(p, list) and len(p) == 2) for p in stools_at):
        raise ValueError("stools_at is a list of [x, y], one for each stool")
    t = known[tid]
    far = [p for p in stools_at if min(math.hypot(p[0] - x, p[1] - y) for x, y in t["cell_middles"]) > 0.5]
    if far:
        raise ValueError(f"no cell of {tid} is within 0.5 m of {far}: a stool is marked where its legs were found")
    j["stools_at"] = [[float(v) for v in p] for p in stools_at]
    j["split"] = True
    (site / "judgments.json").write_text(json.dumps(all_, ensure_ascii=False, indent=1), encoding="utf-8")
    return j


def map_around(site: Path, x: float, y: float, half_m: float = 2.0, scale: int = 16) -> bytes:
    """The site's map round a place as a picture (PNG): what stands is dark, the floor white, what nobody saw grey;
    a line every half metre with its x or y written on it, so that a place can be read off in metres."""
    import io

    import yaml
    from PIL import Image, ImageDraw, ImageFont
    pgm = np.array(Image.open(site / "nav" / "map.pgm"))
    meta = yaml.safe_load((site / "nav" / "map.yaml").read_text(encoding="utf-8"))
    res, (ox, oy, _), h = float(meta["resolution"]), meta["origin"], pgm.shape[0]
    font = ImageFont.load_default(size=scale)
    n = int(round(2 * half_m / res))
    c0, r0 = int(math.floor((x - half_m - ox) / res)), h - 1 - int(math.floor((y + half_m - oy) / res))
    crop = np.full((n, n), 205, np.uint8)
    rows, cols = np.arange(r0, r0 + n), np.arange(c0, c0 + n)
    ok_r, ok_c = (rows >= 0) & (rows < h), (cols >= 0) & (cols < pgm.shape[1])
    crop[np.ix_(ok_r, ok_c)] = pgm[np.ix_(rows[ok_r], cols[ok_c])]
    shade = np.where(crop == 0, 40, np.where(crop == 254, 255, 190)).astype(np.uint8)
    im = Image.fromarray(shade).convert("RGB").resize((n * scale, n * scale), Image.NEAREST)
    d = ImageDraw.Draw(im)
    x_left, y_top = ox + c0 * res, oy + (h - r0) * res
    for v in np.arange(math.ceil(x_left / 0.5) * 0.5, x_left + 2 * half_m, 0.5):
        px = (v - x_left) / res * scale
        d.line([px, 0, px, im.height], fill=(120, 170, 255))
        d.text((px + 2, 2), f"x {v:g}", fill=(0, 60, 200), font=font)
    for v in np.arange(math.ceil((y_top - 2 * half_m) / 0.5) * 0.5, y_top, 0.5):
        py = (y_top - v) / res * scale
        d.line([0, py, im.width, py], fill=(255, 170, 120))
        d.text((2, py + 2), f"y {v:g}", fill=(200, 60, 0), font=font)
    out = io.BytesIO()
    im.save(out, "PNG")
    return out.getvalue()


def judge(site: Path, model: dict, out: Path, only: list[str] = (), said=print) -> dict:
    """Judgments of all that has photos, written to OUT as they come (never over a file that is there, judgments a
    person approved are not a model's to replace; but what this same model left unfinished there is gone on with)."""
    by, judged = f"{model['name']}, from views/", {}
    if out.exists():
        before = json.loads(out.read_text(encoding="utf-8"))
        if not before.get("unfinished") or before.get("by") != by:
            raise SystemExit(f"{out} is there already: name another file, or move it away")
        judged = before["candidates"]
    views = json.loads((site / "views.json").read_text(encoding="utf-8"))["views"]
    known, failed = things(site), []
    keep = lambda **more: out.write_text(json.dumps({"by": by, **more, "candidates": judged}, ensure_ascii=False, indent=1), encoding="utf-8")
    for tid, photos in views.items():
        if not photos or tid not in known or (only and tid not in only) or tid in judged:
            continue
        t = known[tid]
        allowed, measured = words_for(tid), measured_of(t)
        text = ASKED.format(of=OF[tid[0]], measured=measured, words="\n".join(f"  {w}: {WORDS[w]}" for w in allowed))
        try:
            got = sound(ask(model, text, [site / p["file"] for p in photos]), allowed)
        except (OSError, ValueError, KeyError) as e:  # no answer, or none that is JSON
            got, e = None, e
        if got is None:
            failed.append(tid)
            said(f"{tid}: no judgment")
            continue
        judged[tid] = {**got, "at": on_it(t)}
        keep(unfinished=True)
        said(f"{tid}: {got['what']} {got['sure']}")
    if (site / "surfaces.json").exists() and json.loads((site / "surfaces.json").read_text(encoding="utf-8")).get("seats") and not only:
        judged.setdefault("seats", {"what": ["chair"], "sure": "low", "note": "taken to be chairs, as what the depth cloud finds at a "
                                    "seat's height mostly is; not judged from a photo"})
    keep()
    return {"judged": len(judged), "no_judgment": failed, "written": str(out)}


def _by_thing(judged: dict, known: dict, within: float) -> dict:
    """Judgments by the id of the thing each is of now (by its place, as the pieces are worked out: inventory)."""
    out = {}
    for key, j in judged.items():
        if j.get("part") or "at" not in j:
            continue
        near = [(min(math.hypot(x - j["at"][0], y - j["at"][1]) for x, y in t["cell_middles"]), tid)
                for tid, t in known.items() if tid[0] == key[0] and t["cell_middles"]]
        if near and min(near)[0] <= within:
            out[min(near)[1]] = j
    return out


def marks(site: Path, model_said: Path, approved: Path | None = None, within: float = 0.15,
          kept_apart: tuple[float, float, float, float] | None = None) -> dict:
    """How many of the things a person judged (APPROVED: the site's own judgments.json) the model told alike, of
    those that have photos and stand inside the area asked the full grade of. "alike": the same words; "main": the
    same first word; "kind": both of the building, or both furniture; beside them what the plain guess would score
    (a top a table, a stretch of wall a wall, a blob unknown), and each by the word the person wrote. KEPT_APART (x0, y0, x1, y1): a part of the
    site nobody tunes the asking on; its marks are given apart from the rest's."""
    answers = json.loads((approved or site / "judgments.json").read_text(encoding="utf-8"))
    known, area = things(site), answers.get("area")
    shown = {tid for tid, photos in json.loads((site / "views.json").read_text(encoding="utf-8"))["views"].items() if photos}
    right = _by_thing(answers["candidates"], known, within)
    told = _by_thing(json.loads(model_said.read_text(encoding="utf-8"))["candidates"], known, within)
    rows, of = [], lambda w: "building" if w in structure.DRAWN else "furniture"
    plain = {"t": ["table"], "w": ["wall"], "c": ["unknown"]}  # what a thing is taken for with nobody judging
    inside = lambda t, box: box[0] <= t["x"] <= box[2] and box[1] <= t["y"] <= box[3]
    for tid, a in right.items():
        t = known[tid]
        if tid not in shown or (area and not inside(t, area)):
            continue  # nobody is marked on what no photo shows
        m = told.get(tid)
        rows.append({"id": tid, "approved": a["what"], "model": m and m["what"], "alike": bool(m) and set(m["what"]) == set(a["what"]),
                     "main": bool(m) and m["what"][0] == a["what"][0], "kind": bool(m) and of(m["what"][0]) == of(a["what"][0]),
                     "kept_apart": bool(kept_apart) and inside(t, kept_apart), "plain": set(plain[tid[0]]) == set(a["what"])})

    def told_of(mine: list[dict]) -> dict:
        share = lambda k: round(sum(r[k] for r in mine) / max(len(mine), 1), 3)
        return {"things": len(mine), "not_judged": sum(r["model"] is None for r in mine), "alike": share("alike"), "main": share("main"), "kind": share("kind")}
    out = {**told_of(rows), "by": {f: told_of([r for r in rows if r["id"][0] == f]) for f in ("c", "w", "t") if any(r["id"][0] == f for r in rows)}}
    # a model is worth what it tells beyond the plain guess: a top a table, a stretch of wall a wall, a blob unknown
    out["alike_with_nobody_judging"] = round(sum(r["plain"] for r in rows) / max(len(rows), 1), 3)
    words = sorted({r["approved"][0] for r in rows})
    out["by_word"] = {w: {"things": sum(r["approved"][0] == w for r in rows), "alike": sum(r["alike"] for r in rows if r["approved"][0] == w),
                          "with_nobody_judging": sum(r["plain"] for r in rows if r["approved"][0] == w)} for w in words}
    if kept_apart:
        out["kept_apart"], out["tuned_on"] = told_of([r for r in rows if r["kept_apart"]]), told_of([r for r in rows if not r["kept_apart"]])
    return {**out, "apart": [r for r in rows if not r["alike"]]}
