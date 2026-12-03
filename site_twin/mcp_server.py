"""The judging of a site's things as tools an assistant calls (Model Context Protocol): what waits to be judged,
its photos, and the judgment written. For an assistant that reads pictures itself; `site_twin judge` is for a
model asked over its chat interface, and both write the same file (docs/JUDGMENTS.md).

  python -m site_twin.mcp_server SITE_DIR        # over stdio; needs the extra: pip install 'site-twin[mcp]'

The photos are the site's views/: people already masked, the thing's footprint drawn on each.
"""
from __future__ import annotations

import sys
from pathlib import Path

from mcp.server.mcpserver import Image, MCPServer

from . import judge

site = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(".")
server = MCPServer("site-twin", instructions=(
    "Judge what each thing of a site is from its photos. Call waiting() for the things with photos and no judgment, "
    "photos_of(id) to see one (its footprint is the magenta outline; the camera is 10 cm above the floor), then "
    "judged(id, what, sure, note, split). Use only the words waiting() gives for that thing; say 'unknown' and "
    "'low' when the photos do not show it. Never guess. What the lidar could not tell apart is yours to tell: a "
    "part of a thing that is something else (judged_part), a door's leaf with its hinge and swing (judged_part "
    "with door), each stool of a blob (stools_at). map_around(x, y) shows the map with metres written on it."))


@server.tool()
def waiting() -> list[dict]:
    """The things that have photos and no judgment yet: id, what kind of thing, what was measured, the words it may be called."""
    return judge.waiting(site)


@server.tool()
def photos_of(id: str) -> list:
    """The photos a thing is judged from (up to three, from different sides), with what was measured of it."""
    import json
    shots = json.loads((site / "views.json").read_text(encoding="utf-8"))["views"].get(id) or []
    if not shots:
        raise ValueError(f"no photos of {id!r}")
    t = judge.things(site)[id]
    return [f"{id}: {judge.OF[id[0]]}; {judge.measured_of(t)}; it may be called: {', '.join(judge.words_for(id))}",
            *(Image(path=str(site / s["file"])) for s in shots)]


@server.tool()
def judged(id: str, what: list[str], sure: str, note: str, split: bool = False) -> dict:
    """Write the judgment of one thing. what: one word, or several when several things stand in the outline together
    (then split=true). sure: high, medium or low. note: one sentence on what in the photos says so."""
    return judge.put(site, id, {"what": what, "sure": sure, "note": note, "split": split}, "an assistant, by the MCP tools, from views/")


@server.tool()
def map_around(x: float, y: float, half_m: float = 2.0) -> Image:
    """The site's map round (x, y), half_m to each side: dark is what stands, white the floor, grey unseen. A blue
    line every 0.5 m of x and an orange one every 0.5 m of y, each with its value: read places off it in metres.
    Use it to say where a door's hinge is, where each stool stands, or how far a part reaches."""
    return Image(data=judge.map_around(site, x, y, half_m), format="png")


@server.tool()
def judged_part(name: str, what: str, at: list[float], within_m: list[float], sure: str, note: str, door: dict | None = None) -> dict:
    """A part of a thing that is something else than the rest: a cabinet against a wall the lidar took for wall, a
    window sill joined to stools, a door's leaf. name: "p_" and a name of your own. at: a point [x, y] on the part.
    within_m: [along x, along y], how far it reaches from that point. For a door also door = {"hinge": [x, y],
    "width_m": w, "open_yaw": a, "closed_yaw": b, "found": "open" | "closed", "made_of": "glass" (optional)}; the yaws
    are the way from hinge to latch, in radians (0 along +x, 1.5708 along +y)."""
    return judge.put_part(site, name, {"what": what, "at": at, "within_m": within_m if len(within_m) > 1 else within_m[0],
                                       "sure": sure, "note": note, "door": door}, "an assistant, by the MCP tools, from views/")


@server.tool()
def stools_at(id: str, places: list[list[float]]) -> dict:
    """Where each stool of a blob stands, [x, y] each, for a blob already judged to hold stools. A lidar finds pairs
    of legs and cannot say which are one stool: count them in the photos and mark each on the map."""
    return judge.put_stools(site, id, places, "an assistant, by the MCP tools, from views/")


if __name__ == "__main__":
    server.run()
