---
name: site-twin-judge
description: Judge what each thing in a site-twin site is from the robot's photos and write judgments.json, so the site can be built to the full grade. Use when a site-twin build stops with "what each thing is" wanting, or when asked to judge, re-judge or check a site's candidates, walls, table tops, doors or stools.
---

# Judging a site's things

site-twin cuts what a robot's lidar found into things (blobs on the floor, stretches of wall, table tops) but cannot
say what each is. You look at the photos and say. What you write is `SITE/judgments.json`; its format is
`docs/JUDGMENTS.md` in the site-twin repository. Read that first: this skill is how to judge, that file is how to write it.

## What you are given

- `SITE/views/<id>-1.jpg` … `-3.jpg`: up to three photos of each thing, from different sides. People are already
  masked. The thing's footprint is drawn as a magenta outline on the floor.
- `SITE/candidates.png`: the map with every thing's id on it. `SITE/candidates.json`, `SITE/surfaces.json`: their
  places and sizes.
- With the MCP server (`python -m site_twin.mcp_server SITE`): `waiting()`, `photos_of(id)`, `judged(...)` do the
  listing, showing and writing for you, one thing at a time, and refuse a judgment that is not one.
  `map_around(x, y)` shows the map with metres written on it; `judged_part(...)` writes a part or a door,
  `stools_at(id, places)` where each stool stands. Read every place off the map: do not estimate one from a photo.

Never ask for, open or copy the robot's raw photos: only `views/` has been masked.

## How to look

The camera is about 10 cm above the floor. Everything is seen from below: a table is its legs and the underside of
its top, a chair is its star base and casters, a cabinet is a plain face down to the floor.

1. Find the magenta outline first. Judge what stands inside it, not what fills the photo.
2. Look at all the photos of the thing before deciding. One photo often shows only what stands in front of it.
3. Check the size measured against what you think it is: a 0.2 m blob is a leg or a caster, not a cabinet.
4. When the photos do not show it (too dark, hidden, outline off the frame), say `unknown` and `low`. A wrong
   judgment builds a wrong piece; `unknown` only leaves the thing in the structure, where it still stops a robot.

## Telling things apart

- **Several things in one outline.** The lidar joins what stands close: a table's leg and the chairs under it, a bar
  and its stools. List them all in `what` and set `split`. Do not pick the largest and drop the rest.
- **Wall or glass.** Glass shows what is behind it, reflections of the robot's lamp, and usually a dark frame. A
  solid sill under a window is `wall`. When a stretch is glass above and solid below, judge it by what stands at
  the height a robot's lidar and body meet: the lower part.
- **Wall or furniture against it.** A cabinet, shelf or pedestal standing against a wall is taken for wall by the
  lidar. Say what it is; if only a part of the stretch is furniture, judge that part apart (`part`, `within_m`).
- **Doors.** A leaf found open stands beside the wall as a thin line of cells. Its hinge is where that line meets
  the wall; its width is the gap in the wall. Give both ways it lies (`open_yaw`, `closed_yaw`) and how it was
  found. A door found shut whose other side is not on the map is `shut_door`: do not guess which way it swings.
- **Stools round a bar.** The lidar finds pairs of legs and cannot say which pairs are one stool. Count the stools
  in a photo taken by day if there is one, and mark where each stands (`stools_at`).
- **Fixed things.** A bar, a counter, a planter fixed to the floor is `fixture`: it stays in the structure.

## Writing it down

- Every judgment has `what`, `sure`, `note` and `at` (a point on the thing; ids change when the site is rebuilt,
  the place does not).
- `note` says what you saw and in which photo, in one sentence. When something is not from a photo (taken to be
  the other side of a wall already judged, say), the note must say so.
- Use only the words `docs/JUDGMENTS.md` lists. Anything else is refused or, worse, built as something it is not.
- Do not write over judgments a person approved. Add to them, or write to another file and say what differs.

## Afterwards

Build on: `python -m site_twin build SOURCE SITE ...` goes on from where it stopped. Then read `SITE/report.html`:
"still in the structure" lists what your judgments left unbuilt and why. Things you were unsure of are for a person
to check; say which they are. The last condition (Geometric Accuracy) is a person's approval and is never yours to give.
