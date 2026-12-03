# The judgment file (judgments.json)

[繁體中文](JUDGMENTS.zh-TW.md)

The program can cut "something stands here" out of the lidar, but whether it is a chair, a table's leg or a wall
is told from photos. What is told is written in the site folder's `judgments.json`. Whoever judges writes the
same file, and there are three ways:

| Way | How | For |
|---|---|---|
| `python -m site_twin judge SITE OUT` | The program sends the photos to a vision model itself (`SITE_TWIN_MODEL_URL`, `SITE_TWIN_MODEL`) | One command to the end; it is what `build` uses |
| MCP tools: `python -m site_twin.mcp_server SITE` | An assistant calls `waiting`, `photos_of`, `judged`, one thing at a time (`pip install 'site-twin[mcp]'`) | An assistant that reads pictures itself and talks things over as it goes |
| The skill in `skills/site-twin-judge/` | How to look, for an assistant: glass from wall, doors, stools | With either of the above, or an assistant reading and writing the files |

`judge` tells only *what each thing is*: one question a thing, to a model that answers in one go. A part told
from the rest of a thing, a door, and where each stool stands (sections 4–6) take looking at several photos and
the map together; an assistant does that with the MCP tools (`map_around`, `judged_part`, `stools_at`), or a
person writes them.

A word that is not allowed is refused, not written. `python -m site_twin judge-test SITE JUDGMENTS` marks a
model's judgments against those a person approved.

The photos are in `views/` (picked by `python -m site_twin views`, people masked). Each thing's id and place are
in `candidates.json` and on `candidates.png`.

## 1. The file

```json
{
  "judged": "2026-11-20",
  "by": "who judged, from which photos",
  "area": [-2.0, 6.3, 9.4, 24.2],
  "area_note": "why only this area",
  "candidates": { "c046": { ... }, "w012": { ... }, "seats": { ... } }
}
```

| Field | Meaning |
|---|---|
| `judged`, `by` | A record for people; printed in the report |
| `area` | The part asked the full grade of: least x, least y, most x, most y (metres, the map's frame). What is outside stays in the structure. Without it, the whole map |
| `candidates` | A judgment each; how keys are written is in section 2 |

## 2. What a judgment is of

A key's first letter says which kind of thing it judges:

| Key | Judges | Listed in |
|---|---|---|
| `c…` | a candidate: a blob the lidar found near the floor, clear of the walls | `candidates.json`, `candidates` |
| `w…` | a stretch of wall | `candidates.json`, `walls` |
| `t…` | a table top: found by the depth cloud at table height | `surfaces.json` |
| `seats` | every seat the cloud found, in one judgment | `surfaces.json` |
| `p_…` | a part of a candidate or of a stretch of wall; name it as you like, and write `"part": true` | section 5 |

Ids are given anew each time a site is built. So every judgment also says `at`: a point on the thing (x, y). The
program finds by the place which thing it is now; one of the thing's cells has to be within 15 cm. Only `seats`
has no `at`.

## 3. A judgment's fields

| Field | Needed | Meaning |
|---|---|---|
| `what` | yes | A list: the things in this blob. One word if there is one thing |
| `at` | yes (but for `seats`) | A point on the thing |
| `sure` | yes | `high`, `medium`, `low`. For people checking; the program does not read it |
| `note` | yes | One sentence: what was seen, in which photo. If it was not judged from a photo, say so |
| `split` | no | `true`: several things in one blob. The program tries to tell them apart (what is under a top is the table's, what is under a seat is the chair's); what it cannot stays in the structure |
| `look` | no | Which look to wear (a name under `looks/`). Without it, a box, or a top on legs |
| `move` | no | Whether it may be moved; `ok` unless said |

### The words for `what`

Furniture (each made an asset of its own): `chair`, `desk`, `table`, `cabinet`, `shelf`, `stool`, `door`, `unknown`.

Of the building (drawn into the structure, not movable): `wall`, `column`, `glass_wall`, `shut_door`, `fixture`.
A `fixture` is fixed to the floor, a bar for one. A `shut_door` was found shut, with nothing of what is behind it
on the map.

Inside the area use these words. What cannot be told is `unknown`: do not guess.

### Usual cases

```json
"w012": {"what": ["glass_wall"], "sure": "high", "note": "glass partition, black frame", "at": [3.1, 18.95]}
"t_a":  {"what": ["table"], "sure": "high", "note": "long white table", "at": [4.4, 8.8]}
"c046": {"what": ["chair", "table"], "split": true, "sure": "medium",
         "note": "a table leg and two office chairs under the table, one blob to the lidar", "at": [4.452, 8.859]}
"seats": {"what": ["chair"], "sure": "medium", "look": "chair_arms_parts", "note": "every seat is an office chair"}
```

## 4. Several stools in one blob

A lidar finds pairs of legs and cannot say which pairs are one stool. Count them in the photos and by where the
depth cloud has seats, and mark each stool's place in `stools_at`:

```json
"c007": {"what": ["stool", "fixture"], "split": true, "sure": "high", "at": [3.202, 16.409],
         "note": "a bar with six stools on each side",
         "stools_at": [[2.77, 16.91], [3.64, 16.88]],
         "look": ["stool_yellow", "stool_metal"]}
```

`fixture` beside `stool` in `what` says the rest is fixed (the bar). `look` may be a list, in the order of
`stools_at`.

## 5. A part told from the rest

Part of a candidate or of a stretch of wall is something else: a cabinet against a wall taken for wall, a window
sill joined to stools, a door's leaf standing open by the wall.

```json
"p_pedestal_b": {"what": ["cabinet"], "part": true, "sure": "medium",
                 "note": "a three-drawer pedestal at the wall's east end", "at": [8.68, 9.675], "within_m": [0.31, 0.2]}
```

`within_m` is how large the part is: one number, within that far of `at`; two numbers, that far along x and
along y. A part is one thing.

## 6. Doors

A door is a part (`part`) with a `door` as well:

```json
"p_door_b": {"what": ["door"], "part": true, "sure": "medium", "at": [1.17, 6.9], "within_m": [0.42, 0.045],
             "note": "the glass door at the partition's south end, found open",
             "door": {"hinge": [0.8, 6.89], "width_m": 0.74, "open_yaw": 0.0, "closed_yaw": 1.5708,
                      "found": "open", "made_of": "glass"}}
```

| Field | Meaning |
|---|---|
| `hinge` | where its hinge is |
| `width_m` | how wide the leaf is |
| `open_yaw`, `closed_yaw` | which way the leaf points from its hinge, open and closed (radians, the map's frame) |
| `found` | `open` or `closed`: how it was when captured |
| `made_of` | its material, `glass` for one; wood unless said |

Without all of the first five the door is not made: it stays in the structure and the report says why.

## 7. What is not judged

What has no judgment, what no photo shows, and what was marked `split` and could not be told apart stays in the
structure as an obstacle that does not move. The scene still navigates; that thing is just not a piece of its own.
The report lists each under "still in the structure", with the reason.

## 8. How well models judge

The office has 70 judgments a person approved: 47 stretches of wall, 11 candidates, 3 table tops, 8 parts, 1 for
the seats. `judge-test` marks a model on those that have photos and stand in the area (39). *Alike*: the same
words. *Pieces found again*: the pieces that come out when the model's words stand in for the person's (the parts,
doors and stools' places kept as the person wrote them), of the 43 approved.

| Who judges | Where it runs | Alike | Glass walls told (of 7) | Walls told (of 18) | Pieces found again, with the person's parts | Pieces found again, alone | A thing takes |
|---|---|---|---|---|---|---|---|
| nobody (a top is a table, a stretch of wall a wall, a blob unknown) | — | 51% | 0 | 18 | 30 of 43 | 26 of 43 | — |
| qwen3-vl:4b | own machine (Ollama) | 33% | 1 | 9 | 42 of 43 | 26 of 43 | about 60 s; no answer for 22 of 80 |
| gemma4:12b | own machine (Ollama, a 12 GB card) | 49% | 4 | 12 | 42 of 43 | 26 of 43 | about 30 s; no answer for 3 of 80 |
| gemma4:31b | own machine (Ollama, the same 12 GB card, which it does not fit: slow) | 28% | 1 | 7 | 40 of 43 | 24 of 43 | about 3 min; no answer for 33 of 80 |
| Claude Opus 5.5 | hosted (signed in through Claude Code, by the project's MCP tools) | 74% | 3 | 18 | 40 of 43 | 39 of 43 (and 12 pieces too many, 8 of them stools) | about 10 min for all 80; an answer for every one |

*With the person's parts*: the model's words stand in for the person's, and the eight parts, the doors and the
stools' places stay as the person wrote them. *Alone*: nothing of the person's but the area.

What this says, plainly:

- **Word for word, these small models do not beat judging nothing.** Calling every stretch of wall a wall is right
  18 times of 18; the models find some of the glass (4 of 7, 1 of 7) and pay for it by calling real walls glass.
- **Alone, a model adds no piece.** 26 of 43 come out with or without one: the chairs from the seats and the
  tables from the tops, which the program finds by itself. The 17 missing are the 12 stools, the 3 doors, a cabinet
  against a wall and a desk: all of them things `judge` does not write yet.
- **Where a model does help is beside a person**: once the person has marked where the stools stand, the model's
  "stools" for that blob is what lets them be made (42 against 30).

So the full grade today still rests on an assistant or a person for the parts, doors and stools; `judge` with a
small local model saves little. A larger model is being marked; a hosted one has not been tried.

Nothing here was tuned on these marks.
