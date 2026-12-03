"""An office chair's look (told into parts: tools/look_parts.py) cut into the bodies it moves as, with the joints
between them: five casters that swivel and roll, a seat that turns and goes up and down on the column, a back that
tilts against a spring, an arm each side that goes up and down.

  python tools/chair_bodies.py LOOK_DIR NAME

Reads LOOK_DIR/NAME.npz (points, faces, uvs, part) and writes beside it NAME_bodies.npz (body: which body each face
is of) and NAME_bodies.json (the bodies: mass and what each collides as; the joints: kind, the two bodies, where,
along or about which axis, how far, and the spring that holds it), for site_twin.articulated to make into USD.

The model is one mesh, generated from a photo: a face is of a body by where it is. Where two bodies were cut apart each
is closed with a fan of faces from the middle of the opening. What collides is boxes and balls by the model's own measures, not its
mesh. The numbers of this make of chair (where the arms' posts stand, how high the seat's cloth ends) are below.
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

look, name = Path(sys.argv[1]), sys.argv[2]
z = np.load(look / f"{name}.npz")
P, F, part, PARTS = z["points"].astype(float), z["faces"], z["part"], list(z["parts"])
mid = P[F].mean(axis=1)
of = {p: part == k for k, p in enumerate(PARTS)}

CASTER_TOP_M, BASE_TOP_M = 0.10, 0.25  # casters lie below the first; the star and the column's foot below the second
ARMS_M, PADS_M, PAD_LOW_M, POST_LOW_M, POST_AHEAD_M = 0.24, 0.17, 0.55, 0.40, 0.15  # the arms: their posts' and pads' places
BACK_AT_M, BACK_LOW_M = 0.15, 0.50  # the back: what is white or mesh this far behind the column, or above the seat
BACK_BANDS = 4  # the back collides as this many boxes, one above the other
PIVOT = (0.16, 0.42)  # the back tilts about a line across the chair here (x, z)
WHEEL_R, TRAIL_M = 0.028, 0.027  # a caster's wheel, and how far behind its stem the wheel touches the floor
KG = {"base": 3.0, "caster": 0.06, "wheel": 0.06, "lift": 0.3, "seat": 6.0, "back": 2.6, "arm": 0.7}  # 14 kg in all

# the column: where the chromed parts between the star and the seat are
col = of["chrome"] & (mid[:, 2] > 0.14) & (mid[:, 2] < BASE_TOP_M)
cx, cy = (float(v) for v in np.median(mid[col, :2], axis=0))
side = mid[:, 1] - cy
low = mid[:, 2] < CASTER_TOP_M
turn = np.degrees(np.arctan2(mid[:, 1] - cy, mid[:, 0] - cx)) % 360
caster = of["black"] & low
# five casters round the column: the five directions most of their faces lie in
count, _ = np.histogram(turn[caster], bins=72, range=(0, 360))
smooth = np.convolve(np.r_[count[-3:], count, count[:3]], np.ones(5), "same")[3:-3]
peaks = []
for k in np.argsort(-smooth):
    if all(min(abs(k - q), 72 - abs(k - q)) > 8 for q in peaks):
        peaks.append(int(k))
    if len(peaks) == 5:
        break
at = np.array(sorted((k + 0.5) * 5.0 for k in peaks))
nearest = np.abs((turn[:, None] - at[None, :] + 180) % 360 - 180).argmin(axis=1)

body = np.full(len(F), -1)
NAMES = ["base", "seat", "back", "arm_l", "arm_r"] + [f"caster_{k}" for k in range(5)]
ix = {n: k for k, n in enumerate(NAMES)}
arm = (of["black"] & (mid[:, 2] > PAD_LOW_M) & (np.abs(side) > PADS_M)) | \
      (of["white"] & (np.abs(side) > ARMS_M) & (mid[:, 0] < cx + POST_AHEAD_M) & (mid[:, 2] > POST_LOW_M))
back = (of["white"] | of["mesh"]) & ~arm & ((mid[:, 0] > cx + BACK_AT_M) | (mid[:, 2] > BACK_LOW_M))
body[:] = ix["seat"]
body[(mid[:, 2] < BASE_TOP_M) & ~caster] = ix["base"]
body[back] = ix["back"]
body[arm & (side > 0)], body[arm & (side <= 0)] = ix["arm_l"], ix["arm_r"]
for k in range(5):
    body[caster & (nearest == k)] = ix[f"caster_{k}"]
# a face takes the body most of the faces it shares a corner with are of: a cut runs clean
for _ in range(2):
    votes = np.zeros((len(P), len(NAMES)), np.int32)
    for c in range(3):
        np.add.at(votes, (F[:, c], body), 1)
    body = (votes[F[:, 0]] + votes[F[:, 1]] + votes[F[:, 2]]).argmax(axis=1)


def box(which: np.ndarray, pad: float = 0.0) -> list[float]:
    """The box round a body's faces (their corners' 2nd to 98th hundredth): x0, y0, z0, x1, y1, z1."""
    pts = P[F[which]].reshape(-1, 3)
    lo, hi = np.percentile(pts, 2, axis=0) - pad, np.percentile(pts, 98, axis=0) + pad
    return [round(float(v), 4) for v in (*lo, *hi)]


bodies, joints = {}, []
spoke_r = float(np.percentile(np.hypot(mid[caster, 0] - cx, mid[caster, 1] - cy), 50)) - TRAIL_M  # where the stems stand
spokes = []
for k, a in enumerate(np.radians(at)):  # a spoke a caster: a bar from the hub out to its stem
    spokes.append({"bar": [cx, cy, 0.095, cx + spoke_r * math.cos(a), cy + spoke_r * math.sin(a), 0.095], "thick": [0.04, 0.04]})
bodies["base"] = {"kg": KG["base"], "collides": spokes + [{"box": [cx - 0.04, cy - 0.04, 0.08, cx + 0.04, cy + 0.04, BASE_TOP_M]}]}
bodies["lift"] = {"kg": KG["lift"], "collides": []}  # the column's piston: nothing of the model, it carries the seat
bodies["seat"] = {"kg": KG["seat"], "collides": [{"box": box((body == ix["seat"]) & of["seat"])}]}
# the back leans: a box round all of it would be as deep as it leans, and stand in the table the chair is pushed
# under. A box for each band of its height instead, each as deep as the back is there
bands = np.linspace(0.55, float(np.percentile(mid[body == ix["back"], 2], 99.5)), BACK_BANDS + 1)
bodies["back"] = {"kg": KG["back"], "collides": [{"box": box((body == ix["back"]) & (mid[:, 2] >= a) & (mid[:, 2] < b))}
                                                 for a, b in zip(bands[:-1], bands[1:])]}
for s in ("l", "r"):
    mine = body == ix[f"arm_{s}"]
    pad_top = float(np.percentile(mid[mine & of["black"], 2], 98))  # the post ends under its pad (what is white higher up is the back's frame, cut to the arm)
    bodies[f"arm_{s}"] = {"kg": KG["arm"], "collides": [{"box": box(mine & of["black"])}, {"box": box(mine & of["white"] & (mid[:, 2] < pad_top))}]}
    joints.append({"name": f"arm_{s}_height", "kind": "slide", "of": ["seat", f"arm_{s}"], "at": [cx, cy, 0.5], "axis": [0, 0, 1],
                   "from": 0.0, "to": 0.07, "holds": {"at": 0.0, "stiff": 4000.0, "damp": 200.0}})
joints.append({"name": "seat_height", "kind": "slide", "of": ["base", "lift"], "at": [cx, cy, 0.3], "axis": [0, 0, 1],
               "from": -0.02, "to": 0.10, "holds": {"at": 0.0, "stiff": 40000.0, "damp": 2000.0}})
joints.append({"name": "seat_turn", "kind": "turn", "of": ["lift", "seat"], "at": [cx, cy, 0.3], "axis": [0, 0, 1],
               "holds": {"damp": 0.2}})
joints.append({"name": "back_tilt", "kind": "turn", "of": ["seat", "back"], "at": [cx + PIVOT[0], cy, PIVOT[1]], "axis": [0, 1, 0],
               "from": 0.0, "to": 20.0, "holds": {"at": 0.0, "stiff": 60.0, "damp": 6.0}})
for k, a in enumerate(np.radians(at)):
    stem = [cx + spoke_r * math.cos(a), cy + spoke_r * math.sin(a)]
    wheel = [cx + (spoke_r + TRAIL_M) * math.cos(a), cy + (spoke_r + TRAIL_M) * math.sin(a), WHEEL_R]
    # the fork: it is seen, its wheel is what rolls. "at": the body's own middle, so that how far it has gone is
    # told of it and not of a point it swings about; "turns_freely": turning is what it does, no sign of a fall
    bodies[f"caster_{k}"] = {"kg": KG["caster"], "collides": [], "at": [*stem, 0.07], "turns_freely": True}
    bodies[f"wheel_{k}"] = {"kg": KG["wheel"], "collides": [{"ball": [*wheel, WHEEL_R]}], "at": wheel, "turns_freely": True}
    joints.append({"name": f"caster_{k}_swivel", "kind": "turn", "of": ["base", f"caster_{k}"], "at": [*stem, 0.07], "axis": [0, 0, 1],
                   "holds": {"damp": 0.002}})
    joints.append({"name": f"wheel_{k}_roll", "kind": "turn", "of": [f"caster_{k}", f"wheel_{k}"], "at": wheel,
                   "axis": [-math.sin(a), math.cos(a), 0.0], "holds": {"damp": 0.0005}})
# where two bodies were cut apart each is left open: closed with a fan of faces from the middle of each opening
weld = np.unique(np.round(P / 1e-4).astype(np.int64), axis=0, return_inverse=True)[1].reshape(-1)  # points at one place are one
W = weld[F]
across = {}  # an edge (its two points, welded): the faces it is of
for f in range(len(F)):
    for c in range(3):
        a, b = int(W[f, c]), int(W[f, (c + 1) % 3])
        across.setdefault((min(a, b), max(a, b)), []).append((f, c))
cuts = {}  # body: the edges it was cut along, each as its own face runs it (first point, second point, the face)
for faces in across.values():
    if len(faces) == 2 and body[faces[0][0]] != body[faces[1][0]]:
        for f, c in faces:
            cuts.setdefault(int(body[f]), []).append((int(F[f, c]), int(F[f, (c + 1) % 3]), f))
cap_points, cap_faces, cap_body, cap_part = [], [], [], []
for b, edges in cuts.items():
    group = {}  # the openings: edges that share a point are of one

    def top(v):
        while group.setdefault(v, v) != v:
            group[v] = group[group[v]]
            v = group[v]
        return v
    for a, c, _ in edges:
        group[top(int(weld[a]))] = top(int(weld[c]))
    openings = {}
    for e in edges:
        openings.setdefault(top(int(weld[e[0]])), []).append(e)
    for es in openings.values():
        if len(es) < 3:
            continue
        middle = len(P) + len(cap_points)
        cap_points.append(P[[a for a, _, _ in es]].mean(axis=0))
        stuff = np.bincount(part[[f for _, _, f in es]]).argmax()  # of the material most of its rim is of
        for a, c, _ in es:  # each face of the fan runs its edge the other way from the face beside it: it looks outwards
            cap_faces.append((c, a, middle))
            cap_body.append(b)
            cap_part.append(stuff)
np.savez_compressed(look / f"{name}_bodies.npz", body=body.astype(np.int8), bodies=np.array(NAMES),
                    cap_points=np.array(cap_points, np.float32).reshape(-1, 3), cap_faces=np.array(cap_faces, np.int32).reshape(-1, 3),
                    cap_body=np.array(cap_body, np.int8), cap_part=np.array(cap_part, np.int8))
print("openings closed", len(cap_points), "with", len(cap_faces), "faces")
(look / f"{name}_bodies.json").write_text(json.dumps({"root": "base", "bodies": bodies, "joints": joints}, indent=1))
print("column at", round(cx, 3), round(cy, 3), "casters at", at.tolist(), "stems", round(spoke_r, 3), "m out")
print({n: int((body == k).sum()) for k, n in enumerate(NAMES)}, "kg", round(sum(b["kg"] for b in bodies.values()), 2))
