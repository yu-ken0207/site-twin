"""A generated table or desk (tools/look_from_glb.py: upright, any size, turned any way) made the look of a measured
one: its top put at the height and the size the piece was measured, its long way along the piece's, what was
generated with it and is no part of it left out, and its faces told into parts with a material each.

  python tools/look_table.py RAW_DIR RAW_NAME OUT_DIR NAME LENGTH WIDTH HEIGHT [PANEL_SIDE]

LENGTH, WIDTH: the top's size along x and along y, as the piece has them; HEIGHT: the top's. PANEL_SIDE: -x, +x, -y
or +y, the side its panel is on (the largest upright face under the top), where it has one and that is known.

The top is the level most of the upward faces lie at. What hangs together with it stays; of the other shells only
those that stand on the top stay (a monitor), the rest go (part of a chair that stood by it). Parts: "top" (the
top's own faces), "on_top" (what is above it), "frame" (legs and panels beneath).
"""
import json
import sys
from pathlib import Path

import numpy as np

raw, raw_name, out, name = Path(sys.argv[1]), sys.argv[2], Path(sys.argv[3]), sys.argv[4]
length, width, height = (float(v) for v in sys.argv[5:8])
panel_side = sys.argv[8] if len(sys.argv) > 8 else None
TOP_THICK_M, ON_TOP_M, TEXEL_M = 0.04, 0.035, {"top": 1.2, "on_top": 1.0, "frame": 1.0}
z = np.load(raw / f"{raw_name}.npz")
P, F = z["points"].astype(float), z["faces"]


def faces_of(P, F):
    tri = P[F]
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    area = np.linalg.norm(n, axis=1) / 2
    return tri, n / np.maximum(2 * area[:, None], 1e-12), area, tri.mean(axis=1)


tri, n, area, mid = faces_of(P, F)
up = n[:, 2] > 0.9
level, edges = np.histogram(mid[up, 2], bins=60, range=(0, P[:, 2].max()), weights=area[up])
top_z = float(edges[level.argmax()] + (edges[1] - edges[0]) / 2)
# the shells: points at one place are one, faces that share a point hang together
weld = np.unique(np.round(P / 1e-4).astype(np.int64), axis=0, return_inverse=True)[1].reshape(-1)
W, shell = weld[F], np.arange(weld.max() + 1)
while True:
    low = shell[W].min(axis=1)
    new = shell.copy()
    for c in range(3):
        np.minimum.at(new, W[:, c], low)
    new = new[new]
    if (new == shell).all():
        break
    shell = new
of = shell[W[:, 0]]
ids, count = np.unique(of, return_counts=True)
main = ids[count.argmax()]
keep = np.isin(of, [i for i in ids if i == main or mid[of == i][:, 2].min() > top_z - 0.02])
print("shells", len(ids), "kept", int(sum(1 for i in ids if (keep & (of == i)).any())), "faces left out", int((~keep).sum()))
F = F[keep]
tri, n, area, mid = faces_of(P, F)
on = (n[:, 2] > 0.9) & (np.abs(mid[:, 2] - top_z) < 0.03 * P[:, 2].max())
c = np.average(mid[on, :2], axis=0, weights=area[on])
long = np.linalg.eigh(np.cov((mid[on, :2] - c).T, aweights=area[on]))[1][:, 1]
if (length >= width) != (abs(long[0]) >= abs(long[1])) or True:  # turned so that the top's long way is the piece's
    want = np.array([1.0, 0.0]) if length >= width else np.array([0.0, 1.0])
    a = np.arctan2(want[1], want[0]) - np.arctan2(long[1], long[0])
    R = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
    P = P.copy()
    P[:, :2] = (P[:, :2] - c) @ R.T
tri, n, area, mid = faces_of(P, F)
on = (n[:, 2] > 0.9) & (np.abs(mid[:, 2] - top_z) < 0.03 * P[:, 2].max())
lo, hi = np.percentile(tri[on].reshape(-1, 3)[:, :2], 0.5, axis=0), np.percentile(tri[on].reshape(-1, 3)[:, :2], 99.5, axis=0)
P[:, :2] = (P[:, :2] - (lo + hi) / 2) * (np.array([length, width]) / (hi - lo))  # the top as large as it was measured, its middle at the origin
P[:, 2] *= height / top_z
tri, n, area, mid = faces_of(P, F)
if panel_side:  # the largest upright face under the top is its panel: turned half round if it is on the other side
    axis, sign = "xy".index(panel_side[1]), (1 if panel_side[0] == "+" else -1)
    under = (np.abs(n[:, axis]) > 0.9) & (mid[:, 2] < height - 0.05) & (mid[:, 2] > 0.25 * height)
    side = np.sign(np.average(mid[under, axis], weights=area[under]))
    print("panel found on", "+" if side > 0 else "-", "xy"[axis])
    if side != sign:
        P[:, :2] *= -1
        tri, n, area, mid = faces_of(P, F)
PARTS = ["top", "on_top", "frame"]
# a generated top is not flat: what lay on it is in it as bumps. Up to ON_TOP_M above the height it is still the top
part = np.where(mid[:, 2] > height + ON_TOP_M, 1, np.where(mid[:, 2] > height - TOP_THICK_M, 0, 2))
axis = np.abs(n).argmax(axis=1)
laid = np.empty((len(F), 3, 2))
for a_, (u, v) in enumerate(((1, 2), (0, 2), (0, 1))):
    laid[axis == a_] = tri[axis == a_][:, :, [u, v]]
laid[(part == 0) & (axis == 2)] = tri[(part == 0) & (axis == 2)][:, :, [1, 0] if width > length else [0, 1]]  # the grain runs the top's long way
size = np.array([TEXEL_M[PARTS[k]] for k in part])
used, index = np.unique(F, return_inverse=True)
out.mkdir(parents=True, exist_ok=True)
np.savez_compressed(out / f"{name}.npz", points=P[used].astype(np.float32), faces=index.reshape(-1, 3).astype(np.int32),
                    uvs=(laid / size[:, None, None]).reshape(-1, 2).astype(np.float32), part=part.astype(np.int8), parts=np.array(PARTS))
(out / f"{name}.json").write_text(json.dumps({
    "top": {"texture": "oak.png", "rgb": None, "shade": [1, 1, 1], "roughness": 0.45, "metallic": 0.0, "made_of": "wood"},
    "on_top": {"texture": None, "rgb": [0.03, 0.03, 0.035], "shade": [1, 1, 1], "roughness": 0.4, "metallic": 0.0, "made_of": "plastic"},
    "frame": {"texture": None, "rgb": [0.93, 0.93, 0.92], "shade": [1, 1, 1], "roughness": 0.4, "metallic": 0.0, "made_of": "metal"}}, indent=1))
size_ = P[used].max(axis=0) - P[used].min(axis=0)
print("look", name, "size", size_.round(3).tolist(), "faces", {p: int((part == k).sum()) for k, p in enumerate(PARTS)})
