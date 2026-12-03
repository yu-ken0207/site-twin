"""A generated look that leans stood upright: what is high on it brought over the middle of its feet, and its
footprint made as wide one way as the other.

  python tools/look_upright.py LOOK_DIR NAME [FEET_M]

FEET_M: how far apart its feet stand, where that is known (the lidar measures it): the look is made that wide. A
photo taken from near the floor shows what is low larger than what is high, and the model comes out squat.

For a thing that stands square on four feet with its top over their middle (a bar stool). A model generated from a
photo taken low and near, through a fisheye lens, comes out leaning as the photo shows it (the office's stool: its
seat 8.5 cm off the middle of its feet, 6.6 degrees). Not for a thing whose top is meant to be off its feet (a
chair's back leans).
"""
import sys
from pathlib import Path

import numpy as np

look, name = Path(sys.argv[1]), sys.argv[2]
z = dict(np.load(look / f"{name}.npz"))
P = z["points"].astype(float)
high = P[:, 2].max()
feet, top = P[P[:, 2] < 0.07 * high], P[P[:, 2] > 0.92 * high]
middle = lambda pts: (pts[:, :2].min(axis=0) + pts[:, :2].max(axis=0)) / 2
off = middle(top) - middle(feet)
P[:, :2] -= off * (P[:, 2:3] / high) + middle(feet)  # sheared upright, its feet's middle at the origin
spread = np.ptp(P[P[:, 2] < 0.07 * high][:, :2], axis=0)
wide = float(sys.argv[3]) if len(sys.argv) > 3 else float(spread.mean())
P[:, :2] *= wide / spread  # as wide one way as the other, and as wide as its feet are known to stand
z["points"] = P.astype(np.float32)
np.savez_compressed(look / f"{name}.npz", **z)
print("leaned", off.round(3).tolist(), "m at its top; feet spread", spread.round(3).tolist(), "made", round(wide, 3), "both ways")
