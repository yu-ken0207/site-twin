"""Paint rolled on a wall, as a texture and its normal map (paint.png, paint_normal.png), the same at opposite
edges so that it repeats without a seam. Made of noise shaped by how fine it is: a roller's stipple some 5 mm
across over a metre, and a slower unevenness. For a site's looks/site.json:
  "wall": {"texture": "paint.png", "normal": "paint_normal.png", "metres": 1.0}

look_paint.py LOOKS_DIR [--rgb 0.86,0.86,0.83] [--relief 1.2]
"""
import argparse
from pathlib import Path

import numpy as np
from PIL import Image

N = 1024


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("looks", type=Path)
    ap.add_argument("--rgb", default="0.86,0.86,0.83")
    ap.add_argument("--relief", type=float, default=1.2, help="how steep the stipple is to the light")
    a = ap.parse_args()
    rng = np.random.default_rng(7)
    f = np.fft.fftfreq(N) * N
    r = np.hypot(*np.meshgrid(f, f))

    def noise(lo: float, hi: float) -> np.ndarray:
        """Noise with between LO and HI waves across the picture (a periodic picture: shaped in the frequencies)."""
        out = np.fft.ifft2(np.fft.fft2(rng.standard_normal((N, N))) * np.exp(-(r / hi) ** 2) * (1 - np.exp(-(r / lo) ** 2))).real
        return out / out.std()

    high = noise(80, 220) * 0.8 + noise(8, 40) * 0.3
    high /= high.std()
    tone = 1 + 0.015 * noise(1, 6)[..., None] + 0.006 * high[..., None]
    rgb = np.array([float(v) for v in a.rgb.split(",")])
    Image.fromarray((np.clip(rgb * tone, 0, 1) ** (1 / 2.2) * 255).round().astype(np.uint8)).save(a.looks / "paint.png")
    gy, gx = np.gradient(high)
    normal = np.dstack((-gx * a.relief, -gy * a.relief, np.ones_like(high)))
    normal /= np.linalg.norm(normal, axis=2, keepdims=True)
    Image.fromarray(((normal * 0.5 + 0.5) * 255).round().astype(np.uint8)).save(a.looks / "paint_normal.png")


if __name__ == "__main__":
    main()
