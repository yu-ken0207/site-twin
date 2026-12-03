"""People in photos, found and masked before a photo is shown to anybody or kept with a site.

The detector is YOLOX-nano (Apache-2.0, Megvii) run with OpenCV, as amr-cockpit runs it on what its robot saves;
the mask is a coarse mosaic over each box: who it is cannot be read, the posture still can. The model is fetched
once (python -m site_twin get-people-model) into MODEL_DIR.
"""
from __future__ import annotations

import hashlib
import io
import os
import urllib.request
from pathlib import Path

import numpy as np
from PIL import Image

MODEL_URL = "https://github.com/Megvii-BaseDetection/YOLOX/releases/download/0.1.1rc0/yolox_nano.onnx"
MODEL_SHA256 = "c789161ed43c8269fcd4e67c67eeeb4e80c622da2eb296a20bc6007bd18a0b7d"
MODEL_NAME = "yolox_nano.onnx"
MODEL_DIR = Path(os.environ.get("SITE_TWIN_MODELS") or Path.home() / ".cache" / "site-twin")
SIZE = 416  # the model's input, square
STRIDES = (8, 16, 32)
SCORE = 0.25  # low on purpose: masking a coat stand costs little, missing a person costs a lot
NMS = 0.45
PERSON = 0  # COCO class
SHOWS = (62, 63, 67, 73)  # COCO: tv (a monitor too), laptop, cell phone, book: what may show something to read
# the frame cut into 3 x 2 tiles overlapping by a quarter, each looked at like a whole frame too: a person a few
# dozen pixels tall (seated, half hidden, behind glass, far down a corridor) is as big to the model as a near one
TILES, TILE_OVERLAP = (3, 2), 0.25
BLOCK = 0.12  # mosaic cell, as a share of the box's shorter side
MIN_CELL = 6  # px
GROW = 0.15  # widen boxes a little: detectors cut heads and feet short


def fetch_model(to: Path = MODEL_DIR) -> Path:
    """Download the model once and check it is the published file."""
    path = to / MODEL_NAME
    if path.is_file() and hashlib.sha256(path.read_bytes()).hexdigest() == MODEL_SHA256:
        return path
    with urllib.request.urlopen(MODEL_URL, timeout=60) as r:
        blob = r.read()
    if hashlib.sha256(blob).hexdigest() != MODEL_SHA256:
        raise RuntimeError(f"{MODEL_URL} is not the expected file (checksum differs); not saved")
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(".part")
    tmp.write_bytes(blob)
    tmp.replace(path)
    return path


class Detector:
    def __init__(self, path: Path):
        import cv2
        self.cv2 = cv2
        self.net = cv2.dnn.readNetFromONNX(str(path))
        grids, strides = [], []
        for s in STRIDES:
            n = SIZE // s
            ys, xs = np.meshgrid(np.arange(n), np.arange(n), indexing="ij")
            grids.append(np.stack([xs, ys], -1).reshape(-1, 2))
            strides.append(np.full((n * n, 1), s))
        self.grid = np.concatenate(grids).astype(np.float32)
        self.stride = np.concatenate(strides).astype(np.float32)

    def __call__(self, jpg: bytes, kinds: tuple[int, ...] = (PERSON,)) -> list[tuple[float, float, float, float]]:
        """People (or the COCO classes KINDS) in a JPEG as (x, y, w, h) boxes in its pixels: in the whole frame and
        in each tile (boxes found twice merged)."""
        cv2 = self.cv2
        img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            return []
        boxes, scores = self._look(img, kinds)
        for x0, y0, part in _tiles(img):
            b, sc = self._look(part, kinds)
            boxes += [(x + x0, y + y0, w, h) for x, y, w, h in b]
            scores += sc
        if boxes:
            idx = cv2.dnn.NMSBoxes([list(b) for b in boxes], scores, SCORE, NMS)
            boxes = [boxes[i] for i in np.array(idx).reshape(-1)]
        return boxes

    def _look(self, img: np.ndarray, kinds: tuple[int, ...] = (PERSON,)) -> tuple[list[tuple[float, float, float, float]], list[float]]:
        """People (or KINDS) in one picture (BGR), boxes in its pixels, and their scores."""
        cv2 = self.cv2
        h, w = img.shape[:2]
        r = min(SIZE / h, SIZE / w)
        padded = np.full((SIZE, SIZE, 3), 114, np.uint8)  # letterbox as in training: top left, grey fill
        padded[: int(h * r), : int(w * r)] = cv2.resize(img, (int(w * r), int(h * r)), interpolation=cv2.INTER_LINEAR)
        self.net.setInput(padded.transpose(2, 0, 1)[None].astype(np.float32))
        out = self.net.forward()[0]  # (anchors, 85): cx, cy, w, h (grid units), objectness, 80 class scores
        score = out[:, 4] * out[:, [5 + k for k in kinds]].max(axis=1)
        keep = score >= SCORE
        if not keep.any():
            return [], []
        out, score = out[keep], score[keep]
        centre = (out[:, :2] + self.grid[keep]) * self.stride[keep] / r
        size = np.exp(out[:, 2:4]) * self.stride[keep] / r
        boxes = np.concatenate([centre - size / 2, size], 1)
        idx = np.array(cv2.dnn.NMSBoxes(boxes.tolist(), score.tolist(), SCORE, NMS)).reshape(-1)
        return [tuple(float(v) for v in boxes[i]) for i in idx], [float(score[i]) for i in idx]


def _tiles(img: np.ndarray):
    """The tiles of a picture: (left, top, tile), TILES columns and rows overlapping by TILE_OVERLAP."""
    h, w = img.shape[:2]
    nx, ny = TILES
    tw, th = int(w / (nx - (nx - 1) * TILE_OVERLAP)), int(h / (ny - (ny - 1) * TILE_OVERLAP))
    for j in range(ny):
        for i in range(nx):
            x0, y0 = int(i * tw * (1 - TILE_OVERLAP)), int(j * th * (1 - TILE_OVERLAP))
            yield x0, y0, img[y0:y0 + th, x0:x0 + tw]


def load(models: Path | None = None) -> Detector:
    """The detector; without its model nothing is masked, and so nothing may be shown: it says how to get it."""
    path = (models or MODEL_DIR) / MODEL_NAME
    if not path.is_file():
        raise SystemExit(f"the people detector's model is not at {path}: python -m site_twin get-people-model")
    return Detector(path)


def mask(jpg: bytes, boxes: list[tuple[float, float, float, float]]) -> bytes:
    """BOXES: (x, y, w, h) in image pixels. The JPEG unchanged when there is nothing to mask."""
    if not boxes:
        return jpg
    img = Image.open(io.BytesIO(jpg)).convert("RGB")
    for x, y, w, h in boxes:
        x0, y0 = max(0, int(x - w * GROW / 2)), max(0, int(y - h * GROW / 2))
        x1, y1 = min(img.width, int(x + w * (1 + GROW / 2))), min(img.height, int(y + h * (1 + GROW / 2)))
        if x1 - x0 < 2 or y1 - y0 < 2:
            continue
        cell = max(MIN_CELL, int(min(x1 - x0, y1 - y0) * BLOCK))
        region = img.crop((x0, y0, x1, y1))
        small = region.resize((max(1, (x1 - x0) // cell), max(1, (y1 - y0) // cell)), Image.Resampling.BILINEAR)
        img.paste(small.resize(region.size, Image.Resampling.NEAREST), (x0, y0))
    out = io.BytesIO()
    img.save(out, "JPEG", quality=88)
    return out.getvalue()


def block(jpg: bytes, boxes: list[tuple[float, float, float, float]], grey: int = 128) -> bytes:
    """BOXES filled solid, each widened as mask widens it: for a photo that is to be given away, where nothing of
    what was there may be left, not even a posture."""
    if not boxes:
        return jpg
    img = Image.open(io.BytesIO(jpg)).convert("RGB")
    for x, y, w, h in boxes:
        x0, y0 = max(0, int(x - w * GROW / 2)), max(0, int(y - h * GROW / 2))
        x1, y1 = min(img.width, int(x + w * (1 + GROW / 2))), min(img.height, int(y + h * (1 + GROW / 2)))
        if x1 > x0 and y1 > y0:
            img.paste((grey, grey, grey), (x0, y0, x1, y1))
    out = io.BytesIO()
    img.save(out, "JPEG", quality=90)
    return out.getvalue()
