"""The second pass over a source fit to be given away (tools/sample_source.py made it): the view out of each window
blurred, where a person looking at every photo found the outside, so that no building out there can be told.

  python tools/sample_windows.py SOURCE WINDOWS.json OUT

WINDOWS.json: {"RUN/PHOTO": [[x0, y0, x1, y1], ...]} in the photo's pixels. OUT is SOURCE with those boxes blurred and
the boxes kept beside it (windows.json); SOURCE is left as it is, so the boxes can be set again and this run again.
OUT/review.html shows every photo as it would go out: nothing goes out before a person has looked at each.
"""
import csv
import html
import io
import json
import shutil
import sys
from pathlib import Path

from PIL import Image, ImageDraw, ImageFilter

BLUR_PX, FEATHER_PX = 18, 10  # how hard a window's view is blurred, and how softly the blur meets the rest


def blurred(jpg: bytes, boxes: list[list[int]]) -> bytes:
    """BOXES of the photo blurred, their edges feathered into what is left sharp."""
    img = Image.open(io.BytesIO(jpg)).convert("RGB")
    mask = Image.new("L", img.size, 0)
    for x0, y0, x1, y1 in boxes:
        ImageDraw.Draw(mask).rectangle((x0, y0, x1, y1), fill=255)
    img = Image.composite(img.filter(ImageFilter.GaussianBlur(BLUR_PX)), img, mask.filter(ImageFilter.GaussianBlur(FEATHER_PX)))
    out = io.BytesIO()
    img.save(out, "JPEG", quality=90)
    return out.getvalue()


src, given, out = Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3])
windows = json.loads(given.read_text(encoding="utf-8"))
photos = []
for listed in sorted(src.glob("runs/*/photos.csv")):
    with open(listed, encoding="utf-8") as f:
        photos += [(listed.parent.name, r["file"]) for r in csv.DictReader(f)]
photos.sort()
unknown = sorted(set(windows) - {f"{run}/{name}" for run, name in photos})
if unknown:
    sys.exit(f"windows given for photos SOURCE does not hold: {', '.join(unknown)}")
shutil.copytree(src, out, ignore=shutil.ignore_patterns("review.html"))
for key, boxes in windows.items():
    run, name = key.split("/")
    at = out / "runs" / run / "photos" / name
    at.write_bytes(blurred(at.read_bytes(), boxes))
(out / "windows.json").write_text(json.dumps(windows, indent=1), encoding="utf-8")
page = ['<!doctype html><meta charset="utf-8"><title>photos to be given away</title><style>body{font:14px sans-serif;margin:16px}'
        'figure{display:inline-block;margin:6px;width:420px;vertical-align:top}img{width:100%}figcaption{color:#444}</style>',
        f"<h1>{len(photos)} photos, as they would go out</h1><p>Grey blocks: what was filled; blurred: the view out of a "
        "window. Look for anyone, any screen, paper, board or name plate still to be read, and any building out of a window "
        "still to be told.</p>"]
for n, (run, name) in enumerate(photos):
    boxes = windows.get(f"{run}/{name}", [])
    at = f"runs/{run}/photos/{html.escape(name)}"
    page.append(f'<figure><a href="{at}"><img loading="lazy" src="{at}"></a><figcaption>{n + 1}. {run} {html.escape(name)}'
                f"{f': {len(boxes)} windows blurred' if boxes else ''}</figcaption></figure>")
(out / "review.html").write_text("\n".join(page), encoding="utf-8")
print(json.dumps({"photos": len(photos), "blurred": len(windows), "boxes": sum(len(b) for b in windows.values())}))
