"""A source folder fit to be given away, made of one kept here: everything but the photos as it is, and of the
photos only those a site's things were judged from (its views.json), with every person, screen, phone and book in
them filled solid (docs/decisions/office-as-public-sample-data.md).

  python tools/sample_source.py SOURCE SITE OUT [RUN,RUN,...]

RUNs: the runs to take along (default: all the site was built from, and those its views are of). OUT/review.html
shows every photo as it would go out, with what was filled: nothing goes out before a person has looked at each.
"""
import csv
import html
import json
import shutil
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from site_twin import people  # noqa: E402

src, site, out = (Path(p) for p in sys.argv[1:4])
views = json.loads((site / "views.json").read_text(encoding="utf-8"))["views"]
used = {}
for tid, shots in views.items():
    for s in shots:
        used.setdefault((s["run"], s["photo"]), []).append(tid)
runs = sys.argv[4].split(",") if len(sys.argv) > 4 else sorted({*json.loads((site / "site.json").read_text())["runs"], *(r for r, _ in used)})
detector = people.load()
out.mkdir(parents=True)
shutil.copy(src / "site.yaml", out / "site.yaml")
shutil.copytree(src / "map", out / "map")
rows = []
for run in runs:
    a, b = src / "runs" / run, out / "runs" / run
    (b / "photos").mkdir(parents=True)
    for f in a.iterdir():
        if f.name not in ("photos", "photos.csv", "depth") and f.is_file():
            shutil.copy(f, b / f.name)  # follows links: the file itself goes along
    if not (a / "photos.csv").exists():
        continue
    with open(a / "photos.csv", encoding="utf-8") as f:
        listed = list(csv.DictReader(f))
    kept = [r for r in listed if (run, r["file"]) in used]
    with open(b / "photos.csv", "w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, list(listed[0]) if listed else ["file"])
        w.writeheader()
        w.writerows(kept)
    for r in kept:
        jpg = (a / "photos" / r["file"]).read_bytes()
        who, shows = detector(jpg), detector(jpg, people.SHOWS)
        (b / "photos" / r["file"]).write_bytes(people.block(jpg, [*who, *shows]))
        rows.append((run, r["file"], len(who), len(shows), used[(run, r["file"])]))
page = ['<!doctype html><meta charset="utf-8"><title>photos to be given away</title><style>body{font:14px sans-serif;margin:16px}'
        'figure{display:inline-block;margin:6px;width:420px;vertical-align:top}img{width:100%}figcaption{color:#444}</style>',
        f"<h1>{len(rows)} photos, as they would go out</h1><p>Grey blocks: what was filled. Look for anyone, any screen, paper, "
        "board or name plate still to be read.</p>"]
for run, name, who, shows, of in rows:
    page.append(f'<figure><a href="runs/{run}/photos/{html.escape(name)}"><img loading="lazy" src="runs/{run}/photos/{html.escape(name)}"></a>'
                f"<figcaption>{run} {html.escape(name)}: {who} people, {shows} screens filled; judged from it: {', '.join(of)}</figcaption></figure>")
(out / "review.html").write_text("\n".join(page), encoding="utf-8")
print(json.dumps({"runs": runs, "photos": len(rows), "people_filled": sum(r[2] for r in rows), "screens_filled": sum(r[3] for r in rows)}))
