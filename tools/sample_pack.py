"""The sample `site_twin demo` fetches, packed: a source fit to be given away (tools/sample_source.py made it,
tools/sample_windows.py blurred the view out of its windows), the
judgments a person approved, the site's looks, and how it is built.

  python tools/sample_pack.py SOURCE SITE OUT.tar.gz NAME --runs A,B --tops C,D --exam E,F[,G...] [--built BUILT_SITE]

--built: a site built from this sample; its scene as found goes along (built/: the scene in one file, its Nav2 map,
its manifest and list of pieces), for whoever wants the real runs and a scene of the place without building one.

Only pack a source whose photos a person has looked over (its review.html): what is packed is what goes out.
"""
import argparse
import json
import tarfile
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument("source", type=Path)
ap.add_argument("site", type=Path)
ap.add_argument("out", type=Path)
ap.add_argument("name")
ap.add_argument("--built", type=Path)
for k in ("runs", "tops", "exam"):
    ap.add_argument(f"--{k}", default="")
a = ap.parse_args()
how = {"name": a.name, **{k: [r for r in getattr(a, k).split(",") if r] for k in ("runs", "tops", "exam")},
       "licence": "CC BY 4.0 (https://creativecommons.org/licenses/by/4.0/)"}
note = (f"Sample data of site-twin: the site \"{a.name}\".\n\nLicence: Creative Commons Attribution 4.0 International (CC BY 4.0).\n"
        "Photos: only those the site's things were judged from; every person, screen, phone and book in them is filled solid, and "
        "the view out of each window blurred (source/windows.json: where).\n"
        "Build it: python -m site_twin demo --from THIS_ARCHIVE\n"
        + ("built/: the scene as built from this data (scene_flat.usdc: structure and pieces with their colliders, in metres, Z up, in the "
           "frame of the robot's map; textures are not packed), its Nav2 map, manifest and pieces. Measure a lidar simulation of your own "
           "against the real runs with it, or measure it: python -m site_twin measure-scene built/scene_flat.usdc source RUN OTHER_RUN\n" if a.built else ""))
with tarfile.open(a.out, "w:gz") as tar:
    for path, name in ((a.source, "source"), (a.site / "judgments.json", "judgments.json"), (a.site / "looks", "looks")):
        if path.exists():
            tar.add(path, name, filter=lambda t: None if t.name.endswith(("review.html", ".bak")) or ".bak-" in t.name else t)
    if a.built:
        for path, name in ((a.built / "scenes" / "as_found" / "scene_flat.usdc", "built/scene_flat.usdc"), (a.built / "scenes" / "as_found" / "nav", "built/nav"),
                           (a.built / "site.json", "built/site.json"), (a.built / "pieces.json", "built/pieces.json")):
            tar.add(path, name)
    for name, text in (("sample.json", json.dumps(how, indent=1)), ("README.txt", note)):
        tmp = a.out.with_suffix(".tmp")
        tmp.write_text(text, encoding="utf-8")
        tar.add(tmp, name)
        tmp.unlink()
print(a.out, round(a.out.stat().st_size / 1e6), "MB")
