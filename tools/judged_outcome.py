"""What a site comes to when a model's judgments stand in for a person's: its pieces, set against the approved ones.

  python tools/judged_outcome.py SITE MODEL_JUDGMENTS.json SOURCE RUNS [TOPS] [--alone]

SITE is built and approved. In a copy of it, every thing the model judged takes the model's words (what, split);
what the model does not tell yet stays the person's (parts told from the rest, doors, where each stool stands,
looks, the area). Heights are measured again and the pieces made again. A piece is found again when one of its
kind stands within 0.3 m of it. --alone: nothing of the person's is kept but the area asked the full grade of.
"""
import json
import math
import shutil
import subprocess
import sys
import tempfile
from collections import Counter
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from site_twin import judge  # noqa: E402

alone = "--alone" in sys.argv  # the model's judgments and nothing of the person's but the area asked
args = [v for v in sys.argv[1:] if v != "--alone"]
site, said, src, runs = Path(args[0]), Path(args[1]), args[2], args[3]
tops = args[4] if len(args) > 4 else ""
NEAR_M = 0.3
with tempfile.TemporaryDirectory() as tmp:
    copy = Path(tmp) / site.name
    shutil.copytree(site, copy, ignore=shutil.ignore_patterns("views", "scenes", "cockpit", "pieces", "*.bak*"))
    known = judge.things(copy)
    person = json.loads((copy / "judgments.json").read_text(encoding="utf-8"))
    model = judge._by_thing(json.loads(said.read_text(encoding="utf-8"))["candidates"], known, 0.15)
    by_thing = {id(j): tid for tid, j in judge._by_thing(person["candidates"], known, 0.15).items()}
    changed = 0
    for key, j in person["candidates"].items():
        m = model.get(by_thing.get(id(j)))
        if m is None or j.get("part"):
            continue
        changed += set(m["what"]) != set(j["what"])
        j["what"] = m["what"]
        j.pop("split", None)
        if m.get("split"):
            j["split"] = True
    if alone:
        theirs = json.loads(said.read_text(encoding="utf-8"))
        theirs["candidates"].setdefault("seats", {"what": ["chair"], "sure": "low", "note": "taken to be chairs"})
        person = {**theirs, **({"area": person["area"]} if person.get("area") else {})}
    (copy / "judgments.json").write_text(json.dumps(person, ensure_ascii=False), encoding="utf-8")
    for cmd in (["cloud", src, runs, str(copy), *(["--tops", tops] if tops else [])], ["pieces", str(copy)]):
        got = subprocess.run([sys.executable, "-m", "site_twin", *cmd], capture_output=True, text=True)
        if got.returncode:
            sys.exit(json.dumps({"failed": cmd[0], "why": (got.stderr or got.stdout).strip().splitlines()[-1][:300], "judged_otherwise": changed}))
    made = json.loads((copy / "pieces.json").read_text(encoding="utf-8"))
want = json.loads((site / "pieces.json").read_text(encoding="utf-8"))["pieces"]
left, found, moved = list(made["pieces"]), 0, []
for p in want:
    near = [(math.hypot(q["x"] - p["x"], q["y"] - p["y"]), k) for k, q in enumerate(left) if q["kind"] == p["kind"]]
    if near and min(near)[0] <= NEAR_M:
        d, k = min(near)
        left.pop(k)
        found += 1
        moved.append(d)
    else:
        moved.append(None)
print(json.dumps({"judged_otherwise": changed, "approved_pieces": len(want), "pieces": len(made["pieces"]), "found_again": found,
                  "share_found": round(found / len(want), 3), "missing": dict(Counter(p["kind"] for p, d in zip(want, moved) if d is None)),
                  "extra": dict(Counter(q["kind"] for q in left)), "left_in_the_structure": len(made["left_in_the_structure"])}))
