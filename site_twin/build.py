"""A site built from its source in one go: every step of the way in its order, each the command one would have
typed (it is printed, and can be typed again), as far as what is at hand allows.

  no depth in the source, or no judgments and no model to make them     the navigation grade, and it says what is wanting
  judgments (a person's, or a model's: SITE_TWIN_MODEL_URL, SITE_TWIN_MODEL)  the pieces, the scene, the checks
  runs kept apart as the exam (--exam TESTED,OTHER[,MORE...])           the boundary deviation (the first two: the same route, the state the site
                                                                        was built in; TESTED is no run the site is built from, OTHER may be:
                                                                        it only says how far two real runs are apart), the pieces measured
                                                                        (by those the site is not built from), the route's stops (the first)
  a run of the same route made days later (--later RUN)                 the scene's drift from the place since
  Isaac Sim (--isaac, SITE_TWIN_ISAAC)                                  the rest test and the route driven (at the navigation grade
                                                                        the route alone, in the structure whole)

A step done is not done again: what was done is kept in the site (build.json), with the command it was done by.
Stopped half way, or with something added since (a model, the exam, Isaac), the same command goes on from where it
stood. --from STEP does that step and all after it again.
"""
from __future__ import annotations

import json
import os
import subprocess
import sys
import time
from pathlib import Path

from . import people
from .source import Source

ORDER = ["people-model", "nav", "lidar", "candidates", "tops", "views", "judge", "cloud", "pieces", "assemble", "lidar-scene", "measure",
         "rest", "route", "drift", "check", "report"]


def steps(src: Path, site: Path, runs: list[str], exam: list[str], model: bool, isaac: str | None, name: str,
          tops: list[str] = (), later: str | None = None) -> tuple[list, list[str]]:
    """The steps there are the means for, each (its name, the command's words after `site_twin`), and what is
    wanting for the rest."""
    source = Source(src)
    deep = [r for r in runs if source.run(r).has_depth()]
    judged = site / "judgments.json"
    have = judged.exists() and not json.loads(judged.read_text(encoding="utf-8")).get("unfinished")
    held = [r for r in exam if r not in runs]  # what the site is not built from: what may measure it
    out, wanting = [("nav", ["nav", src, ",".join(runs), site, "--name", name])], []
    if len(exam) >= 2:
        out.append(("lidar", ["lidar", site, site, src, *exam[:2]]))
    else:
        wanting.append("the lidar gap, the pieces measured: a run the site is not built from and another of its route "
                       "(--exam TESTED,OTHER[,MORE...])")
    drifted = [("drift", ["drift", site, src, later, exam[0]])] if later and exam else []
    no_isaac = "the rest test and the route driven: Isaac Sim (--isaac, or SITE_TWIN_ISAAC)"
    # the navigation grade's scene is the structure whole: the route is driven in that
    whole = [("assemble", ["assemble", site, "as_found"]), ("route", ["route", site, "exam", "--run", src, exam[0], "--isaac", isaac]),
             *drifted, ("report", ["report", site])] if isaac and exam else [*drifted, ("report", ["report", site])]
    if not deep:
        return [*out, *whole], [*wanting, *([] if isaac else [no_isaac]), "the full grade: depth in the runs (docs/INPUT_SPEC.md 4.5)"]
    if not people.MODEL_DIR.joinpath(people.MODEL_NAME).exists():
        out.insert(0, ("people-model", ["get-people-model"]))
    measured = ["cloud", src, ",".join(deep), site, *(["--tops", ",".join(tops)] if tops else [])]
    seen = [*held, *(t for t in tops if t not in held)]  # photos to judge from: the tops' runs too, by day the clearest
    out += [("candidates", ["candidates", site]), ("tops", measured),
            ("views", ["views", src, site, *(["--more", ",".join(seen)] if seen else [])])]
    if not have and not model:
        return [*out, *whole], [*wanting, *([] if isaac else [no_isaac]), f"the full grade: what each thing is, in {judged} (docs/JUDGMENTS.md), by a person or by a model "
                               "that reads pictures (SITE_TWIN_MODEL_URL and SITE_TWIN_MODEL)"]
    if not have:
        out.append(("judge", ["judge", site, judged]))
    out += [("cloud", measured), ("pieces", ["pieces", site]), ("assemble", ["assemble", site, "as_found"])]
    if len(exam) >= 2:  # the full grade is judged by the scene put together, not by the structure it was cut from
        out.append(("lidar-scene", ["lidar", site, site, src, *exam[:2], "--scene", "as_found"]))
    if held:
        out.append(("measure", ["measure", site, ",".join(str(Path(src) / "runs" / r) for r in held)]))
    if isaac:
        out.append(("rest", ["rest", site, "as_found", "--isaac", isaac]))
        if exam:
            out.append(("route", ["route", site, "exam", "--run", src, exam[0], "--isaac", isaac]))
    else:
        wanting.append(no_isaac)
    if drifted:  # the scene put together is what drifts from the place
        out.append(("drift", [*drifted[0][1], "--scene", "as_found"]))
    return [*out, ("check", ["check", site]), ("report", ["report", site])], wanting


def build(src: Path, site: Path, runs: list[str], exam: list[str] = (), isaac: str | None = None, again_from: str | None = None,
          name: str | None = None, said=print, tops: list[str] = (), later: str | None = None) -> dict:
    source = Source(src)
    every = sorted(p.name for p in (source.dir / "runs").iterdir() if p.is_dir())
    runs = runs or [r for r in every if r not in exam and r not in tops and r != later]
    if exam and exam[0] in runs:  # the other run only says how far two real runs are apart: it may be one of them
        sys.exit(f"the run the site is tested on is one it is built from: {exam[0]}")
    isaac = isaac or os.environ.get("SITE_TWIN_ISAAC")
    model = bool(os.environ.get("SITE_TWIN_MODEL_URL") and os.environ.get("SITE_TWIN_MODEL"))
    site.mkdir(parents=True, exist_ok=True)
    kept = site / "build.json"
    done = json.loads(kept.read_text(encoding="utf-8"))["steps"] if kept.exists() else {}
    if again_from:
        if again_from not in ORDER:
            sys.exit(f"no step {again_from!r}: {', '.join(ORDER)}")
        done = {k: v for k, v in done.items() if ORDER.index(k) < ORDER.index(again_from)}
    todo, wanting = steps(src, site, runs, list(exam), model, isaac, name or site.name, list(tops), later)
    stale = False  # a step done by another command than now (other runs, say) is done again, and all after it
    for step, words in todo:
        cmd = [str(w) for w in words]
        if not stale and done.get(step, {}).get("cmd") == cmd:
            said(f"[{step}] done before")
            continue
        stale = True
        said(f"[{step}] python -m site_twin {' '.join(cmd)}")
        began = time.time()
        got = subprocess.run([sys.executable, "-m", "site_twin", *cmd], capture_output=True, text=True)
        if got.returncode:
            said(got.stdout[-1500:] + got.stderr[-3000:])
            sys.exit(f"[{step}] failed: put it right and build again, it goes on from here")
        done = {k: v for k, v in done.items() if ORDER.index(k) < ORDER.index(step)}
        done[step] = {"cmd": cmd, "seconds": round(time.time() - began, 1), "said": got.stdout.strip().splitlines()[-1][:400] if got.stdout.strip() else ""}
        kept.write_text(json.dumps({"steps": done}, ensure_ascii=False, indent=1), encoding="utf-8")
    manifest = json.loads((site / "site.json").read_text(encoding="utf-8"))
    for w in wanting:
        said(f"wanting for {w}")
    return {"site": str(site), "grade": manifest.get("grade"), "checks": {k: c["result"] for k, c in manifest["checks"].items()},
            "report": str(site / "report.html") if (site / "report.html").exists() else None, "wanting": wanting}
