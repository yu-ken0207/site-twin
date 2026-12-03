"""Isaac Sim, started for the two conditions that need a simulator (docs/decisions/isaac-required-own-scripts-any-robot.md): a scene left alone and a
route driven in it. The scripts beside this file are run by Isaac's own Python; this starts them.

Where Isaac is, is said once (ISAAC, or SITE_TWIN_ISAAC in the environment):
  /path/to/isaac-sim/python.sh   an Isaac Sim on this machine (or the `python` of an environment it was pip-installed in)
  docker:NAME                    a running container NAME with Isaac Sim at /isaac-sim: the scene is copied in
"""
from __future__ import annotations

import json
import os
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).parent
IN_DOCKER = "/tmp/site_twin"  # where a scene is copied to in a container


def where(given: str | None) -> str:
    isaac = given or os.environ.get("SITE_TWIN_ISAAC")
    if not isaac:
        sys.exit("where Isaac Sim is, is not said: --isaac /path/to/isaac-sim/python.sh, or --isaac docker:NAME, or SITE_TWIN_ISAAC")
    return isaac


def run(isaac: str, script: str, site: Path, scene: str, args: list[str], wait_s: float = 1800) -> dict:
    """SCRIPT (a file beside this one) run on the site's scene SCENE with ARGS after the scene's path and before
    the result's; what it wrote as its result."""
    site = site.resolve()
    flat = site / "scenes" / scene / "scene.usda"
    if not flat.exists():
        sys.exit(f"no scene {scene} in {site}: assemble it first")
    if isaac.startswith("docker:"):
        name, work = isaac.split(":", 1)[1], f"{IN_DOCKER}/{site.name}"
        sh = lambda *cmd, **kw: subprocess.run(["docker", *cmd], check=True, capture_output=True, text=True, **kw)
        sh("exec", "-u", "0", name, "rm", "-rf", work)  # what docker cp left is the host user's: root takes it away
        sh("exec", name, "mkdir", "-p", f"{work}/scenes")
        for part in ("shell.usda", "structure.usda", "pieces", "looks"):  # what a scene refers to, laid out as in its site
            if (site / part).exists():
                sh("cp", str(site / part), f"{name}:{work}/{part}")
        sh("cp", str(site / "scenes" / scene), f"{name}:{work}/scenes/{scene}")
        sh("cp", str(HERE / script), f"{name}:{work}/{script}")
        got = subprocess.run(["docker", "exec", name, "/isaac-sim/python.sh", f"{work}/{script}", f"{work}/scenes/{scene}/scene.usda",
                              *args, f"{work}/result.json"], capture_output=True, text=True, timeout=wait_s)
        out = subprocess.run(["docker", "exec", name, "cat", f"{work}/result.json"], capture_output=True, text=True)
        wrote = out.stdout if out.returncode == 0 else ""
    else:
        result = site / "scenes" / scene / f"{Path(script).stem}_result.json"
        result.unlink(missing_ok=True)
        got = subprocess.run([isaac, str(HERE / script), str(flat), *args, str(result)], capture_output=True, text=True, timeout=wait_s)
        wrote = result.read_text(encoding="utf-8") if result.exists() else ""
    if not wrote:
        sys.exit(f"Isaac Sim wrote no result ({script}):\n{(got.stderr or got.stdout)[-2000:]}")
    return json.loads(wrote)
