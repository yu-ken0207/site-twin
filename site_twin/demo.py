"""The sample site fetched and built, to see the whole way run on real data before one's own is at hand.

  python -m site_twin demo [--from ARCHIVE_OR_URL] [--into DIR] [--isaac ...]

The sample is an archive (tools/sample_pack.py makes it), the office's put out with a release (CC BY 4.0, 237 MB):
a source folder, the judgments a person approved for it,
its looks, and how it is built (sample.json: which runs to build from, which to look for table tops in, which
are the exam). The judgments come with it, so no model is needed; with a model set, move judgments.json away
from the built site to have the model judge instead.
"""
from __future__ import annotations

import json
import os
import shutil
import sys
import tarfile
import urllib.request
from pathlib import Path

from . import build

SAMPLE = os.environ.get("SITE_TWIN_SAMPLE", "https://github.com/yu-ken0207/site-twin/releases/download/v0.3.0/office_sample.tar.gz")


def demo(given: str | None, into: Path, isaac: str | None, said=print) -> dict:
    where = given or SAMPLE
    if not where:
        sys.exit("where the sample is, is not said: --from ARCHIVE_OR_URL, or SITE_TWIN_SAMPLE")
    into.mkdir(parents=True, exist_ok=True)
    held = into / "sample"
    if not (held / "sample.json").exists():
        archive = Path(where)
        if "://" in where:
            archive = into / "sample.tar.gz"
            said(f"fetching {where}")
            with urllib.request.urlopen(where, timeout=60) as r, archive.open("wb") as f:
                shutil.copyfileobj(r, f)
        said(f"unpacking {archive}")
        with tarfile.open(archive) as tar:
            tar.extractall(held, filter="data")  # nothing outside the folder, no links out of it, no devices
    how = json.loads((held / "sample.json").read_text(encoding="utf-8"))
    site = into / how["name"]
    site.mkdir(exist_ok=True)
    if not (site / "judgments.json").exists():
        shutil.copy(held / "judgments.json", site / "judgments.json")
    if (held / "looks").is_dir() and not (site / "looks").exists():
        shutil.copytree(held / "looks", site / "looks")
    return build.build(held / "source", site, how["runs"], how["exam"], isaac, None, how["name"], said, how.get("tops", []))
