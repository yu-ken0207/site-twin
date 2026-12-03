"""The sample is unpacked once and built as it says it is built; Isaac Sim is only started where it is said to be."""
import io
import json
import tarfile

import pytest

from site_twin import demo, isaac


def _archive(tmp_path):
    path = tmp_path / "sample.tar.gz"
    with tarfile.open(path, "w:gz") as tar:
        for name, text in (("sample.json", json.dumps({"name": "room", "runs": ["a"], "tops": ["t"], "exam": ["x", "y"]})),
                           ("judgments.json", json.dumps({"candidates": {}})), ("source/site.yaml", "name: room\n"),
                           ("looks/site.json", "{}")):
            info = tarfile.TarInfo(name)
            data = text.encode()
            info.size = len(data)
            tar.addfile(info, io.BytesIO(data))
    return path


def test_the_sample_is_unpacked_and_built_as_it_says(tmp_path, monkeypatch):
    asked = []
    monkeypatch.setattr(demo.build, "build", lambda *a: asked.append(a) or {"grade": "full"})
    quiet = lambda line: None
    got = demo.demo(str(_archive(tmp_path)), tmp_path / "into", "docker:sim", quiet)
    src, site, runs, exam, where, again, name, _, tops = asked[0]
    assert got == {"grade": "full"} and (runs, exam, tops, where, name) == (["a"], ["x", "y"], ["t"], "docker:sim", "room")
    assert src == tmp_path / "into" / "sample" / "source" and (site / "judgments.json").exists() and (site / "looks" / "site.json").exists()
    (site / "judgments.json").write_text(json.dumps({"candidates": {"mine": {}}}))  # judged otherwise since: not written over
    demo.demo(str(tmp_path / "gone.tar.gz"), tmp_path / "into", None, quiet)  # unpacked already: the archive is not asked for again
    assert "mine" in json.loads((site / "judgments.json").read_text())["candidates"]


def test_without_a_sample_named_it_says_where_one_is_to_be_named(tmp_path, monkeypatch):
    monkeypatch.setattr(demo, "SAMPLE", None)
    with pytest.raises(SystemExit) as e:
        demo.demo(None, tmp_path, None)
    assert "--from" in str(e.value)


def test_isaac_is_started_only_where_it_is_said_to_be_and_on_a_scene_that_is_there(tmp_path, monkeypatch):
    monkeypatch.delenv("SITE_TWIN_ISAAC", raising=False)
    with pytest.raises(SystemExit) as e:
        isaac.where(None)
    assert "--isaac" in str(e.value)
    assert isaac.where("docker:sim") == "docker:sim"
    with pytest.raises(SystemExit) as e:
        isaac.run("/no/such/python.sh", "rest.py", tmp_path, "as_found", ["30"])
    assert "assemble it first" in str(e.value)
