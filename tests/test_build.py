"""One build goes as far as what is at hand allows, says what is wanting for the rest, and does no step twice."""
import json

from site_twin import build, people


def _source(tmp_path, depth=("a",)):
    src = tmp_path / "src"
    for r in ("a", "b", "x", "y"):
        (src / "runs" / r).mkdir(parents=True)
    for r in depth:
        (src / "runs" / r / "depth.ply").write_bytes(b"")
    (src / "site.yaml").write_text("name: room\n")
    (src / "map").mkdir()
    return src


def _names(tmp_path, monkeypatch, **given):
    monkeypatch.setattr(people, "MODEL_DIR", tmp_path)
    (tmp_path / people.MODEL_NAME).write_bytes(b"")
    site = tmp_path / "site"
    site.mkdir(exist_ok=True)
    asked = {"exam": [], "model": False, "isaac": None, **given}
    todo, wanting = build.steps(asked.pop("src"), site, ["a", "b"], asked["exam"], asked["model"], asked["isaac"], "room")
    return [name for name, _ in todo], wanting, site


def test_without_depth_only_the_navigation_grade_is_built_and_it_says_so(tmp_path, monkeypatch):
    names, wanting, _ = _names(tmp_path, monkeypatch, src=_source(tmp_path, depth=()))
    assert names == ["nav", "report"] and any("depth" in w for w in wanting) and any("--exam" in w for w in wanting)


def test_the_navigation_grade_has_its_route_driven_in_the_structure_whole(tmp_path, monkeypatch):
    src = _source(tmp_path, depth=())
    names, wanting, _ = _names(tmp_path, monkeypatch, src=src, exam=["x", "y"], isaac="docker:sim")
    assert names == ["nav", "lidar", "assemble", "route", "report"] and not any("Isaac" in w for w in wanting)
    names, wanting, _ = _names(tmp_path, monkeypatch, src=src, exam=["x", "y"])
    assert names == ["nav", "lidar", "report"] and any("Isaac" in w for w in wanting)


def test_without_judgments_and_without_a_model_it_stops_at_the_photos_to_judge(tmp_path, monkeypatch):
    names, wanting, _ = _names(tmp_path, monkeypatch, src=_source(tmp_path))
    assert names == ["nav", "candidates", "tops", "views", "report"] and any("judgments.json" in w for w in wanting)


def test_a_model_judges_only_where_nobody_has_and_an_exam_and_isaac_add_their_steps(tmp_path, monkeypatch):
    src = _source(tmp_path)
    names, wanting, site = _names(tmp_path, monkeypatch, src=src, model=True, exam=["x", "y"], isaac="docker:sim")
    assert names == ["nav", "lidar", "candidates", "tops", "views", "judge", "cloud", "pieces", "assemble", "lidar-scene", "measure", "rest", "route",
                     "check", "report"] and wanting == []
    (site / "judgments.json").write_text(json.dumps({"candidates": {}}))
    names, wanting, _ = _names(tmp_path, monkeypatch, src=src, model=True)
    assert "judge" not in names and names[-2:] == ["check", "report"] and "rest" not in names and len(wanting) == 2
    (site / "judgments.json").write_text(json.dumps({"unfinished": True, "candidates": {}}))  # a model's, left half way
    assert "judge" in _names(tmp_path, monkeypatch, src=src, model=True)[0]


def test_a_step_done_is_not_done_again_until_what_it_is_done_by_changes(tmp_path, monkeypatch):
    src, ran = _source(tmp_path, depth=()), []
    monkeypatch.setattr(people, "MODEL_DIR", tmp_path)

    class Done:
        returncode, stdout, stderr = 0, "ok\n", ""

    def run(cmd, **kw):
        ran.append(cmd[3])
        site = tmp_path / "site"
        (site / "site.json").write_text(json.dumps({"grade": None, "checks": {"format_conformance": {"result": "pass"}}}))
        return Done()
    monkeypatch.setattr(build.subprocess, "run", run)
    quiet = lambda line: None
    build.build(src, tmp_path / "site", ["a", "b"], said=quiet)
    build.build(src, tmp_path / "site", ["a", "b"], said=quiet)
    assert ran == ["nav", "report"]
    build.build(src, tmp_path / "site", ["a"], said=quiet)  # other runs: built again
    build.build(src, tmp_path / "site", ["a"], again_from="nav", said=quiet)
    assert ran == ["nav", "report"] * 3


def test_the_other_run_of_the_exam_may_be_one_the_site_is_built_from_and_the_tested_one_may_not(tmp_path, monkeypatch):
    """The office's figures: tested on the patrol of the morning after, against the patrol of the evening the site
    was built from; the pieces are measured by what the site is not built from only."""
    src = _source(tmp_path)
    monkeypatch.setattr(people, "MODEL_DIR", tmp_path)
    (tmp_path / people.MODEL_NAME).write_bytes(b"")
    (tmp_path / "site").mkdir()
    (tmp_path / "site" / "judgments.json").write_text(json.dumps({"candidates": {}}))
    todo, _ = build.steps(src, tmp_path / "site", ["a", "b"], ["x", "b", "y"], False, None, "room", ["d"])
    words = dict(todo)
    assert words["lidar"][-2:] == ["x", "b"] and words["measure"][-1].split(",") == [str(src / "runs" / r) for r in ("x", "y")]
    assert words["views"][-1] == "x,y,d"  # photos to judge from: by day too, where the tops are looked for
    try:
        build.build(src, tmp_path / "site", ["a", "b"], ["b", "x"], said=lambda line: None)
    except SystemExit as e:
        assert "tested on is one it is built from: b" in str(e)
    else:
        raise AssertionError("a site was tested on a run it was built from")

