"""What a model says of a thing is kept only when it is a judgment, and a model's judgments are marked against a
person's by where each thing stands."""
import json

from site_twin import judge


def _site(tmp_path):
    cells = lambda x, y: [[x, y], [x + 0.05, y]]
    (tmp_path / "candidates.json").write_text(json.dumps({
        "candidates": [{"id": "c001", "x": 1.0, "y": 1.0, "length": 0.5, "width": 0.5, "cell_middles": cells(1.0, 1.0)},
                       {"id": "c002", "x": 9.0, "y": 9.0, "length": 0.5, "width": 0.5, "cell_middles": cells(9.0, 9.0)}],
        "walls": [{"id": "w001", "x": 3.0, "y": 0.0, "length": 2.0, "width": 0.1, "cell_middles": cells(3.0, 0.0)}]}))
    return tmp_path


def test_what_a_model_says_is_a_judgment_only_in_the_words_it_was_given():
    assert judge.sound({"what": "chair", "sure": "high", "note": "five feet"}, ["chair"]) == {"what": ["chair"], "sure": "high", "note": "five feet"}
    assert judge.sound({"what": ["sofa"]}, ["chair"]) is None
    assert judge.sound({"what": []}, ["chair"]) is None
    assert judge.sound({"note": "a chair"}, ["chair"]) is None
    several = judge.sound({"what": ["chair", "table", "chair"], "split": True, "sure": "certain"}, ["chair", "table"])
    assert several == {"what": ["chair", "table"], "sure": "low", "split": True, "note": ""}
    assert "split" not in judge.sound({"what": ["chair"], "split": True}, ["chair"])  # one thing is not to be split


def test_marks_are_by_where_a_thing_stands_and_only_inside_the_area(tmp_path):
    site = _site(tmp_path)
    (site / "judgments.json").write_text(json.dumps({"area": [0, -1, 5, 5], "candidates": {
        "c9": {"what": ["chair", "table"], "at": [1.0, 1.0]},        # ids are given anew each build: the place says which
        "c8": {"what": ["cabinet"], "at": [9.0, 9.0]},               # outside the area: not marked
        "w5": {"what": ["glass_wall"], "at": [3.05, 0.0]},
        "p_x": {"what": ["door"], "part": True, "at": [3.0, 0.0]}}}))  # a part: not a model's to tell yet
    (site / "views.json").write_text(json.dumps({"views": {"c001": [{}], "c002": [{}], "w001": [{}]}}))
    said = site / "said.json"
    said.write_text(json.dumps({"candidates": {"c001": {"what": ["chair"], "at": [1.0, 1.0]},
                                               "w001": {"what": ["glass_wall"], "at": [3.0, 0.0]}}}))
    got = judge.marks(site, said)
    assert (got["things"], got["alike"], got["main"], got["kind"], got["not_judged"]) == (2, 0.5, 1.0, 1.0, 0)
    assert [r["id"] for r in got["apart"]] == ["c001"]
    apart = judge.marks(site, said, kept_apart=(2.0, -1.0, 5.0, 5.0))  # the wall is in the part kept apart
    assert (apart["kept_apart"]["things"], apart["kept_apart"]["alike"], apart["tuned_on"]["alike"]) == (1, 1.0, 0.0)
    said.write_text(json.dumps({"candidates": {}}))
    assert judge.marks(site, said)["not_judged"] == 2
    (site / "views.json").write_text(json.dumps({"views": {"c001": [{}], "w001": []}}))  # no photo of the wall: not marked
    assert judge.marks(site, said)["things"] == 1


def test_judgments_are_never_written_over_a_file_that_is_there(tmp_path):
    out = tmp_path / "judgments.json"
    out.write_text("{}")
    try:
        judge.judge(tmp_path, {"url": "http://nowhere", "name": "none"}, out)
    except SystemExit as e:
        assert "already" in str(e)
    else:
        raise AssertionError("it wrote over the file")


def test_a_model_is_asked_once_a_thing_and_its_answer_is_placed_on_the_thing(tmp_path, monkeypatch):
    site = _site(tmp_path)
    (site / "views.json").write_text(json.dumps({"views": {"c001": [{"file": "views/c001-1.jpg"}], "c002": [], "w001": [{"file": "views/w001-1.jpg"}]}}))
    asked = []

    def answers(model, text, photos):
        asked.append((text, photos))
        return {"what": ["glass_wall"], "sure": "high"} if "took for wall" in text else {"what": ["sofa"]}
    monkeypatch.setattr(judge, "ask", answers)
    got = judge.judge(site, {"url": "", "name": "fake"}, site / "said.json", said=lambda line: None)
    assert (got["judged"], got["no_judgment"], len(asked)) == (1, ["c001"], 2)  # no photos of c002: nobody is asked
    assert json.loads((site / "said.json").read_text())["candidates"]["w001"]["at"] == [3.0, 0.0]


def test_what_a_model_left_unfinished_is_gone_on_with_and_nobody_elses(tmp_path, monkeypatch):
    site = _site(tmp_path)
    (site / "views.json").write_text(json.dumps({"views": {"c001": [{"file": "views/c001-1.jpg"}], "w001": [{"file": "views/w001-1.jpg"}]}}))
    out = site / "said.json"
    out.write_text(json.dumps({"by": "fake, from views/", "unfinished": True, "candidates": {"c001": {"what": ["chair"], "at": [1.0, 1.0]}}}))
    asked = []
    monkeypatch.setattr(judge, "ask", lambda model, text, photos: asked.append(text) or {"what": ["wall"]})
    judge.judge(site, {"url": "", "name": "fake"}, out, said=lambda line: None)
    done = json.loads(out.read_text())
    assert (len(asked), sorted(done["candidates"]), "unfinished" in done) == (1, ["c001", "w001"], False)
    out.write_text(json.dumps({"by": "another, from views/", "unfinished": True, "candidates": {}}))
    try:
        judge.judge(site, {"url": "", "name": "fake"}, out)
    except SystemExit:
        pass
    else:
        raise AssertionError("it went on with another model's file")


def test_a_judgment_put_one_at_a_time_is_checked_and_what_waits_grows_shorter(tmp_path):
    site = _site(tmp_path)
    (site / "views.json").write_text(json.dumps({"views": {"c001": [{"file": "views/c001-1.jpg"}], "c002": [], "w001": [{"file": "views/w001-1.jpg"}]}}))
    assert [w["id"] for w in judge.waiting(site)] == ["c001", "w001"]
    try:
        judge.put(site, "c001", {"what": ["glass_wall"]}, "me")  # a wall's word, of a blob on the floor
    except ValueError as e:
        assert "chair" in str(e)
    else:
        raise AssertionError("a word that kind of thing is not called was taken")
    assert judge.put(site, "c001", {"what": ["chair"], "sure": "high", "note": "five feet"}, "me")["at"] == [1.0, 1.0]
    assert [w["id"] for w in judge.waiting(site)] == ["w001"]
    judge.put(site, "c001", {"what": ["cabinet"], "sure": "low"}, "me")  # judged again: the one judgment of it
    kept = json.loads((site / "judgments.json").read_text())["candidates"]
    assert list(kept) == ["c001"] and kept["c001"]["what"] == ["cabinet"]


def test_a_part_a_door_and_stools_are_written_only_when_they_are_what_the_file_asks(tmp_path):
    site = _site(tmp_path)
    for bad, why in (({"what": "door", "at": [3.0, 0.0], "within_m": [0.4, 0.05], "door": {"hinge": [3.0, 0.0]}}, "width_m"),
                     ({"what": "cabinet", "at": [6.0, 6.0], "within_m": 0.3}, "nothing stands"),
                     ({"what": ["chair", "table"], "at": [3.0, 0.0], "within_m": 0.3}, "one thing")):
        try:
            judge.put_part(site, "p_x", bad, "me")
        except ValueError as e:
            assert why in str(e)
        else:
            raise AssertionError(f"taken: {bad}")
    assert not (site / "judgments.json").exists()
    door = {"hinge": [3.0, 0.0], "width_m": 0.8, "open_yaw": 1.5708, "closed_yaw": 0.0, "found": "open", "made_of": "glass"}
    got = judge.put_part(site, "p_door", {"what": "door", "at": [3.05, 0.0], "within_m": [0.1, 0.05], "sure": "high", "door": door}, "me")
    assert got["of"] == ["w001"] and json.loads((site / "judgments.json").read_text())["candidates"]["p_door"]["door"]["made_of"] == "glass"
    try:
        judge.put_stools(site, "c001", [[1.0, 1.0]], "me")
    except ValueError as e:
        assert "judge it first" in str(e)
    (site / "views.json").write_text(json.dumps({"views": {"c001": [{}]}}))
    judge.put(site, "c001", {"what": ["stool", "fixture"], "sure": "high"}, "me")
    try:
        judge.put_stools(site, "c001", [[4.0, 4.0]], "me")
    except ValueError as e:
        assert "where its legs were found" in str(e)
    assert judge.put_stools(site, "c001", [[1.0, 1.1], [1.05, 0.9]], "me")["stools_at"] == [[1.0, 1.1], [1.05, 0.9]]
    kept = json.loads((site / "judgments.json").read_text())["candidates"]
    assert kept["c001"]["split"] is True and "p_door" in kept  # the part written before is still there


def test_the_map_round_a_place_is_a_picture_with_metres_on_it(tmp_path):
    import io

    import numpy as np
    import yaml
    from PIL import Image
    site = _site(tmp_path)
    (site / "nav").mkdir()
    pgm = np.full((80, 80), 254, np.uint8)
    pgm[40, 10:30] = 0
    Image.fromarray(pgm).save(site / "nav" / "map.pgm")
    (site / "nav" / "map.yaml").write_text(yaml.safe_dump({"image": "map.pgm", "resolution": 0.05, "origin": [0.0, 0.0, 0.0]}))
    im = Image.open(io.BytesIO(judge.map_around(site, 1.0, 2.0, half_m=1.0, scale=8)))
    assert im.size == (320, 320)
    a = np.array(im.convert("L"))
    assert a[171, 100] < 80 and a[60, 60] > 200  # the wall at y 1.95..2.0 is dark just below the middle; the floor is white

