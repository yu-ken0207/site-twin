"""Task-level fidelity: a patrol on the spot and in the scene, stop by stop."""
import json

from site_twin import task


def a_patrol(folder, rid, legs, aside=0.0, stops_short=0.0, said=None):
    """A patrol along x: each leg (stop id, x of the stop, seconds taken); ASIDE: how far off the line it drove."""
    folder = folder / rid
    folder.mkdir(parents=True)
    t, x, points, stops = 100.0, 0.0, [], []
    for k, (sid, to, seconds) in enumerate(legs):
        end = to - stops_short
        for step in range(11):
            points.append({"t": t + seconds * step / 10, "x": x + (end - x) * step / 10, "y": aside})
        t, x = t + seconds, end
        stops.append({"id": sid, "name": sid, "x": to, "y": 0.0, "state": (said or {}).get(sid, "reached"), "at": t})
    (folder / "run.json").write_text(json.dumps({"id": rid, "started": 100.0, "stops": stops}))
    (folder / "track.json").write_text(json.dumps({"points": points}))


def test_the_same_route_on_the_spot_and_in_the_scene_is_compared_stop_by_stop(tmp_path):
    legs = [("a", 2.0, 10.0), ("b", 6.0, 20.0), ("c", 7.0, 5.0)]
    a_patrol(tmp_path / "real", "r1", legs)
    a_patrol(tmp_path / "real", "r2", legs, aside=0.1)
    a_patrol(tmp_path / "scene", "s1", [(s, x, t * 1.1) for s, x, t in legs], aside=0.2, stops_short=0.2)
    got = task.compare(tmp_path / "real", ["r1", "r2"], tmp_path / "scene", ["s1"])
    assert got["goal_reach_agreement"] == 1.0 and got["traversal_time_correlation"] > 0.99
    assert abs(got["traversal_time_scene_to_real"] - 1.1) < 0.01
    assert abs(got["path_deviation_m"] - 0.15) < 0.03 and abs(got["path_baseline_m"] - 0.1) < 0.01
    assert got["by_stop"][0]["scene_ends_short_m"] == 0.28 and got["by_stop"][0]["real_ends_short_m"] == 0.05


def test_a_stop_is_reached_by_how_near_the_leg_ended_whatever_the_software_said(tmp_path):
    legs = [("a", 2.0, 10.0), ("b", 6.0, 20.0)]
    a_patrol(tmp_path / "real", "r1", legs, stops_short=0.25, said={"b": "skipped"})  # near enough, called a failure
    a_patrol(tmp_path / "scene", "s1", legs, stops_short=0.5)  # called reached, half a metre short
    got = task.compare(tmp_path / "real", ["r1"], tmp_path / "scene", ["s1"], within=0.3)
    b = got["by_stop"][1]
    assert (b["real_said_reached"], b["real_reached"], b["scene_said_reached"], b["scene_reached"]) == ("0/1", "1/1", "1/1", "0/1")
    assert got["goal_reach_agreement"] == 0.0


def test_it_passes_when_every_stop_agrees_and_the_paths_are_no_farther_off_than_the_place_is_from_itself_by_much(tmp_path):
    legs = [("a", 2.0, 10.0), ("b", 6.0, 20.0), ("c", 7.0, 5.0)]
    a_patrol(tmp_path / "real", "r1", legs)
    a_patrol(tmp_path / "real", "r2", legs, aside=0.1)
    a_patrol(tmp_path / "scene", "near", legs, aside=0.15)  # 10 cm from the place's own runs in the mean, which are 10 cm apart
    a_patrol(tmp_path / "scene", "far", legs, aside=0.45)  # 40 cm: an excess of 30
    near = task.compare(tmp_path / "real", ["r1", "r2"], tmp_path / "scene", ["near"])
    assert (near["result"], near["path_excess_m"], near["path_excess_worst_m"]) == ("pass", 0.0, 0.0)
    far = task.compare(tmp_path / "real", ["r1", "r2"], tmp_path / "scene", ["far"], within=0.6)
    assert far["result"] == "fail" and abs(far["path_excess_m"] - 0.3) < 0.01
    assert far["excess_max_m"] == {"mean": 0.10, "leg": 0.25}


def test_one_leg_far_off_fails_it_though_the_mean_is_small_and_so_does_a_stop_that_disagrees(tmp_path):
    legs = [(s, 2.0 * (k + 1), 10.0) for k, s in enumerate("abcdefgh")]
    a_patrol(tmp_path / "real", "r1", legs)
    a_patrol(tmp_path / "real", "r2", legs)
    a_patrol(tmp_path / "scene", "s1", legs)
    track = tmp_path / "scene" / "s1" / "track.json"  # the scene's robot swings 0.6 m wide on the third leg only
    points = json.loads(track.read_text())["points"]
    for p in points[23:32]:  # between its ends: it leaves the stop before and reaches this one
        p["y"] = 0.6
    track.write_text(json.dumps({"points": points}))
    got = task.compare(tmp_path / "real", ["r1", "r2"], tmp_path / "scene", ["s1"])
    assert got["path_excess_m"] <= 0.10 and got["path_excess_worst_stop"] == "c" and got["result"] == "fail"
    a_patrol(tmp_path / "scene", "short", legs, stops_short=0.5)  # paths alike, and no stop reached
    assert task.compare(tmp_path / "real", ["r1", "r2"], tmp_path / "scene", ["short"])["result"] == "fail"


def test_with_one_run_of_the_place_there_is_no_baseline_and_nothing_is_judged(tmp_path):
    legs = [("a", 2.0, 10.0), ("b", 6.0, 20.0)]
    a_patrol(tmp_path / "real", "r1", legs)
    a_patrol(tmp_path / "scene", "s1", legs)
    assert task.compare(tmp_path / "real", ["r1"], tmp_path / "scene", ["s1"])["result"] == "pending"

