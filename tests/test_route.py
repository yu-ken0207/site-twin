"""A route is planned on the scene's own map: round what stands, clear of it by the robot's half width, and a stop
no way leads to is said."""
import json

import numpy as np
import yaml
from PIL import Image

from site_twin import route
from site_twin.source import FREE, OCCUPIED


def _site(tmp_path, gap_cells):
    """A 4 m by 4 m floor on 5 cm cells with a wall across the middle, a gap GAP_CELLS wide in it."""
    pgm = np.full((80, 80), FREE, np.uint8)
    pgm[[0, -1], :] = pgm[:, [0, -1]] = OCCUPIED
    pgm[40, :] = OCCUPIED
    pgm[40, 40:40 + gap_cells] = FREE
    nav = tmp_path / "scenes" / "as_found" / "nav"
    nav.mkdir(parents=True)
    Image.fromarray(pgm).save(nav / "map.pgm")
    (nav / "map.yaml").write_text(yaml.safe_dump({"image": "map.pgm", "resolution": 0.05, "origin": [0.0, 0.0, 0.0]}))
    (tmp_path / "site.json").write_text(json.dumps({"robot_body": [-0.15, 0.24, -0.12, 0.12], "start": [1.0, 1.0, 0.0]}))
    return tmp_path


def test_the_way_goes_through_a_gap_wide_enough_and_keeps_clear_of_its_sides(tmp_path):
    got = route.plan(_site(tmp_path, 16), "as_found", [[1.0, 3.0]])  # 0.8 m: the robot is 0.24 m wide
    way = got["legs"][0]["way"]
    assert way[0] == [1.025, 1.025] and way[-1] == [1.025, 3.025]
    through = [x for x, y in way if 1.9 < y < 2.2]
    assert through and all(2.0 + 0.17 <= x <= 2.8 - 0.17 for x in through)
    assert json.loads((tmp_path / "scenes" / "as_found" / "route_plan.json").read_text())["legs"] == got["legs"]


def test_a_stop_behind_a_gap_too_narrow_has_no_way_and_the_next_is_gone_to_from_the_last_reached(tmp_path):
    got = route.plan(_site(tmp_path, 5), "as_found", [[1.0, 3.0], [3.0, 1.0]])  # 0.25 m: no room for its sides
    assert (got["legs"][0]["way"], got["legs"][0]["why"]) == (None, "no way to it on the map")
    assert got["legs"][1]["way"][0] == [1.025, 1.025] and got["legs"][1]["way"][-1] == [3.025, 1.025]


def test_stops_are_where_the_real_robot_was_one_every_few_metres_and_where_it_ended(tmp_path):
    (tmp_path / "r").mkdir()
    (tmp_path / "r" / "poses.csv").write_text("t,x,y,yaw\n" + "".join(f"{k},{k * 0.5},0,0\n" for k in range(15)))
    from site_twin.source import Run
    assert route.stops_of(Run(tmp_path / "r"), apart=3.0) == [[3.0, 0.0], [6.0, 0.0], [7.0, 0.0]]
