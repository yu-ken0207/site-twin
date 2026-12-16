# Changelog

## 0.4.0 (2026-12-16)

- **`site-twin compare`**: a scene against one or two ROS 2 recordings of the place, in one command. The verdict in
  the terminal; a report in one HTML file, in English and Chinese, with a map of where scene and place differ, the
  differences larger than between the two real runs, and each on the photo that sees it best (people filled
  solid). One recording alone is judged beside the office sample's runs, for reference only.
- `site-twin` is a command of its own once installed (`python -m site_twin` still works).
- `from-rosbag` takes the map from the bag when it holds one; `--map` is no longer required.
- A scene already standing on the robot's map is measured where it stands: the fit no longer slides it along a long
  corridor, and is not searched for at all (minutes for a large place).
- `compare` takes recordings made without localising on a map, as their odometry has them, and judges by them only
  if each run, coming back past where it had been, finds the walls where it found them before. Otherwise, and
  wherever the two real runs are further apart than the marks, the verdict is CANNOT TELL, not a verdict on the
  scene.
- Laying a scene on what the lidar found in a large place takes seconds, not minutes: the turns are searched first
  on coarser cells.
- An option's value may start with a minus sign (`--body -0.3,0.3,-0.2,0.2`).

## 0.3.0 (2026-12-04)

- **The office sample is out.** `python -m site_twin demo` fetches it (237 MB, CC BY 4.0) and builds it. On its own
  exam it reaches the navigation grade: the lidar gap within the marks (4.70 cm, 14.1 cm) and the route reaching
  all 21 stops without touching anything. Its photos are taken by day where a run by day saw the thing; every
  person, screen, phone and book in them is filled solid and the view out of each window blurred
  (`tools/sample_windows.py`).
- **A chair stands on its feet.** It was put where its seat was seen, 11 cm off its feet in the median and up to
  30; one chair's base stood 18 cm out into an aisle and the sample's route pushed it. It is now put at the middle
  of the feet the lidar found. Geometric Accuracy measures a chair where it was put, not by those feet, and a chair
  that then starts inside a table's legs, a wall or another chair is put the shortest way clear in the scene
  ([docs/EVIDENCE.md](docs/EVIDENCE.md) section 9).
- **Photos by day.** The runs given with `--tops` are looked at for photos to judge from as well.

Known: a chair's base is made below the lidar's height, so the lidar meets a chair's feet on the spot and only its
column in the scene.

## 0.2.0 (2026-12-04)

The first public release.

- **Site Scene Spec 0.1**: the navigation, full and overhead grades and their conditions, each checked by a program
  ([docs/SITE_SCENE_SPEC.md](docs/SITE_SCENE_SPEC.md)).
- **Sensor-level fidelity**: how many centimetres the boundaries a robot's lidar finds in a scene are from those it
  found on the spot, beside the same between two real runs of one route (`measure-scene`, `lidar`).
- **The builder**: `build` runs every step a source allows, from lidar runs and a map (the navigation grade) to
  furniture judged from photos, the checks on each piece, the rest test and the route driven in Isaac Sim, and a
  report. `demo` builds the office sample with one command.
- **Sources**: a ROS 2 recording (`from-rosbag`), a phone with lidar (`from-phone`), or files laid out as
  [docs/INPUT_SPEC.md](docs/INPUT_SPEC.md) says.
- **Judging**: any vision model that answers the usual chat interface (`judge`, checked against a person's
  judgments by `judge-test`), MCP tools, and a skill for an assistant ([docs/JUDGMENTS.md](docs/JUDGMENTS.md)).
- **The exam**: the run a site is tested on must not be one it is built from; the other run of the baseline may be.

Known: on the office sample's own exam the route touches one chair, so Scene Fidelity fails there (see "What is not
shown yet" in the README). The office sample data is not released yet.
