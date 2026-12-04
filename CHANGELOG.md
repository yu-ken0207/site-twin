# Changelog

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
