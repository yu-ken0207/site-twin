# site-twin

[繁體中文](README.zh-TW.md)

[![tests](https://github.com/yu-ken0207/site-twin/actions/workflows/tests.yml/badge.svg)](https://github.com/yu-ken0207/site-twin/actions/workflows/tests.yml)
![Python 3.12+](https://img.shields.io/badge/python-3.12%2B-blue)
[![License: Apache-2.0](https://img.shields.io/badge/license-Apache--2.0-blue)](LICENSE)

**When is a simulation scene of a real place good enough to test a robot in?**

site-twin is an answer in three parts:

1. **A spec** — the [Site Scene Spec](docs/SITE_SCENE_SPEC.md): conditions a scene of a real place has to meet,
   each checked by a program, in grades that say what the scene may be used for.
2. **A measure** — *sensor-level fidelity*: how many centimetres the boundaries a robot's lidar finds in the scene
   are from those it found on the spot (the occupancy boundary deviation), beside the same between two real runs
   of one route (the test–retest baseline). Recorded runs are enough to compute it; no simulator, no policy, no
   repeated trials.
3. **A reference implementation** — a program that builds a scene meeting the spec from what a robot (or a phone)
   captured, so the spec is known to be reachable, and a real office built with it as public sample data.

You can use the measure on a scene you built by other means. You do not have to build with site-twin.

> Status: draft 0.1, one real site (an office) with one real robot, and one simulated garage with another. See [what is not shown yet](#what-is-not-shown-yet).

## Measure a scene you already have

```bash
git clone <this repository> && cd site-twin && pip install .
python -m site_twin measure-scene your_scene.usd your_source RUN_A RUN_B --picture gap.png
```

`your_source` is a folder with two real runs of the place ([docs/INPUT_SPEC.md](docs/INPUT_SPEC.md)); a ROS 2
recording is turned into one with `from-rosbag`. You get the boundary deviation (at most 5 cm in the mean and
15 cm at the 95th percentile passes), which of the spec's form conditions the scene meets, and a picture of where
scene and place differ.

## Build a scene

```bash
python -m site_twin build your_source out/your_site --exam RUN_X,RUN_Y --isaac /path/to/isaac-sim/python.sh
```

One command runs every step in order and goes as far as what you have allows:

| You have | You get |
|---|---|
| lidar runs and a map | the navigation grade: structure with colliders, a matching Nav2 map |
| also depth and photos | every thing cut out, with the photos to judge it from |
| also judgments (yours, or a vision model's) | pieces of furniture, the scene, the six checks on the pieces, a report |
| also runs kept apart as the exam | the boundary deviation, each piece checked against a real measurement |
| also a run made days later | how far the scene has drifted from the place |
| also Isaac Sim | the rest test and a route driven |

The office (43 pieces of furniture) builds from raw data in under two minutes. Start with
[docs/GETTING_STARTED.md](docs/GETTING_STARTED.md).

## What goes in

| From | How | Reaches |
|---|---|---|
| Any robot on ROS 2 | `from-rosbag` (the robot must have been localising on a map) | navigation grade; full grade with a depth camera or a 3D lidar |
| A phone with lidar (Polycam) | `from-phone` | overhead grade: what is seen from above |
| Anything else | lay it out as [docs/INPUT_SPEC.md](docs/INPUT_SPEC.md) says | as its sensors allow |

## Where it stands among other work

- **Scene structure** (units, references, colliders, labels) is NVIDIA SimReady's. Every piece site-twin makes
  passes SimReady's `Robotics-Prop` profile; we add nothing of our own there.
- **Geometric accuracy** of a model against a building is the building trade's (USIBD Level of Accuracy).
- **Whether simulated results predict real ones** has been measured by running policies many times on both sides.
  The boundary deviation is cheaper and earlier: recorded runs, at the level of what the sensor finds.
- **Building scenes from captures** is a crowded field. site-twin's builder is here to show the spec can be met,
  not to be the best builder.

Details and sources: [docs/RELATED_WORK.md](docs/RELATED_WORK.md).

## What is not shown yet

- That a small boundary deviation means the same *navigation* results as the place. It is a condition on sensing;
  what a patrol does in the scene and on the spot is compared apart, stop by stop (task-level fidelity), and has
  no threshold yet.
- That the 5 cm and 15 cm marks hold elsewhere. They were set on one office; a simulated garage ten times the
  size, with another robot, gives figures in the same range, which is a first sign and no more.
- A second real site and a second real robot. One office and one small robot are little to stand a standard on.
- Five of the sixteen metrics of the [fidelity framework](docs/FIDELITY_FRAMEWORK.md) (a count of what is there, weights and
  friction, a door's hinge, the lidar before glass, the robot's own motions) wait for measurements on the spot.
- The full grade needs each thing judged from photos. A local vision model's judgments are checked against a
  person's with `judge-test`; how well the smaller ones do is in [docs/JUDGMENTS.md](docs/JUDGMENTS.md).
- The rest test and the driven route need Isaac Sim. Everything else runs without a simulator.
- A phone does not see what is low or under a table top; its scenes are not for validating navigation.

## Documents

| | |
|---|---|
| [docs/SITE_SCENE_SPEC.md](docs/SITE_SCENE_SPEC.md) | the spec: grades, conditions, sensor-level fidelity defined |
| [docs/GETTING_STARTED.md](docs/GETTING_STARTED.md) | from your data to a scene |
| [docs/INPUT_SPEC.md](docs/INPUT_SPEC.md) | how a source folder is laid out |
| [docs/JUDGMENTS.md](docs/JUDGMENTS.md) | the judgment file, and three ways to have it written |
| [docs/EVIDENCE.md](docs/EVIDENCE.md) | what has been measured about the conditions themselves, and what has not |
| [docs/FIDELITY_FRAMEWORK.md](docs/FIDELITY_FRAMEWORK.md) | the sixteen metrics as a whole: what is set, what is measured, what is not done |
| [docs/NEW_SITE_CAPTURE.md](docs/NEW_SITE_CAPTURE.md) | before taking a robot to a new place: which runs and topics to record |
| [docs/decisions/](docs/decisions/) | why it is designed this way |
| [CONTEXT.md](CONTEXT.md) | the words used |

## Licence

Code: Apache-2.0 ([LICENSE](LICENSE)). The office sample data, when released: CC BY 4.0, kept and marked apart.
