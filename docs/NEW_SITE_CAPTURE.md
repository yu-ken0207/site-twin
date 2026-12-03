# How to record a new place

[繁體中文](NEW_SITE_CAPTURE.zh-TW.md)

For whoever takes a robot to a new place to record it. Recorded this way, one command back home builds the scene
and gives those of the sixteen metrics that need no further visit. The reasons are in the
[fidelity framework](FIDELITY_FRAMEWORK.md).

## What to know before going

| Have ready | Why |
|---|---|
| The robot's outline (how far its front, back, left and right are from its middle, in metres) | A 3D lidar sees the robot's own body, and the outline is what leaves those returns out; the route test uses it too |
| The lidar's nearest range (metres) | A point cloud message does not carry it; without it the ring of returns at the nearest range is taken for obstacles. With no farthest range given, returns are used up to 5 m |
| A Nav2 map already made (`map.yaml`) | The robot localizes on it, and the scene's coordinates are the map's |
| One fixed patrol route (some stops, always in the same order) | Every comparison assumes the same route |

## Which runs to record

Six at least, all on **the same route**. The first five are recorded in one stretch during which **nobody moves
anything** in the place (after hours, one after another).

| Run | What it is for | Mind |
|---|---|---|
| 1, 2, 3 | Building the scene | For the full grade at least one of them carries a camera and depth |
| 4 | The tested run: the scene is accepted against it | Never used to build the scene |
| 5 | The test–retest baseline: compared with run 4, it is what the robot differs by from itself | The same route as run 4; two runs of different routes differ by more than ten percentage points |
| 6 (three days later or more) | Scene drift | The same route; the place in ordinary use, not tidied |

For task-level fidelity, keep the patrol records of runs 4 to 6 (whether each stop was reached, when, and the
track driven); the same route is then driven in the scene, as many times on that side as on this, and at
least 8 on each. What the place differs by from itself is the yardstick: with 4 runs of the simulated garage the
leg turning back went the same way all four times and gave 6 cm, and 4 more showed it to be 22 cm. Where the
place has too few, more days of ordinary patrols make them up.

## The topics of each run

With `ros2 bag record`:

- `/tf` and `/tf_static`: the whole chain from `map` to the robot's body (localization running).
- The lidar: a `LaserScan`, or a 3D lidar's `PointCloud2`.
- For the full grade also: the camera's images and `CameraInfo`, the depth images and their `CameraInfo` (or the 3D
  lidar as the depth).

Avoid the hours when people are in the pictures. Where they are, people are masked before a photo is shown to
anyone or to a model, but the original files do not leave the machine that recorded them.

## Back home

```
# each run converted once
python -m site_twin from-rosbag BAG SOURCE --map map.yaml --body X0,X1,Y0,Y1 --name PLACE --run run1 \
    [--points CLOUD_TOPIC --nearest NEAREST_RANGE] [--image TOPIC --camera-info TOPIC --depth TOPIC --depth-info TOPIC]

# one command builds it through
python -m site_twin build SOURCE SITE --runs run1,run2,run3 --exam run4,run5 --later run6 [--isaac docker:NAME]
```

Then read `SITE/report.html`: which of the ten conditions pass, what the other metrics came to, and which are not
measured yet.

## What is still wanting after that

These need someone on the spot or the robot itself, and the build does not do them:

- Object recall and precision: somebody counts how many pieces of each kind there are.
- Physical parameter fidelity: weighing, and measuring the force to push.
- Articulation fidelity: measuring a door's hinge and how far it opens.
- Sensor model fidelity: the robot standing some seconds before glass and before a shiny surface, recording its lidar.
- Robot model fidelity: the robot driving a set of straight lines, turns and hard stops.

## Faults already met

- Four runs are too few for the test–retest baseline of task-level fidelity; see above.
- Two runs of different routes are no baseline for each other.
- Accepting a scene against a run made days later counts the place's own changes as the scene's faults (the
  office's boundary deviation went from 4.7 cm to 5.3 cm in three days).
- A 3D lidar that reaches far (tens of metres): with no farthest range in site.yaml, returns are used up to 5 m.
  Far returns leave stray cells beside walls (found on the simulated garage).
- A robot whose lidar is mounted higher than 1 m: the scene's walls are raised over the lidar by themselves.
- A large place (over a hundred metres) takes some ten minutes to build to the navigation grade.
- `ros2 bag record` in the background is ended with SIGTERM; it ignores SIGINT.
