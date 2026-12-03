# Input Spec (draft 0.2)

[繁體中文](INPUT_SPEC.zh-TW.md)

**What data has to be at hand for site-twin to build a scene.** Whatever recorded it — a robot or a phone, any
software — data laid out as this says can be used. This spec is one end and the
[Site Scene Spec](SITE_SCENE_SPEC.md) the other: this is about what comes in, that about what comes out.

> Status: draft. Sources tried: a ground robot with a planar lidar (the office, to the full grade), a simulated
> robot with a planar and with a 3D lidar (navigation grade), a phone scan by Polycam (overhead grade), a ROS 2
> recording (`from-rosbag`).

## 1. Three kinds of data, and what each buys

| Data | With it | Without it |
|---|---|---|
| **A. Shape**: lidar or depth, and where the sensor was at each moment | Walls and obstacles, a navigation map: the navigation grade | Nothing can be built; this is the least |
| **B. Photos**, with the camera's calibration and where each was taken | What each thing is (chair, table, glass wall, door); furniture that can be moved piece by piece | One mass of obstacle, no furniture told apart |
| **C. Height**: a depth camera, ToF, a 3D lidar or a phone's lidar | How high table tops and seats are; a chair under a table told from the table | Heights by class, and chairs under tables not told apart |

A alone reaches the navigation grade. A, B and C together reach the full grade.

Besides, **data the scene is not built from** is wanted as the exam (section 6).

## 2. Three usual sources

| Source | A shape | B photos | C height | Mind |
|---|---|---|---|---|
| **Ground robot, planar lidar** | the lidar | the robot's cameras | the robot's ToF | The cameras are low: what is on a table is not seen |
| **Robot with a 3D lidar** | a slice of the 3D lidar | the robot's cameras | the 3D lidar itself | Much data |
| **Phone** (iPhone or iPad with lidar) | a slice of the scanned cloud | the phone's camera | the phone's lidar | No robot's map: see 2.1 |

### 2.1 How a phone differs

1. **No map comes with it.** A scan is a cloud and each photo's pose, in a frame of the phone's own. site-twin
   **draws the map** from the cloud: a slice at the height of the robot's lidar.
2. **Poses are in space.** A robot has x, y and heading; a phone in the hand also rises, dips and tilts. So a
   sensor's pose can always be written as a pose in space, and a robot's three numbers are the short form (4.3).
3. **Where the exam comes from.** Scene Fidelity compares with a real lidar. With a phone alone there is none: the condition
   can only be met against another phone scan, and the report has to say so, until a robot makes a run there.

Seen in a real scan (Polycam): the phone's own height drifts (10 cm over 8 m) and each frame tilts by a degree or
so, so the converter levels every frame by its floor, or the floor is taken for an obstacle. Walls and table legs
are scanned truly; black chair bases are not scanned whole.

## 3. Shared conventions

- **Units**: metres, radians, seconds.
- **Frame**: one frame for all the data. x and y on the floor, z up, the floor at z = 0. Angles are
  counter-clockwise from the x axis.
- **Time**: seconds since 1970 (Unix time), one clock for all the data.
- **A run**: one outing's records. A scene may be built from several runs, all in the same frame.

## 4. The folder

```
my_site/
  site.yaml            the site, the robot to be simulated, the sensors (4.1)
  map/                 if there is one; otherwise site-twin draws it (4.2)
    map.pgm  map.yaml
  runs/
    <run name>/
      poses.csv        where the sensor (or the robot) was at each moment (4.3)
      scans.npz        the lidar, planar or 3D (4.4)
      photos/          the photos
      photos.csv       which camera took each, and when (4.5)
      depth.ply        depth as a point cloud (4.6)
      depth/           or as frames, with depth.csv
```

### 4.1 site.yaml

The numbers are examples.

```yaml
name: office
robot:                                 # the robot to be put into the simulation; need not be the one that captured
  body: [-0.15, 0.237, -0.12, 0.12]    # its outline: how far back, front, right and left of its middle
  lidar_height: 0.10                   # how high its lidar is: the map and the collision are cut at this height
start: [1.48, 1.33, 0.0]               # where the robot is put into the scene (x, y, heading)
# dock: [0.88, 1.33, 0.0]              # or its dock: site-twin finds room to turn ahead of it for the start
sensors:                               # each sensor's mount on the carrier: x y z, yaw pitch roll
  lidar: {mount: [0.0, 0.0, 0.10, 0, 0, 0]}
  front:
    width: 1280
    height: 720
    K: [...]        # 3x3 intrinsics, as OpenCV has them
    D: [...]        # distortion coefficients, as OpenCV has them
    mount: [0.10, 0.0, 0.075, 0.0, 0.037, 0.008]
```

A phone: `sensors` holds the phone's camera and depth sensor, without `mount` (each photo's and each depth
frame's pose is in photos.csv and depth.csv themselves: 4.7).

### 4.2 The map

- Where the robot has a map, give it: `map.pgm` and `map.yaml` as ROS Nav2 has them. All the data is in this
  map's frame.
- Where there is none (a phone), give none. site-twin cuts a slice at `lidar_height`:
  - with depth frames and their poses, by the rays: what is occupied and what is free are both known;
  - with a cloud alone (`depth.ply`, no poses): a cell with points at that height is occupied; a cell where the
    cloud has floor and nothing between the floor and that height is free. A cloud with its floor removed cannot
    say what is free.

### 4.3 Poses: poses.csv

At least one a second, in one of two forms:

- **Ground robot**: `t, x, y, yaw`. The sensors' poses follow from the mounts in site.yaml.
- **In space** (a phone, a drone, anything held): no poses.csv. The pose is in each row of photos.csv and
  depth.csv (`x, y, z, qx, qy, qz, qw`: 4.7), since such a device notes a pose with every shot.

### 4.4 Lidar: scans.npz

| Kind | Content |
|---|---|
| Planar lidar, scans as they came | `t` (each scan's time), `angle_min`, `angle_step`, `ranges` (each beam's range in each scan; 0 where nothing was met) |
| 3D lidar | `t` (each sweep's time), `counts` (points in each sweep), `points` (all sweeps' points end to end, in the sensor's own frame, x y z) |
| Already counted into cells | `hits`, `free` (how often each cell was hit, and passed through); 5 cm cells |

A 3D lidar is both A and C: a slice at `robot.lidar_height` (5 cm above and below) serves as a planar lidar, and
all the points measure heights. What stands lower than that slice and at least 0.1 m high (a cone, a kerb, a wheel
stop: the lidar looks over it, and it is in the robot's way all the same) is found from the same points and built
into the structure as high as it stands. Two things to know:

- **Sweeps taken while the robot turned fast are not used** (over 0.2 rad/s). A sweep takes a tenth of a second
  and its points carry no times of their own; in a turn they smear, by up to 1 m at 20 m.
- **"Free" counts only where a ray really crossed the slice.** A lidar mounted above the slice looks down at a
  slant, and over the floor it passes on its way it has not seen the slice.

The lidar's mount is `mount` in site.yaml (x y z and its turning); one mounted askew or upside down is given by a
matrix `R` and an offset `t`. `range: [nearest, farthest]` may be added: returns nearer (off the robot's own
body, say) or farther are not used. With no farthest given, returns are used up to 5 m, as far as a ray is traced
free: farther off, a pose a little out puts a return cells away from the wall it met.

Of scans already counted into cells the scans themselves are gone. To measure the lidar gap (Scene Fidelity) the lidar then
has to say three more things, so that site-twin can scan the scene the same way: `sees: [from, to]` (the
directions it sees, radians, in its own frame), `step` (radians between beams), `every` (seconds between scans
counted). Scans as they came, and a 3D lidar, need none of this.

### 4.5 Photos

- JPGs in `photos/`.
- A row each in `photos.csv`: `file, camera, t`. Where it was taken follows from poses.csv by time, and the
  camera's mount.
- Whoever recorded may know a truer pose for each photo (turning on the spot, one pose a second is too few): three
  more columns `x, y, yaw`, where the camera was on the floor and which way it looked. Given, they are used.
- **People are masked by site-twin** (the detector's model is fetched once: `python -m site_twin
  get-people-model`). Photos may come in as taken. The first thing done with one is to mask the people in it, and
  whatever is shown to a person, given to a model to judge, or kept with a site is the masked one. The originals
  are not copied elsewhere and do not leave the machine.

### 4.6 Depth

| Kind | Content |
|---|---|
| Point cloud | `depth.ply`, each point x, y, z in the shared frame |
| Depth frames | a file a frame in `depth/` (16-bit PNG, millimetres) and `depth.csv` (`file, camera, t`, with `x, y, yaw` if known: where the **robot** was at that frame, the sensor following by its mount); the camera's calibration in site.yaml |

A depth sensor in site.yaml may say two more things: `depth: range` (each pixel is the distance along its ray;
without it, the depth along the lens's axis) and `range: [nearest, farthest]` (0.05 to 3 m unless said; beyond is
not used). Its mount may be a matrix `R` and an offset `t` instead of the six numbers.

A phone scanning app usually gives a cloud outright.

### 4.7 A sensor held in the hand (a phone)

- A phone has no robot and no map: `map/` and `poses.csv` may both be left out.
- Each row of `photos.csv` and `depth.csv` carries its own pose in space: `x,y,z,qx,qy,qz,qw`, the pose of the
  lens's optical frame (x right, y down, z ahead) in the site's frame. Where there is a `qw` column this is what
  is read, and no mount.
- The site's frame is z up, the floor at z = 0, metres. An app's own frame (ARKit has y up) is turned by the
  converter.
- Without `map/` the map is drawn from the runs themselves: the depth frames cut at `robot.lidar_height`;
  occupied where most runs say so, free where they say free, unknown where none saw.
- There is no dock, so `site.yaml` gives `start`.
- **One scan is one source.** Each scan's origin and heading are the phone's own; two scans are not two runs of
  one source. To share a frame with other data, place it (4.8).

### 4.8 Placing a source that has a frame of its own on a site already built

A phone's source does not line up with a robot's map. To compare a scene built from it with the robot's, or to
use a robot's run as its exam, place it first:

```bash
python -m site_twin place SOURCE RUN BUILT_SITE
```

- What it does: finds the turn and shift that put the cells this source found occupied on the site map's
  obstacles as far as can be, and rewrites every photo's and depth frame's pose in the source (and the points of
  `depth.ply`) accordingly.
- **It rewrites the source's files.** Each file changed is kept as it was beside it (`.before-place`). Broken
  off half way, it first puts back and then does over. A source is placed once.
- It prints two shares: how many cells fall on the map once placed (`share_on_the_map`), and the most that some
  other turn would give (`share_turned_otherwise`). Two close numbers mean the room fits about as well one way
  round as the other, and the result is not to be trusted.
- Only for sources without `map/` whose poses are in space.

## 5. How much is enough

From the office; not a rule:

- **Shape**: everything to be built has to be scanned. Each place by two runs at least, or one run's noise is not
  filtered out.
- **Photos**: each thing sharp from two sides at least. The office was judged from some 230 photos; most of the
  tens of thousands taken were never used.
- **Height**: furniture whose height is to be measured has to be seen from above its top.
- **Best with nobody about and nothing moved**, and the runs taken close together in time. Chairs shifted
  overnight stack up into a lump.

## 6. The exam: a run the scene is not built from

At least one run is kept as the exam only. It answers two things:

- how far the lidar in the simulation is from the real one (Scene Fidelity);
- whether the pieces are where and as large as they are (Geometric Accuracy).

Its form is that of any run, and it needs only A. Best is the lidar of the kind of robot to be simulated; without
one, see 2.1, point 3. For the lidar gap ratio a second such run is wanted as the yardstick.

## 7. What this spec does not hold

These are not data but things someone does while building, laid down elsewhere:

- judging what each thing is ([JUDGMENTS.md](JUDGMENTS.md));
- models of how furniture looks (generated apart, from a photo);
- a person's approval at the end.
