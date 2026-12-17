# Getting started: from your data to a scene

[繁體中文](GETTING_STARTED.zh-TW.md)

For someone who has data of a place and wants a simulation scene of it. What each grade asks is in the
[Site Scene Spec](SITE_SCENE_SPEC.md); how the data is laid out is in [INPUT_SPEC.md](INPUT_SPEC.md).

## 1. What you get

| Grade | What is in it | What data it takes |
|---|---|---|
| **Navigation** | Walls and everything that stands (with colliders), a Nav2 map, where a robot is put in. A robot can navigate in it | Shape: lidar or depth, and where the sensor was at each moment |
| **Full** | Also furniture piece by piece (chairs, tables, cabinets, doors), each movable, with mass and colliders | Also photos (to judge what each thing is) and depth (to measure heights) |
| **Overhead** | From a phone: walls, tables, chairs seen from above. What is low, or under a table top, is not found | A walk round with a phone that has lidar |

The output is USD; Isaac Sim loads it as it is.

## 2. Which kind of data you have

| From | How it becomes a source folder | How far it has been tried |
|---|---|---|
| Any robot on ROS 2 | `python -m site_twin from-rosbag BAG my_site --map MAP.yaml --body x0,x1,y0,y1` | A simulated robot recorded with `ros2 bag record` while Nav2 drove it round a five-stop patrol: converted at the first try, and its lidar is within 1.6% of the scene it was recorded in. Not yet tried on a recording made by a real robot |
| iPhone, iPad with lidar | `python -m site_twin from-phone polycam FOLDER my_site --body x0,x1,y0,y1 --lidar-height M` (the robot the scene is for) | Polycam, one office room 8 m long: builds and is placed on a robot's map; chair bases are not scanned whole |
| Anything else | Lay it out as INPUT_SPEC section 4 says (the office came in this way: a small robot, our own recorder, a converter written for it) | The office, to the full grade, 43 pieces |

**About ROS 2 recordings** (`pip install 'site-twin[rosbag]'`; ROS itself is not needed):

- The robot must have been localising while it was recorded (AMCL, or a SLAM in localisation mode): the recording
  has to hold `/tf` from `map` to `base_link`. With wheel odometry alone the pose drifts, walls come out bent and
  doubled, and nothing can put that right; a recording without the `map` frame is refused.
- Topics to record: `/tf`, `/tf_static`, the lidar (`LaserScan`, or a 3D lidar's `PointCloud2` with
  `--points TOPIC`, and `--nearest METRES` for its lower limit, which a point cloud does not carry); for the full grade also the camera's images and `CameraInfo`, and depth: a 3D lidar, or a
  depth camera's images (`--depth TOPIC --depth-info TOPIC`; 16UC1 in millimetres or 32FC1 in metres). Depth from
  a recording has only been tried on made-up data.
- Topics are found by message type; where there are several of a type they are listed, and `--scan`, `--image`,
  `--camera-info` name the one meant.
- `--map` is the Nav2 map the robot localised on; `--body` is the robot's outline in its own frame, in metres.
- Recording advice: go round each place at least twice, on different days if you can (passers-by and things moved
  drop out over several runs); keep two runs back as the exam; turn slowly.

A source folder:

```
my_site/
  site.yaml          how large the robot is, how high its lidar, how the sensors are mounted
  map/               the robot's map if it has one; otherwise one is drawn
  runs/<a run>/      poses, lidar, photos, depth
```

## 3. Install

```bash
python3 -m venv .venv && .venv/bin/pip install site-twin
.venv/bin/python -m site_twin get-people-model     # the model that masks people; fetched once
```

- Extras: `'site-twin[rosbag]'` to read ROS 2 recordings, `'site-twin[mcp]'` for the judging tools, `'site-twin[validate]'` to check the
  SimReady rules (Asset Conformance); for Asset Conformance also fetch NVIDIA's rules once: `python -m site_twin get-simready-rules` (needs git).
- To see it all run before you have data of your own: `python -m site_twin demo` fetches the office sample (237 MB,
  CC BY 4.0) and builds it; `--isaac` as for `build` adds the rest test and the route, `--from` takes another archive.
- Python 3.12 or later. Building needs no GPU and no Isaac Sim.

## 4. One command to the end: build

```bash
python -m site_twin build my_site out/my_site --exam RUN_X,RUN_Y
```

`build` runs every step in order, goes as far as what you have allows, and says what is wanting for the rest:

| You have | It gets to |
|---|---|
| lidar and a map | the navigation grade |
| also depth and photos | things cut out and their photos picked, waiting to be judged |
| also judgments (your own `judgments.json`, or a vision model set up) | pieces, the scene, checks Object Separability through Visual Completeness, the report |
| also an exam (`--exam`: runs not built from) | the lidar gap ratio, pieces checked against measurement, the route's stops |
| also Isaac Sim (`--isaac`) | the rest test, the route driven |

- Give the exam at least two runs: the first two measure the lidar gap (the first is the test, the two against
  each other are the yardstick), all of them check where the pieces are. A run the site is built from is no exam.
- **Which runs to keep as the exam matters.** Take the tested run from the same session as the runs you build
  from, before anything in the place is moved: then what differs is the scene's own error. Tested days later, the
  chairs people moved since are counted against the scene, and a yardstick of two runs days apart hides it again.
  The report gives the absolute gaps and the days between the runs beside the ratio; read them together.
- Without `--runs`, everything but the exam is built from. `--tops` adds runs looked at for table tops and for
  photos to judge from, not built from (a capture by day with the chairs pulled out sees more of a top, and its photos
  are the clearest).
- The model is set by environment: `SITE_TWIN_MODEL_URL` (the address up to `/v1`), `SITE_TWIN_MODEL` (its name),
  `SITE_TWIN_MODEL_KEY` where a key is wanted. Hosted services and Ollama, llama.cpp or vLLM on your own machine
  all speak this interface.
- Each step is printed as the command it is, so one that failed can be run again alone. A step done is not done
  again: stopped half way, or with a model, an exam or Isaac added since, the same command goes on from where it
  stood. `--from STEP` does that step and all after it again.
- The last condition, approval (Geometric Accuracy), is a person's, after reading the report:
  `python -m site_twin approve out/my_site DATE`.

The office takes 1 min 41 s from raw data to every check done (43 pieces, lidar gap ratio 0.92, a route of 21
stops all reached), and comes out the same as when built step by step.

Sections 5 and 6 describe the steps `build` runs, for when you want one alone or want to know what it does.

## 5. The navigation grade's commands

```bash
python -m site_twin nav my_site RUN1,RUN2,RUN3 out/my_site --name my_site
```

- More runs are better: only what most runs saw counts, so passers-by and things since moved drop out.
- Then see `checks` in `out/my_site/site.json`: Format Conformance (form) and Collision Completeness (collision and map agree) are checked at once.
- The lidar gap ratio (Scene Fidelity) is one more command and needs no simulator. Keep two runs back as the exam:

  ```bash
  python -m site_twin lidar out/my_site out/my_site my_site RUN3 RUN4   # along RUN3; RUN3 against RUN4 is the yardstick
  ```

  1.5 or less passes. `out/my_site/checks/lidar_gap.png` shows where they differ. (The second argument is a site
  built without the tested run; when the site itself was built without it, name the site twice.)

A phone's scan is in the phone's own frame. Where a robot's scene of the same place exists, place the scan on it
before building, so the two can be compared (INPUT_SPEC 4.8):

```bash
python -m site_twin place my_phone_scan RUN out/robot_site   # rewrites my_phone_scan; the originals are kept beside (.before-place)
```

## 6. The full grade: the program measures, someone judges

The order matters; each step uses the one before.

```bash
S=out/my_site
python -m site_twin candidates $S                      # 1. cut what stands clear of the walls into things
python -m site_twin views my_site $S                   # 2. pick the three photos that show each thing best; people are masked first
#   3. look at the photos and write what each thing is into $S/judgments.json (docs/JUDGMENTS.md)
python -m site_twin cloud my_site RUN1,RUN2 $S         # 4. measure each thing's height from depth (after step 3)
python -m site_twin pieces $S                          # 5. make an asset of each thing judged to be furniture
python -m site_twin assemble $S as_found               # 6. put the scene together
python -m site_twin measure $S my_site/runs/UNUSED_RUN # 7. check each piece's place and size against a run not built from
python -m site_twin check $S                           # 8. check the seven conditions on the pieces
python -m site_twin report $S                          # 9. a one-page report, $S/report.html
```

Where someone is needed:

- **Step 3.** The program can say "something stands here", not whether it is a chair, a table's leg or a column.
  A person, an assistant, or a vision model says; see [JUDGMENTS.md](JUDGMENTS.md).
- **How furniture looks.** For shapes like a chair's, a model generated from a photo can be put in `$S/looks/`;
  without one a box or "top on legs" stands in, and collides just as rightly.
- **Rest test (Physical Plausibility).** `python -m site_twin rest $S as_found --isaac ...`: the scene left alone in Isaac Sim for
  30 s, nothing springing apart or falling.
- **Route (Scene Fidelity).** `python -m site_twin route $S patrol --run my_site RUN --isaac ...`. It plans a path on the
  scene's own navigation map and drives a box of the robot's size along it; the stops are places the real robot
  was on that run, one every 3 m (or give your own: `--stops "x,y;x,y"`). It passes when every stop is reached
  and nothing was touched. It asks whether the scene can be driven, not how good a navigation stack is, so it
  needs neither ROS nor Nav2.
- `--isaac` is your Isaac Sim's `python.sh`, or `docker:NAME` for a running container with Isaac at `/isaac-sim`;
  or set `SITE_TWIN_ISAAC`. If you have a whole simulation of your own, run it and hand the result file to the
  same commands (`rest SITE SCENE RESULT`, `route SITE NAME RESULT`).
- **Approval (Geometric Accuracy).** After reading the checks: `python -m site_twin approve $S DATE`.

## 7. Looks, and furniture that moves in itself (optional)

After step 5 the scene works: collision, lidar and navigation are right, and everything is a block of colour. To
make it look like the place, do the two things below. They change only what is seen; measured places, sizes and
colliders stay.

**What the site is made of.** Write in `out/my_site/looks/site.json` what each class is made of, put the textures
in the same folder, and run `pieces` and `assemble` again. What is not named stays a block of colour.

```json
{
 "floor":  {"texture": "carpet.png", "metres": 1.0},
 "floors": [{"within": [0, 13.6, 11, 19.1], "texture": "plank.png", "metres": 1.2}],
 "wall":   {"texture": "paint.png", "normal": "paint_normal.png", "metres": 1.0, "skirting": {"high": 0.08, "rgb": [0.12, 0.12, 0.13]}},
 "glass_wall": {"opacity": 0.12, "roughness": 0.03,
                "frame": {"rail": 0.06, "post": 0.05, "every": 1.2, "rgb": [0.04, 0.04, 0.045]}},
 "kinds":  {"table": {"top": {"texture": "oak.png", "metres": 1.2}, "legs": {"rgb": [0.93, 0.93, 0.92]}}}
}
```

- `metres`: how large the texture is laid before it repeats. Make textures seamless, colour and grain only, no
  shadows or highlights.
- `floors`: where the floor is of more than one material, a rectangle each.
- `normal`: a normal map laid as the texture is, for a surface that is not flat to the light. `tools/look_paint.py`
  makes rolled paint for a wall (`paint.png`, `paint_normal.png`).

**A piece's shape.** A piece may wear a *look* (`looks/NAME/`): add `"look": "NAME"` to its judgment. A look may be
a model generated from a photo. Two tools, both run with Blender: `tools/look_from_glb.py` stands a generated model
upright and scales it to a height; `tools/look_parts.py` tells a chair's model into parts, a material each.
Measure a generated shape before using it: is the top's middle over the feet's middle, are sides that should be
equal equal? What is generated from a photo taken near the floor comes out leaning.

**Furniture that moves in itself.** Where a look is also cut into bodies with joints (`tools/chair_bodies.py`
does it for an office chair: casters, seat, back, arms), a scene may use the moving version for some pieces. In
the file given to `assemble --moves`:

```json
{"moves": [], "moving": {"within": [0, 6.3, 10.2, 10.5]}}
```

- `"moving"` is `"all"`, an area, or `{"pieces": ["name", ...]}`. Without it every piece is one body.
- The moving version is the piece's true size, so it is shifted to the nearest place clear of its neighbours;
  by how much is in `scene.json`.
- Which to use: for the lidar most like the real one, one body; for furniture that can be pushed and adjusted,
  the moving version.

### Class sizes

For office chairs, bar stools and door leaves some sizes are not measured but given by class (how wide a seat,
how high a stool, how high a door). Where your site differs, put a `classes.json` in the site folder with only
what changes:

```json
{"chair": {"seat_m": 0.45}, "stool": {"seat_high_m": 0.65, "side_m": 0.36}, "door": {"high_m": 2.0}}
```

The measures and their defaults are `CHAIR` and `DOOR` in `site_twin/piece.py` and `STOOL` in
`site_twin/inventory.py`. A measure that does not exist is refused.

## 8. How much data

The office, for reference:

- About 11 m by 18 m. The robot made 3 capture runs and 1 patrol; 3 more runs were kept as the exam.
- Photos: about 33,000 in the 4 runs built from, 63,000 with the 3 further runs; 238 were used for judging.
  Many are taken so that every piece is seen from a few sides.
- One build, without the Isaac tests, takes a few minutes.

## 9. Known limits

- **Glass.** A lidar, a phone's too, passes through it or measures it wrongly. Glass walls are told from photos.
- **Under tables, behind chairs.** A low robot does not see table tops, a tall one does not see under them. Data
  from both heights together is best.
- **What was not captured does not appear.** The scene holds only what a sensor saw; a stretch of wall nobody saw
  is marked not judged, not made up.
- **How true the places are depends on the source.** A robot localises itself; a phone's pose drifts slowly, and a
  large place is better scanned in parts.
- **Materials.** You prepare the textures and say what each class is made of (section 7); nothing is taken from
  the photos by itself.

## 10. Measuring a scene built otherwise

A scene need not be site-twin's to be measured. From ROS 2 recordings of the place, in one go:

```bash
site-twin compare scene.usd first_run.bag second_run.bag [--out DIR] [--body X0,X1,Y0,Y1]
```

The lidar and the camera are found in the bags by their message types (name them with `--scan`, `--points`,
`--image`, `--camera-info` where a bag holds several). The robot should have been localising on a map (AMCL, or
slam_toolbox in localisation mode). Bags without the `map` frame are taken where the wheels said the robot went
(odometry): then both runs are needed, and the route should come back where it started. Odometry that drifts a
little off on every run drifts alike on both, so the two runs agreeing says nothing of it; each run's first half is
therefore laid against its second, where both saw the same walls, and if they are more than 20 cm apart on average
the verdict is CANNOT TELL rather than a verdict on the scene. In a small room a slight drift stays under that and is
not caught. The same holds for any pair of runs further apart than the marks. The scene is
laid on what the lidar found unless it already stands on the robot's map, or `--placed X,Y,YAW` says where it
stands. You get the verdict in the terminal and `DIR/report.html`, one file to open anywhere: the boundary
deviation beside the two runs', a map of where they differ, the differences larger than between the two runs,
each on the photo that sees it best with every person in it filled solid. One bag alone is judged beside the
office sample's two runs, for reference only.

From a source folder (section 1), with what the scene says of itself:

```bash
python -m site_twin measure-scene scene.usd my_site RUN_A RUN_B --picture gap.png
```

It reports three things:

- **Format Conformance**: metres, Z up, a default prim. A scene that fails is measured all the same, read in the unit and
  axis it states.
- **Collision Completeness**: whether every mesh collides and has a class label. Where nothing in the scene is a
  collider, every mesh is taken to stand.
- **Scene Fidelity**: how far the boundaries a robot's lidar would find in the scene along run A are from those it
  found, beside the same between runs A and B. At most 5 cm in the mean and 15 cm at the 95th percentile passes.
  In `gap.png` grey is in both, red in the place only, blue in the scene only (as in compare's report).

Mind:

- The scene has to stand on the robot's map. If it does not, say where its origin is and how it is turned with
  `--placed=x,y,yaw` (metres, radians), or let it be found: `--placed fit` lays what the run's lidar found on the
  scene (two minutes for an office; it also says how much fits, and how much would turned otherwise). A scene in
  the wrong place gives a ratio in the tens. A fit is good to a couple of centimetres, and that much moves the
  ratio by a few hundredths.
- Run A must not be one the scene was built from. The program cannot know; it is yours to keep.
- Meshes, cubes, cylinders, capsules, cones and spheres are scanned. Any other kind of shape is not; the report says how many there are.
- The driven route is not part of this command.
