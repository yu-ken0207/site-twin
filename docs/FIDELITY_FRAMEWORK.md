# How a scene's fidelity is measured (working summary)

[繁體中文](FIDELITY_FRAMEWORK.zh-TW.md)

What was settled in discussion on 25 Nov 2026, in one place. What is decided is also kept as a decision record
([sixteen metrics](decisions/sixteen-metrics-all-measured-on-room-b.md)) and in the spec
([Site Scene Spec](SITE_SCENE_SPEC.md)); this is the whole picture, with what is not done and not decided yet.

## 1. Aim and place

- Aim: to matter in the field of digital twins.
- Place: an acceptance standard for "when is a simulated scene of a real place good enough", with a reference
  implementation that meets it.
- The gap, confirmed in the literature: NVIDIA's SimReady governs a scene's structure, USIBD's LOA its geometric
  accuracy; nobody has set a standard for whether a scene is like the place to a robot's sensors. NVIDIA has
  published sensor validation for DRIVE Sim only, and no method for validating a scene in Isaac Sim.

## 2. Naming

- No codes (the former N1 to F7 and the decision records' numbers are gone).
- A metric goes by the name a paper would use, defined where it first appears.

## 3. Sixteen metrics

All of them are to be measured, and what cannot be is left for later; whether
grades are shown outside is decided once they are. The range is narrowed to the office's room B (map coordinates
x −0.3 to 10.2, y 6.3 to 10.5; 11 pieces: 7 office chairs, a meeting table, a desk, a cabinet on casters, a glass
door).

| Group | Metric | What it asks | State |
|---|---|---|---|
| A. Asset conformance | Format Conformance | Are the units, the axes and the files laid out by the rules | Measured, passes |
| | Collision Completeness | Does all that is seen collide, and agree with the navigation map | Measured, passes |
| | Object Separability | Is each piece of furniture a body of its own | Measured, passes |
| | Asset Conformance | Is each piece SimReady | Measured, passes |
| | Semantic Labeling | Does each thing carry the label of its kind | Measured, passes |
| | Reconfigurability | Can a piece be moved alone, a door opened and shut | Measured, passes |
| | Physical Plausibility | Has it mass and friction, and does it stay put left alone | Measured, passes |
| | Visual Completeness | Is every piece seen | Measured, passes |
| B. Content completeness | Coverage | How much of the range declared is in the scene | Measured (section 5.1) |
| | Object Recall / Precision | How many pieces of the place are missing, how many the scene has too many | The scene's side counted; the truth awaits a count on the spot |
| | Semantic Accuracy | Are the kinds labelled right | Measured against a person's judgment (section 5.1) |
| C. Geometry and sensing | Geometric Accuracy | Are each piece's place and size right | Measured, passes (furniture 5 cm; chairs 11 cm in place, 18 cm in size) |
| | Sensor-level Fidelity | Does the robot scan in the scene what it scans on the spot | Measured, passes (section 4) |
| | Appearance Fidelity | Do the pictures look like the photos | Figures from an earlier picture layer (section 5.3) |
| | Sensor Model Fidelity | Does the lidar meet glass and mirrors as the real one does | A first look from records kept (section 5.4); the rest needs the robot before glass |
| D. Physics and mechanism | Physical Parameter Fidelity | How far are weight and friction from the real ones | Not done; needs weighing on the spot |
| | Articulation Fidelity | Are a door's hinge and swing right | Not done; needs measuring on the spot |
| E. Behaviour | Task-level Fidelity | Does the same task come out the same in the scene and on the spot | Measured (section 5) |
| | Perception Consistency | Does a model read the same from pictures of the same spot | Not done; needs the picture layer |
| | Robot Model Fidelity | Are the robot's speed and acceleration the real robot's | Not done; needs the robot driving standard motions |
| F. Currency | Scene Drift | How far is the scene from the place as it is now | Measured (section 5.2); reported, with no threshold |

Group A is about whether the scene can be used at all, and compares nothing with the place. B to F are about the
distance from the place. Robot Model Fidelity is no condition on a scene, but it enters Task-level Fidelity, so it
is measured with the rest.

## 4. Sensor-level fidelity (settled)

Three quantities are given, and the first decides:

- **Occupancy Boundary Deviation**: from each cell the scene's scan and the real scan found occupied to the
  nearest cell the other found occupied, both ways. The mean and the 95th percentile, in centimetres. Where the
  other has nothing within 50 cm, it counts as 50 cm.
- **LiDAR Occupancy Discrepancy**: the cells one found occupied where the other saw free floor with nothing
  occupied within 10 cm, as a share of the cells either found occupied.
- **Normalized Discrepancy**: the discrepancy divided by the test–retest baseline.

**Test–retest Baseline**: the same three quantities between two real runs of the same route in the same state.

**Threshold**: a boundary deviation of at most 5 cm in the mean and at most 15 cm at the 95th percentile. 5 cm is
a cell, and what Geometric Accuracy allows furniture; 15 cm is near what it allows a chair; neither exceeds the
robot's localization error in this office (7 cm in the median). Set on the office alone; the simulated garage gives
figures in the same range ("A second place" below), and they are looked at again when a second real place comes.

**Which run is the tested one**: the one in the state the scene was built in, not used to build it, and on the
baseline's route.

Figures (tested on the patrol of the morning after the scene's runs):

| | Boundary deviation, mean | 95th percentile | Discrepancy | Normalized |
|---|---|---|---|---|
| Whole office, scene against real | 4.66 cm | 14.1 cm | 1.40% | 3.5 |
| The same, each chair on its feet (2026-12-04, [EVIDENCE.md](EVIDENCE.md) section 9) | 4.70 cm | 14.1 cm | 1.68% | 4.2 |
| Whole office, baseline | 1.31 cm | 5.0 cm | 0.40% | 1 |
| Room B, scene against real | 4.6 cm | 14 cm | 2.58% | 13.7 |
| Room B, baseline | 1.4 cm | 5 cm | 0.19% | 1 |
| Room B, three days later | 4.8 cm | 14 cm | 2.97% | 12.3 |

What was learnt on the way:

- "Any two real runs as the baseline" mixed two questions: is the scene built right, and has it gone out of date.
  Two runs days apart differ by 2 to 4%, two of the same evening by 0.2 to 0.4%, and the same scene's ratio can be
  anything from 0.3 to 3.5.
- The baseline has to be of the same route. Two real runs of different routes differ by 13 to 17%.
- A ratio is no threshold: the robot repeats itself so well (0.2%) that the ratio runs into the teens. Centimetres
  mean something.
- The office passes narrowly. Chairs made to one shape a kind are about this good.

### A second place: the simulated garage (25 Nov 2026)

An underground garage about 150 m by 100 m in simulation, a Nova Carter whose 3D lidar is 1.01 m up, driven by Nav2
out and back four times. Built to the navigation grade (the structure), run 3 the tested one, runs 3 and 4 the
baseline. Nothing moves in the simulation: all four runs are of one state.

| | Boundary deviation, mean | 95th percentile | Discrepancy | Normalized | Within the threshold |
|---|---|---|---|---|---|
| Built from one run (run 1) | 4.91 cm | 11.2 cm | 1.01% | 3.0 | yes |
| Built from two runs (1 and 2) | 4.70 cm | 10.0 cm | 0.26% | 0.8 | yes |
| Baseline (run 3 against run 4) | 1.11 cm | 5.0 cm | 0.33% | 1 | |

The route driven in the scene: all 47 stops reached, nothing touched. The garage is at the navigation grade. Built
from two runs with the route test in 4.3 minutes.

What it shows:

- The two places give figures in one range. A place ten times the size, another robot and another lidar: 4.70 cm
  built from two runs (the office 4.66 cm), a baseline of 1.11 cm (the office 1.31 cm).
- One run more brings the discrepancy from 1.01% to 0.26%, and the boundary deviation only from 4.91 cm to 4.70 cm.
- The normalized discrepancy is 0.8 here, 3.5 in the office and 13.7 in room B: scenes that pass alike differ more
  than ten times over in the ratio, which again is no threshold.
- The limit: the garage is simulated, its sensor has no real noise and the place does not change. It is a first
  sign that the marks carry to another place, until a second real one.

**These figures were corrected once.** Earlier the same day one run gave 6.18 cm and 15.8 cm (failing) and two
runs 4.25 cm and 11.2 cm (passing), read then as "one run is not enough". Task-level fidelity then found cells
strewn beside the scene's walls (section 5): this lidar's returns from as far as 90 m were all used, and a pose a
little out puts a far return cells away from the wall it met. With returns used up to 5 m where no farthest range
is given (as far as a ray is traced free), one run passes too. The earlier failure was mostly the noise of far
returns, not the number of runs. The office's lidar gives its range (10 m), and its figures did not change.

## 5. Task-level fidelity

Each stop of a route is a point of data; it is not a comparison of several algorithms.

| Metric | Definition |
|---|---|
| Goal-reach Agreement | The share of stops whose outcome is the same in the scene and on the spot |
| Traversal-time Correlation | Pearson's r of the time to each stop, one side against the other |
| Localization Error Gap | The difference of the two sides' absolute trajectory errors |
| Path Deviation | The mean distance between the paths driven on the two sides |

- Navigation and localization first; "seeing things" (Perception Consistency) waits for the picture layer.
- The limit: the real robot's navigation is its maker's and the scene's is Nav2, so the software's difference
  enters, and a report has to say so. The localization error gap and the path deviation are given apart, the
  former depending less on the software.
- The office patrol has 5 stops only; many days' patrols are taken together for points of data.
- Known already: eight scenes made wrong on purpose, each patrolled three times by Nav2, are not told apart by how
  many stops were reached (as found 14/15, the altered ones 11 to 13, in no order of how far they were altered). So
  reaching or not is not enough.
- A threshold was set on 26 Nov 2026, provisionally: every stop's outcome the same, and the path deviation over
  what the place differs by from itself at most 10 cm in the mean and 25 cm on any leg. Set on five cases and
  written in the spec; the literature has no figure to take.

### First figures (25 Nov 2026)

Eight real patrols (the scheduled ones from the evening of 21 Nov to the morning of 25 Nov) against three in the
scene (Nav2), the same office route of 5 stops. Both sides recorded by the cockpit, in one format. The command is
`python -m site_twin task-fidelity`.

| Metric | Figure |
|---|---|
| Goal-reach agreement | all 5 stops agree (1.0) |
| Traversal-time correlation | 0.989 (5 points) |
| Traversal time, scene to real | the scene 8% faster |
| Path deviation | 26 cm (18 cm between the real robot's own runs) |

| Stop | Reached, real | Reached, scene | Time, real (s) | Time, scene (s) | Path deviation | Between real runs |
|---|---|---|---|---|---|---|
| Printer corner | 7/8 | 3/3 | 37.7 ± 7.6 | 34.7 | 20 cm | 15 cm |
| North–south aisle | 8/8 | 2/3 | 51.8 ± 9.3 | 56.4 | 28 cm | 28 cm |
| Meeting room (room B) | 6/8 | 3/3 | 70.5 ± 12.1 | 60.0 | 48 cm | 20 cm |
| East desks (middle) | 8/8 | 3/3 | 116.4 ± 11.9 | 97.8 | 28 cm | 23 cm |
| East desks (east) | 8/8 | 3/3 | 13.5 ± 1.1 | 17.3 | 6 cm | 4 cm |

How to read it:

- A correlation of 0.989 is high, but mostly because the legs differ in length (the long one is long on both
  sides); it is no proof that the scene is like the place. There are 5 points. Either the distance is taken out and
  speeds compared, or more stops are needed.
- At four stops of five the path deviation is about what the real robot differs by from itself; the meeting room
  alone stands out (48 cm against 20 cm), and it is also where the real robot failed twice in eight and the scene
  never in three. The difference gathers at one stop, worth looking into: is something missing from the scene, or
  is it the two sides' software.
- The localization error gap is not measured: the real robot has no ground truth. The residual of the lidar's
  scans against the map could stand in for it, and both sides can compute that.
- The scene was driven three times only; it is to be as many as the real side.

### Eight against eight, reaching judged by one rule (25 Nov 2026)

The scene driven up to eight times (the simulator only; the real side was not asked for anything). A stop counts
as reached, on both sides, when the leg to it ends within 30 cm of it.

| Metric | Figure |
|---|---|
| Goal-reach agreement | all 5 stops agree (1.0) |
| Traversal-time correlation | 0.979 |
| Traversal time, scene to real | the scene 5% faster |
| Path deviation | 22 cm (18 cm between the real robot's own runs) |

| Stop | Reached, real | Reached, scene | Time, real (s) | Time, scene (s) | Path deviation | Between real runs | Real ends short by | Scene ends short by |
|---|---|---|---|---|---|---|---|---|
| Printer corner | 7/8 | 8/8 | 37.7 ± 7.6 | 36.5 | 20 cm | 15 cm | 10 cm | 21 cm |
| North–south aisle | 8/8 | 7/8 | 51.8 ± 9.3 | 59.2 | 27 cm | 28 cm | 6 cm | 21 cm |
| Meeting room (room B) | 7/8 | 8/8 | 73.4 ± 13.2 | 59.0 | 33 cm | 20 cm | 12 cm | 23 cm |
| East desks (middle) | 8/8 | 7/8 | 116.4 ± 11.9 | 105.2 | 27 cm | 23 cm | 8 cm | 27 cm |
| East desks (east) | 8/8 | 8/8 | 13.5 ± 1.1 | 19.5 | 5 cm | 4 cm | 11 cm | 21 cm |

- Each side misses about one stop in twenty (2 of 40 real, 2 of 40 in the scene): the same rate, at different
  stops.
- At four stops the path deviation is within 1.3 times what the real robot differs by from itself; the meeting
  room, at 1.7 times, is the only one that stands out.
- In the scene every stop ends about 21 cm short of its goal, on the spot 6 to 12 cm: the navigation software's
  difference, the same at all five.
- Traversal time: four stops in the scene are within one standard deviation of the real ones; the shortest leg
  (13.5 s against 19.5 s) differs most, perhaps because Nav2 is slower to set off and to settle at a goal.

### What the meeting-room stop turned out to be (25 Nov 2026)

From the records the cockpit had already kept, the robot not used. People and screens were masked in the photos
before they were looked at.

The two real patrols that did not get there were both stopped by things that move, which the lidar hardly sees:

- **The evening of 24 Nov**: the robot stopped in the aisle outside the meeting room and did not go in. The photo
  shows the glass door straight ahead, shut or ajar. That run's lidar found nothing more at the doorway (the glass
  door was not scanned).
- **The evening of 23 Nov**: the robot got to 25 cm from the stop and was stuck. The photo shows, very near and
  straight ahead, the chrome five-star base of a chair that had been moved beside the stop. The lidar found 5 cells
  more there.

So these two are not the scene built wrong but the place in another state (a door, a chair): scene drift, and
sensor-level fidelity missed both: a planar lidar 10 cm up did not scan that glass door, and got a few cells off a
chair's base standing this near. The task level does measure it. Glass and chrome are not always missed: the
office's glass walls are mostly scanned (section 5.4; they have a frame at the foot), so whether they are depends
on distance, angle and whether there is a frame. It also shows that Sensor Model Fidelity (how the lidar meets
glass and shiny metal) is no extra.

On 17 Dec 2026 a chair with the same chrome base, put half a metre from the route, was seen plainly by the lidar
([EVIDENCE.md](EVIDENCE.md), section 10). So chrome is not always missed; the 5 cells of 23 Nov may be down to the
base standing so near, or to the way its feet pointed, which is not tested.

Where the scene and the place are driven differently, it is the two sides' navigation software:

- In the meeting room the real robot goes round the north of the table and shuffles near the stop; Nav2 in the
  scene goes round the south and arrives in one go. Most of the 48 cm of path deviation is this.
- "Reached" does not mean the same: the real robot ends 3 to 11 cm from the stop, Nav2 in the scene counts 20 to
  23 cm as reached. The real run of 23 Nov, 25 cm short and called stuck, would have been reached by Nav2's rule.

Two corrections to the method:

- Goal-reach agreement is judged by one rule on both sides ("within so many centimetres of the stop"), not by
  what each side's software said.
- A stop hard against furniture makes the outcome depend on the navigation software. A report marks such stops.

### Task-level fidelity at a second place: the simulated garage (25 Nov 2026)

The garage scene site-twin built was put back into the simulator: the same Nova Carter and the same Nav2 settings,
on the scene's own map. The garage itself and the scene were each driven 4 times, one route of 8 stops (4 out, 4
back). A stop counts as reached within 50 cm of its goal (this robot's Nav2 allows 45 cm).

| Metric | Figure |
|---|---|
| Goal-reach agreement | all 8 stops agree (1.0) |
| Traversal-time correlation | 0.979 (8 points) |
| Traversal time, scene to place | 0.2% apart |
| Path deviation | 22 cm (6 cm between the place's own runs) |

| Stop | Reached, place | Reached, scene | Time, place (s) | Time, scene (s) | Path deviation | Between the place's runs |
|---|---|---|---|---|---|---|
| 1 (setting off, into the lane) | 4/4 | 4/4 | 23.0 ± 2.2 | 21.8 | 18 cm | 18 cm |
| 2 (round a wall's corner) | 4/4 | 4/4 | 21.5 ± 0.1 | 22.2 | 62 cm | 5 cm |
| 3 (straight) | 4/4 | 4/4 | 17.6 ± 0.0 | 17.4 | 8 cm | 4 cm |
| 4 (straight) | 4/4 | 4/4 | 18.2 ± 0.1 | 18.5 | 9 cm | 3 cm |
| 5 (turning back) | 4/4 | 4/4 | 25.1 ± 0.2 | 24.5 | 15 cm | 6 cm |
| 6 (straight) | 4/4 | 4/4 | 17.4 ± 0.1 | 17.3 | 7 cm | 3 cm |
| 7 (back round the same corner) | 4/4 | 3/4 | 21.5 ± 0.1 | 22.2 | 43 cm | 5 cm |
| 8 (back at the start) | 4/4 | 4/4 | 16.5 ± 0.1 | 16.6 | 15 cm | 4 cm |

How to read it:

- Both sides are one robot and one navigation software, so the office's "different software" is gone: both end 43
  to 48 cm short of the goal, and each leg's time differs by about a second.
- The path deviation gathers on the leg round the wall's corner (62 cm going, 43 cm coming back); the other six
  legs are 7 to 18 cm.
- The cause is the scene's own navigation map. With each side's paths drawn on its own map: the place's map has
  clean walls; the scene's has thicker ones with stray occupied cells up to half a metre off them, so Nav2 keeps
  farther from the corner and swings wide.
- The same scene's boundary deviation is 4.25 cm, within the threshold. A mean hides a few stray cells, and the
  task level shows them. It is a second case of "sensing alone is not enough" (the first being the office's
  meeting-room stop), and it points at what the builder has to mend: stray cells beside walls are to be cleared.
- The limit: both sides are simulated, without sensor noise, and driven 4 times only.

**After mending it (the same day).** Both causes mended (far returns; cells half a cell off the map's left rows
undrawn), the scene rebuilt and driven 4 times again, against the same 4 runs of the place:

| | Before | After | Between the place's own runs |
|---|---|---|---|
| Path deviation, mean of the eight legs | 22 cm | 9.5 cm | 6 cm |
| Stop 2 (round a wall's corner) | 62 cm | 12 cm | 5 cm |
| Stop 7 (back round the same corner) | 43 cm | 10 cm | 5 cm |
| Stop 5 (turning back) | 15 cm | 21 cm | 6 cm |
| Stops reached in the scene | 31/32 | 32/32 | |
| Occupancy boundary deviation | 4.25 cm | 4.70 cm | |
| LiDAR occupancy discrepancy | 1.69% | 0.26% | |

- The task level pointed at a fault, the builder was mended, and the task level confirmed it: one round done.
- The boundary deviation is within the threshold before and after, and its mean is a little larger after; what
  moved is the discrepancy (1.69% to 0.26%). For stray cells the discrepancy is more telling than the mean of the
  boundary deviation.
- The largest left is the leg turning back (21 cm), looked into next.

**The leg turning back, and a correction to the set-up (the same day).**

Looking into the leg turning back showed a hole in the first two rounds' set-up: this navigation stack reads a
second map for planning, its file name fixed in the launch file, so the scene's side had been planning on the
place's map all along and used the scene's own map for localization only. "The scene's navigation map made Nav2
swing wide" is to be read as: the stray cells acted through the scene's colliders (met by the robot's lidar as it
drove) and through localization, not through the static map the planner reads. Before and after the mending were
compared under one set-up, and the improvement (22 cm to 9.5 cm) stands.

With the scene's side planning on the scene's own map as well, and each leg's planned path recorded, 4 patrols on
each side again:

| Metric | Figure |
|---|---|
| Goal-reach agreement | all 8 stops agree (1.0) |
| Traversal-time correlation | 0.925 |
| Traversal time, scene to place | the scene 5% faster (one U-turn in the place took 57 s, the others about 25) |
| Path deviation | 10.6 cm (9.5 cm between the place's own runs) |

| Stop | Reached, place | Reached, scene | Path deviation | Between the place's runs | The two sides' planned paths apart |
|---|---|---|---|---|---|
| 1 | 4/4 | 4/4 | 17 cm | 19 cm | 6 cm |
| 2 (round a wall's corner) | 4/4 | 4/4 | 15 cm | 9 cm | 18 cm |
| 3 | 4/4 | 4/4 | 5 cm | 6 cm | 6 cm |
| 4 | 4/4 | 4/4 | 6 cm | 5 cm | 16 cm |
| 5 (turning back) | 4/4 | 4/4 | 19 cm | 22 cm | 4 cm |
| 6 | 4/4 | 3/4 | 8 cm | 5 cm | 5 cm |
| 7 (back round the corner) | 4/4 | 4/4 | 12 cm | 7 cm | 11 cm |
| 8 | 4/4 | 4/4 | 5 cm | 3 cm | 3 cm |

What the leg turning back turned out to be:

- Both sides plan the same path (4 cm apart, a straight line). The difference is in how the U-turn is driven:
  after it the robot is to one side of its plan, and does not come back to it over the next ten metres and more.
- In the place all 8 runs (both rounds) end up off: 6 to the north by 30 to 45 cm, 2 to the south by 25 to 30 cm.
  In the mended scene 7 of 8 stay on the plan (within 12 cm) and 1 goes 40 cm north.
- So what the place differs by from itself on this leg is 22 cm; the 6 cm of the first round was 4 runs that
  happened to go the same way. Four runs are too few for a test–retest baseline.
- Ruled out: the heading the robot arrives with (it does not tell which side it goes to); obstacles at other
  heights within 5 m of the turn (this robot navigates by returns from 0.16 to 2.5 m up, and the scene has only
  the layer at the lidar's height; at the other heights there is nothing but the wall there).
- The cause is not found. Two candidates: the scene's floor is a plane added to it, whose friction is not the
  place's floor's; and the scene holds only what was scanned within 5 m of the route, less far geometry than the
  place.
- A note on the method: a robot navigates by returns over a band of heights, and the scene is cut at the lidar's
  height alone. It made no difference in this stretch of the garage; where there are low things (wheel stops,
  kerbs) or hanging ones, it will (the low ones are built in since: see "What stands lower than the lidar").

### What stands lower than the lidar (25 Nov 2026)

The gap noted while looking into the leg turning back: a robot navigates by returns over a band of heights (this
one from 0.16 to 2.5 m up), and the scene's structure was cut at the lidar's height alone. What stands lower than
the lidar was not in the scene, and every condition passed all the same.

**A case to test it on.** Two rows of traffic cones stood on the simulated garage's route (three each, 0.46 m
high; the lidar is at 1.01 m), 4 runs recorded. The robot in the place goes round them every time.

**The change.** A 3D lidar's points, besides the slice at the lidar's height, also say what stands lower than that
slice and at least 0.1 m high: hit in a cell by most of the runs that saw it, with nothing of the slice's within
10 cm. Each such cell is a box as high as it was found to stand, in the structure (`/Site/Structure/Low`) and
occupied on the navigation map.

| | Before | After | Between the place's own runs |
|---|---|---|---|
| Cones in the scene | none | all 6, 0.45 to 0.46 m high | |
| Grade | navigation (all three pass) | navigation (all three pass) | |
| Occupancy boundary deviation | 4.55 cm / 10.0 cm | 4.55 cm / 10.0 cm | |
| Path deviation, mean of the eight legs | 39 cm | 13 cm | 9.8 cm |
| Stop 3 (past the first row) | 45 cm | 11 cm | 8 cm |
| Stop 4 (past the second row) | 110 cm | 12 cm | 12 cm |
| Stop 5 (back past the second row) | 66 cm | 16 cm | 9 cm |
| Stop 6 (back past the first row) | 39 cm | 15 cm | 11 cm |

- The scene before lacked six cones and still passed the navigation grade's three conditions, its boundary
  deviation unmoved: that looks at the lidar's slice and nothing else. A third case of "sensing alone is not
  enough", and the plainest.
- After, the robot in the scene goes round as it does in the place, and the four legs' path deviations are back
  to what the place differs by from itself.
**What stands low is measured as well (26 Nov 2026).** The slice at the lidar's height does not see it, so it is
measured apart: the cells the tested run found low against the low boxes the scene has, by the same boundary
deviation; and where both have a cell, how far their heights are apart. Kept in the manifest and shown in the
report beside the boundary deviation; said, and not yet judged.

| | Low boxes in the scene | Boundary deviation of what is low (mean / 95th percentile) | Heights apart |
|---|---|---|---|
| The scene lacking the cones | none (102 cells found) | 50 cm / 50 cm | |
| Cones built in | 133 cells (99 found) | 3.2 cm / 14.5 cm | 1.6 cm |
| Between the place's own runs | | 5.8 cm / 15.8 cm | |

Measuring it showed a fault in the builder: walls and pillars are met from the floor up to the lidar's height and
were taken for things standing low, 169 cells of them built beside walls (the cones themselves are 130). With "a
cell met right up to the slice is no low thing", 8 are left.

- The limits:
  - Done for sources with a 3D lidar only. A robot whose lidar is near the floor (the office's is at 10 cm) has
    nothing "lower than its lidar", and is not touched.
  - What hangs between the lidar and the robot's top is not dealt with.
  - The boundary deviation of what is low has no threshold yet: the place's own runs are 5.8 cm and 15.8 cm
    apart, so the slice's 5 cm and 15 cm would fail the place against itself.
  - The cones are simulated, without a real sensor's noise; the 0.1 m lower limit may need setting again on a
    real place.

## 5.1 Content completeness (room B, first figures, 25 Nov 2026)

The command is `python -m site_twin content`.

**Coverage** (the lidar of the four runs the scene was built from): room B's declared box is 45.2 m².

| | Area | Of the box |
|---|---|---|
| Floor the robot can reach, scanned free | 25.0 m² | 55% |
| Scanned occupied (walls, furniture; four runs laid over each other, so the boundary is thick) | 12.2 m² | 27% |
| Never scanned | 6.6 m² | 15% |

All the floor the robot can reach was scanned. The 6.6 m² never scanned is behind furniture, inside desks and
cabinets, and the edge of the box that lies outside the walls. Coverage, as what was scanned of the box, is 85%.

**Objects**: the scene has 11 pieces in room B (7 office chairs, a meeting table, a desk, a cabinet on casters, a
glass door). Recall and precision need a count on the spot for the truth; they wait for the measurement sheet.

**Semantic accuracy**: 14 things in room B were judged by a person. Claude Opus 5.5, judging alone, agrees on 9
(64%). The 5 others: 3 are table legs and chairs run together (the person says "chair and table", the model one of
the two), and for 2 lengths of wall the model gave no answer.

## 5.2 Scene drift (25 Nov 2026)

A command, `drift`; what it finds is kept in the manifest and shown in the report, and judged neither way.

| | Boundary deviation, mean | 95th percentile | Discrepancy |
|---|---|---|---|
| Whole office, the morning after the scene's runs (the run it is accepted against) | 4.66 cm | 14.1 cm | 1.40% |
| Whole office, 3.3 days after | 5.27 cm | 15.0 cm | 3.25% |

Three days later the mean is already over the 5 cm mark. So a scene is accepted against a run of the state it was
built in; against a run of days later, the place's own changes are counted as the scene's faults.

Measured again on 17 Dec 2026, the scene with its chairs on their feet (4.70 cm the morning after), against a
yardstick of two runs of that day along one route (1.83 cm, 7.1 cm):

| | Boundary deviation, mean | 95th percentile | Discrepancy |
|---|---|---|---|
| 27 days after, the place as it was | 5.24 cm | 14.1 cm | 2.70% |
| The same day, a box and a chair put by the route | 6.14 cm | 22.4 cm | 6.67% |

The figures fall in the order the place moved away from the scene: just built, four weeks on, two things more. The
mark falls between the first and the second. More in [EVIDENCE.md](EVIDENCE.md), section 10.

## 5.3 Appearance fidelity (figures already had, measured 11 Nov 2026)

The picture layer (3DGRUT with PPISP, trained on 5,030 photos of a capture) and its evaluation are still on
another machine; nothing was trained again for this. They cover the whole office, not room B alone, and the capture
of 11 Nov is older than the scene as it is now.

| Metric | Figure | How it was tested |
|---|---|---|
| PSNR / SSIM / LPIPS (held out of its own capture) | 22.0 / 0.78 / 0.44 | Every eighth photo kept from training; a few centimetres from a training photo, so the easier test |
| PSNR (another run's photos, as they are / aligned first) | 14.0 / 16.8 | A run not trained on; the pose the robot recorded is about 25 px off the photo |
| Appearance gap ratio (two exams) | 3.90 / 2.35 | The share of patches judged different between a rendering and the real photo, over the same share between two real runs' photos; the aim then was 2 or less |
| Patches judged different | 0.5% (0.13% between two real runs) | Leaving out the 18 photos by the dock where a chair had been moved |
| Sharpness ratio | 0.34 / 0.38 | The variance of the Laplacian, rendering over real photo; 1 is as sharp |

How to read it: held out of its own capture the figures are fair; on a run it has not seen they fall a long way
(22 to 14–17), and a rendering is a third as sharp as a photo. The appearance gap ratio has the fault the lidar's
ratio had (with a small denominator a few photos decide the figure), and should likewise become an absolute figure
beside a test–retest baseline.

Not done: the picture layer joined to the scene as it is now, room B alone, tested on a capture of now. Nor
Perception Consistency (a rendering and a real photo of the same spot read by one model: do the readings agree):
the test photos are raw daytime photos that may not leave their machine, so a model has to run there.

## 5.4 Sensor model fidelity: a first look at glass from records already kept (25 Nov 2026)

No simulator started and the robot not used: from the patrols' lidar the cockpit kept (4 on the spot, 4 in the
scene), how much of each length of wall the lidar found occupied along it. Only walls the patrol route passes,
scanned on both sides.

| | Lengths | Found occupied, on the spot | Found occupied, in the scene |
|---|---|---|---|
| Glass walls | 2 | 86% | 77% |
| Plain walls | 4 | 70% | 67% |

- In this office a lidar 10 cm up scans most of a glass wall (it has a frame along the bottom), no differently
  from a plain one, and much the same in the scene. So for this robot and this glass, "the lidar goes through
  glass" is not the main trouble.
- Two lengths of glass lie on the route, a small sample, and only "scanned or not" was measured: not the noise in
  range, nor what a slanting beam does. Those need the robot standing before glass, recording.
- The meeting room's glass door that stopped the robot on 24 Nov was the door's state (shut), not the sensor model.

## 6. The literature: how others measure "is the simulation like the real thing"

There is no one agreed figure. Four kinds:

| Kind | What is done | Examples |
|---|---|---|
| Correlation of task outcomes | The same set of methods run in simulation and on the spot, and their scores correlated | Sim2Real Predictivity's SRCC (Habitat tuned from 0.18 to 0.84); SIMPLER's Pearson and MMRV; PolaRiS reports 0.9 |
| How far the score falls | The simulated score less the real one | Lidar object detection falls about 14% (Huch et al.); NVIDIA and Idealworks' warehouse navigation |
| Sensor data compared directly | Point clouds, occupancy cells, images, point by point | DoGSS-PCL; an occupancy grid map's shift and thickened boundary (MSD, MAD; ISPRS 2026); PSNR, SSIM, LPIPS |
| Against a specification | Compared with the data sheet or with measurements, passing within a range | NVIDIA DRIVE Sim (radar detection rate within 20%) |

- Waabi's study (Manivasagam et al., ICCV 2023) says sensor data looking alike is not enough, and the system's
  performance has to be looked at. Our experiments agree: the lidar measures a scene made wrong, and does not tell
  whether a patrol succeeds.
- A real-against-real difference as the baseline has been used in validating a camera model (arXiv 2208.01022).

## 7. Physical parameters: a possible research question

The thought: the truth is hard to come by, and a way to predict and measure physical parameters would be open
water.

Found:

- Done already: weight, friction and hardness estimated from images (NeRF2Physics, PhysGS, PhysVGGT), with ground
  truth for 15 small things on a table; inferred by a robot arm pushing or grasping (D-REX, Scalable Real2Sim,
  TwinTrack); Google Scanned Objects has measured weights for over a thousand things and no friction.
- Not found: measured weight and friction at the scale of furniture; a mobile robot's base pushing furniture to
  measure it; the rolling resistance of furniture on casters.

So the gap is "indoor furniture, measured by the mobile robot itself", not the prediction of physical parameters
as a whole.

In two steps: first weigh what is in room B and see how far the weights now estimated "by kind and volume" are
from the real ones; with those figures, decide whether it becomes a question of its own. It is measured by the
robot pushing, or by a person.

## 8. How well a model judges

| Who judges | Judged right | Glass walls (7 lengths) | Alone, pieces found again of 43 |
|---|---|---|---|
| Nobody (the baseline) | 51% | 0 | 26 |
| gemma4:12b (local) | 49% | 4 | 26 |
| gemma4:31b (local, does not fit the card) | 28% | 1 | 24 |
| Claude Opus 5.5 | 74% | 3 | 39 (and 12 too many, 8 of them stools) |

A model good enough can mostly judge by itself; its weak points are how many stools there are and the glass walls.

## 9. What is waiting

On the spot (the measurement sheet is `assets/sites/office/room_B_measurement_sheet.md`):

- A count of what is really in room B.
- Weighing, and measuring the force to push.
- The glass door's hinge and swing.
- Two that use the real robot: the lidar before glass, and the robot's standard motions. They are run only when
  the robot's owner has said so, or driven by hand.

## 10. Not decided

- Whether appearance fidelity and perception consistency are joined to the picture layer (3DGRUT) now.
- The thresholds of the other new metrics (coverage, recall and the rest).
- Whether grades are shown outside (a "validated grade", say, for all sixteen measured).
- Whether physical parameters become a research question of their own.

## 11. Other things decided

- The public sample has only the 230 photos judging used, with people, screens and papers painted over, each
  looked at before it goes out; the sample is attached to a release on GitHub; the generated chair model may go out
  under CC BY.
- The route test drives a box of the robot's size along the route, not the maker's robot model.
- A phone's scan is a grade of its own (the overhead grade): it does not see the chairs under a table, and cannot
  validate navigation.

## Sources

- Sim2Real Predictivity: https://arxiv.org/abs/1912.06321
- SIMPLER: https://arxiv.org/abs/2405.05941
- PolaRiS: https://arxiv.org/abs/2512.16881
- Quantifying the LiDAR Sim-to-Real Domain Shift: https://arxiv.org/abs/2303.01899
- Towards Zero Domain Gap: https://openaccess.thecvf.com/content/ICCV2023/papers/Manivasagam_Towards_Zero_Domain_Gap_A_Comprehensive_Study_of_Realistic_LiDAR_ICCV_2023_paper.pdf
- DoGSS-PCL: https://arxiv.org/abs/2505.17959
- Evaluation of Systematic and Random Errors in Occupancy Grid Maps: https://isprs-archives.copernicus.org/articles/XLIX-B2-2026/477/2026/
- Validation of a camera model: https://arxiv.org/abs/2208.01022
- NVIDIA DRIVE Sim lidar validation white paper: https://images.nvidia.com/aem-dam/en-zz/Solutions/self-driving-cars/NVIDIA-DRIVE-Sim-Lidar-Validation-whitepaper.pdf
- The Reality Gap in Robotics: https://arxiv.org/abs/2510.20808
- NeRF2Physics: https://arxiv.org/abs/2404.04242
- PhysGS: https://arxiv.org/abs/2511.18570
- D-REX: https://arxiv.org/abs/2603.01151
- Scalable Real2Sim: https://arxiv.org/abs/2503.00370
- Google Scanned Objects: https://arxiv.org/abs/2204.11918
