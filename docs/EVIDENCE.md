# What has been measured so far

One site (an office, about 11 m by 18 m, built to the full grade with 43 pieces of furniture), one real robot (a
small ground robot with a planar lidar 10 cm above the floor). Everything below is from that one site unless said.

Each result names the tool that gives it, so it can be run again on the sample data.

## 1. The lidar gap responds to a scene being wrong

`tools/lidar_sensitivity.py`. The office scene was spoilt on purpose and measured each time along the same real
run. "Shifted" moves every piece by that distance, each in a direction of its own.

Tested along a run of the same night the scene was built from (the place unchanged; two real runs of that night
differ by 0.4% of cells):

| Scene | Cells that differ from the real run | Times the scene as found |
|---|---|---|
| as found | 1.40% | 1 |
| shifted 5 cm | 1.35% | 1.0 |
| shifted 10 cm | 1.65% | 1.2 |
| chairs and stools taken out | 2.35% | 1.7 |
| shifted 20 cm | 2.90% | 2.1 |
| tables taken out | 3.85% | 2.8 |
| shifted 40 cm | 4.96% | 3.5 |
| all pieces taken out | 5.21% | 3.7 |
| shifted 80 cm | 5.63% | 4.0 |

The gap grows with the error, never the other way. A shift of 5 cm is not seen (cells are 5 cm and a difference
counts only beyond 10 cm); 10 cm begins to be.

## 2. The yardstick is not firm

`tools/yardstick_spread.py`. Four real patrols of the office, pair by pair:

| Two runs | Apart | Cells that differ |
|---|---|---|
| the same night | 8 hours, nobody about | 0.4% |
| three days | | 2.3% |
| two and a half days | | 2.5% |
| four days | | 3.5% |
| one day | | 4.1% |
| a day and a half | | 4.2% |

A fifth patrol, three days later, gives the same picture over ten pairs: the two pairs with only a night between
them (22:00 to 06:00, the office empty) differ by 0.4% and 0.2%; all eight pairs with a working day between them
differ by 2.3 to 4.2%.

Two real runs differ mostly by how much the place changed between them (chairs moved, things carried about), not
by measurement noise. The spec's ratio divides by such a pair without saying which, so the same scene scores from
0.3 to 3.5. Tested three days after it was built, with a yardstick four days apart, the office scores 0.92; tested
the same night against that night's noise, it differs by 1.4%, three and a half times the noise.

Under the days-apart yardstick the spoilt scenes of section 1 are told apart poorly: taking out every chair moves
the ratio from 0.92 to 1.13, and a 20 cm shift to 1.36, both under the threshold of 1.5.

Measured the firm way (built one evening, tested the next dawn with nobody in between):

| Scene | Scene against the tested run | Noise (two runs of that night) | Times the noise |
|---|---|---|---|
| built 20 Nov, full grade (furniture piece by piece) | 1.40% | 0.40% | 3.5 |
| the same, its navigation-grade structure only (everything still cell by cell) | 0.76% | 0.40% | 1.9 |
| navigation grade from a single patrol of 23 Nov | 0.48% | 0.18% | 2.7 |

Making pieces of what stands costs some likeness to the lidar (0.76% to 1.40%): a chair is made by its class's
sizes, not by the cells the lidar found. The full grade buys movable, labelled pieces and pays this for them.

A proposal to fix the tested run and the yardstick is in [a decision record](decisions/proposal-the-yardstick-and-the-tested-run.md);
the spec marks the point as open.

## 3. The driven route sees what the lidar gap does not, and the other way round

The same spoilt scenes, with the route planned on the scene as found and driven in each by a body of the robot's
size (21 stops):

| Scene | Stops reached | Pieces touched |
|---|---|---|
| as found, and every scene with pieces taken out | 21 | 0 |
| shifted 5 cm | 21 | 6 |
| shifted 10 cm | 10, then stuck | 21 |
| shifted 20 cm and more | 9 or 10 | about 30 |

Missing furniture never stops a route; it only makes the way easier, and only the lidar gap sees it. Shifted
furniture is felt by the route at 5 cm, where the lidar gap sees nothing. Scene Fidelity asks both for that reason. The route
test is strict: the path keeps 5 cm clear and the body does not go round what it meets.

### The same scenes under Nav2 and AMCL

The robot's own navigation (Nav2, localising with AMCL on the as-found map) drove the five-stop patrol in each
scene three times. This is the task the scene exists for, so it is the outcome the lidar gap would have to predict.

| Scene | Stops reached of 15 | Localisation error, median | 95th percentile |
|---|---|---|---|
| as found | 14 | 7 cm | 13 to 20 cm |
| no chairs | 15 | 7 cm | 18 to 22 cm |
| no tables | 15 | 7 cm | 20 to 22 cm |
| no pieces at all | 15 | 7 cm | 21 to 23 cm |
| shifted 10 cm | 13 | 7 cm | 14 to 15 cm |
| shifted 20 cm | 11 | 7 cm | 12 to 19 cm |
| shifted 40 cm | 13 | 7 cm | 17 to 22 cm |
| shifted 80 cm | 11 | 7, 18, 19 cm | 26 to 36 cm |

What this says, and what it does not:

- A patrol's outcome is a blunt instrument. The scene as found lost one stop in fifteen by itself, and the shifted
  scenes lost two to four, in no order of how far they were shifted. Three goes each do not tell 13 from 14.
- Localisation holds until the furniture is 80 cm out of place. Walls carry it; furniture hardly matters to AMCL
  in this office.
- Taking furniture out never fails a patrol. A scene can be much emptier than the place and navigation will not
  show it; the lidar gap does (section 2).
- So no threshold for the lidar gap can be read off these runs. They do not show that a ratio of 1.5 is where a
  patrol starts to fail, nor any other figure. The threshold stays a convention until a task that is sensitive to
  the scene (perception, or driving close to furniture) is measured against it.
- In the shifted scenes some pieces overlap after the shift and the physics throws them apart when the scene starts
  (one chair 1.3 m, lying on its side); the same in every go, before the robot moves. Part of the lost stops in
  those scenes comes from that and not from the shift as such.

Scripts: `assets/experiments/nav_sensitivity.sh`, `nav_sensitivity2.sh`, `nav_analyse.py`.

## 4. Measuring a scene that was built otherwise

`measure-scene`. The office scene rewritten in centimetres with Y up, carried 3.6 m off and turned 30 degrees,
stands for a scene somebody else built. Placed by the true numbers its ratio is 0.91 to 0.93 (the same scene
unmoved: 0.93). Placed by fitting what the run's lidar found onto it (`--placed fit`): 4 mm, 2 cm and 0.0 degrees
from the truth, ratio 0.99. Two centimetres of placement move the ratio by a few hundredths.

## 5. A scene from a phone

The same room scanned with a phone (Polycam) and built to the overhead grade: 7 pieces. Cells that differ from a
real robot's run through that room: 25.7% for the structure alone, 24.6% with the pieces, against 1.3% for the
scene the robot built. Making pieces of what is seen from above does not make the scene like the place to a lidar
10 cm above the floor: chairs pushed under the table are not seen at all, and a chair's base is placed by class.

## 6. A recording of any robot

`from-rosbag`. A simulated robot drove a five-stop patrol by Nav2 in the rebuilt office scene while ROS 2's own
recorder ran (`ros2 bag record`, 93 MB, mcap). Converted at the first try: 2,899 scans, 580 photos. The lidar of
the converted run differs from the scene it was recorded in by 1.6% of cells. Not yet tried on a recording made by
a real robot.

### A second place and a second robot, both simulated

A parking garage about 150 m by 100 m in simulation, a Nova Carter with a 3D lidar mounted 1.01 m up, driven by
Nav2 out and back four times and recorded with `ros2 bag record` (about 1 GB each). Runs 1 and 2 built the
navigation grade, run 3 was the exam and runs 3 and 4 the test–retest baseline. Nothing here was made by this
project's own recorder, and nothing in the place moves between runs.

| | Boundary deviation, mean | 95th percentile | Occupancy discrepancy | Normalized | Within 5 cm and 15 cm |
|---|---|---|---|---|---|
| Built from one run | 4.91 cm | 11.2 cm | 1.01% | 3.0 | yes |
| Built from two runs | 4.70 cm | 10.0 cm | 0.26% | 0.8 | yes |
| Run 3 against run 4 (the baseline) | 1.11 cm | 5.0 cm | 0.33% | 1 | |

Built from two runs with the route test it takes 4.3 minutes, and Format Conformance and Collision Completeness
pass. The route driven in the scene reaches all 47 stops and touches nothing, so Scene Fidelity passes and the
garage is at the navigation grade.

A place ten times the size, another robot and another lidar give figures in the office's range (the office: 4.66 cm
and 14.1 cm against a baseline of 1.31 cm and 5.0 cm). Both are simulated here, with no sensor noise and nothing
moved, so this is a first sign that the marks carry to another place and no more than that.

Driven by the same robot and the same Nav2 in the garage itself and in the scene, four times each over eight
stops: every stop reached on both sides, and a path deviation of 10.6 cm against 9.5 cm between the garage's
own runs (with the scene's side planning on the scene's own map; the place's own figure is mostly its U-turn,
which ends 25 to 45 cm to one side of the plan or the other). It was 22 cm at first, 62 cm on the leg round one wall's corner: the
scene had thick walls with stray cells beside them, from the lidar's returns as far as 90 m, and Nav2 swung wide. A boundary deviation within the threshold had not shown it; the discrepancy fell from 1.69% to
0.26% with the mending ([FIDELITY_FRAMEWORK.md](FIDELITY_FRAMEWORK.md), sections 4 and 5).

With six traffic cones (0.46 m high, under this lidar's slice) stood on the route, the scene as it was built until
then held none of them and passed all three conditions with the same boundary deviation; driven by Nav2, it was
39 cm off the place's paths (110 cm on one leg), the robot in the place going round the cones and the one in the
scene straight on. What stands lower than the lidar's slice is now built in from the same points: all six cones,
at 0.45 to 0.46 m, and a path deviation of 13 cm against 9.8 cm between the place's own runs.

It took three faults found on the way to get there, none of which the office could have shown: the structure was
raised 1 m and this lidar looks over that (it is now raised over the lidar); a point cloud carries no lower range
limit and returns at it were taken for things (`--nearest`); the lidar sees the robot's own tail (returns within the
robot's box are now left out). Cutting the sweeps was sixteen times too slow for a place this size (96 minutes).

## 7. How well a vision model judges

In [JUDGMENTS.md](JUDGMENTS.md), section 8. In short: two small local models, asked what each thing is, do not beat
judging nothing word for word, and alone add no piece to the 26 of 43 the program finds by itself; the 17 others
(stools, doors, a cabinet against a wall) need what a one-question model does not give.

## 8. Time

From raw data to every check done, the office takes 1 min 41 s on one machine (1 min 27 s from the packed sample),
of which Isaac Sim's two tests take about 30 s. Without Isaac Sim: 39 s.

## 9. Where a chair is put

A chair's seat is found in the depth cloud, seen from below and in front; its feet by the lidar, 10 cm above the
floor. Over the office's 24 chairs the two lie 11 cm apart in the median and up to 30 cm. A chair used to be put at
its seat: one chair's base then stood 18 cm out into an aisle where the lidar had found nothing, and the route of the
sample's exam pushed it 13.6 cm (Scene Fidelity failed). Put at the middle of the feet the lidar found
(`inventory.on_its_feet`), against where the exam's runs find each chair:

| A chair put | Median | 90th percentile | Most | Over 11 cm |
|---|---|---|---|---|
| at its seat | 3.5 cm | 11.6 cm | 15.1 cm | 3 chairs |
| on its feet | 2.8 cm | 5.8 cm | 10.1 cm | none |

Measured by its feet alone, as Geometric Accuracy did until then, the chair that was pushed passed: the feet were
right, the chair made of them was not. A chair is now measured where it was put.

On their feet, 18 chairs start inside something: the legs of the table they are pushed under (the build drew a
table's legs at every cell under its top, chairs' feet among them), stray cells by a wall, or a table's top over
their back. The scene leaves out the 86 leg cells that were chairs' feet and puts 7 chairs the shortest way clear
(2 to 30 cm). The rest test moves nothing, the route reaches all 21 stops and touches nothing, and the boundary
deviation is 4.70 cm and 14.1 cm (4.66 cm and 14.1 cm before). The cells that differ from the real run rise from
1.40% to 1.68%: the leg cells left out were chairs' feet, which the lidar sees, and a chair's base is made by its
class below the lidar's height. A base the lidar would see as it sees a real one is not made yet.

## 10. The same place four weeks later

`from-cockpit`, then `measure-scene` (with `--area` for the meeting room alone). The office scene with its chairs on
their feet (section 9), against three patrols driven on 17 Dec 2026, 27 days after the runs it was built from. The
route was made for this: in at the meeting room's west door, along its south side to the windows and back. It was
daytime, with people at work. These runs are not in the sample.

Runs 1 and 2 found the place as it was. For run 3 a cardboard box (about 50 cm) and a chair with a chrome five-star
base were put in the meeting room, about half a metre from where the robot drives.

| | Boundary deviation, mean | 95th percentile | Cells that differ |
|---|---|---|---|
| The morning after the build (section 9) | 4.70 cm | 14.1 cm | 1.68% |
| Run 2, the place as it was | 5.24 cm | 14.1 cm | 2.70% |
| Run 3, box and chair put in | 6.14 cm | 22.4 cm | 6.67% |
| Run 1 against run 2 (the yardstick) | 1.83 cm | 7.1 cm | 1.42% |
| Meeting room alone, run 2 | 4.94 cm | 14.1 cm | 3.29% |
| Meeting room alone, run 3 | 6.48 cm | 29.2 cm | 10.15% |

- The deviation rises in the order the place moved away from the scene: just built, four weeks on, two things
  more. The mark (5 cm and 15 cm) falls between the first and the second. Four weeks of chairs moved about is just
  over (5.24 cm); the meeting room alone still passes (4.94 cm). The two things are well over, most at the 95th
  percentile (22.4 cm).
- The yardstick of the day, 1.83 cm and 7.1 cm, is wider than the 1.31 cm and 5.0 cm of the November runs, which
  were driven at night and early in the morning. It is still well inside the mark.
- Both things stand out on the map: the cells only the place has rise from 84 to 395. The recorder's own change
  finder, comparing run 3 with run 2, found them as two new things of 0.75 m and 0.8 m where they were put.
- The chrome base was seen plainly from half a metre: 91 cells of 5 cm in that change finder, more than the box
  (84). So the few cells of 23 Nov ([FIDELITY_FRAMEWORK.md](FIDELITY_FRAMEWORK.md), section 5) are not down to the
  chrome. Whether they are down to the robot being 25 cm from the base, or to how the base stood, is not tested.
- Run 1 is 5.44 cm and 15.0 cm. Between runs 1 and 2 chairs at the room's east end were moved (the robot was held
  up by one of them in run 1), and in run 1 a person sat by the way out from the dock.
- `measure-scene` takes whatever second run it is given as the yardstick. Run 3 measured with run 2 as the second
  run gives 2.91 cm, with the box and chair in it. A yardstick is two runs of one state; choosing them is left to
  whoever measures.

## What none of this shows

- That a scene meeting Scene Fidelity gives the same navigation results as the place.
- Anything about a second site or a second real robot.
- Thresholds. Every number above is one office's.
