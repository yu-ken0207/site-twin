# Site Scene Spec

[繁體中文](SITE_SCENE_SPEC.zh-TW.md)

Draft 0.1 (first set down 2026-11-20). This says when a simulation scene of a real place — a *site twin* — is fit
to be used, and for what. Every condition can be checked by a program, and the result of each check is written
into the scene's manifest (`site.json`) and its build report.

## What this covers, and what it leaves to others

Three things can be asked of a scene of a real place.

| Question | Who answers it |
|---|---|
| Is the scene well-formed: units, hierarchy, references, colliders, labels? | NVIDIA SimReady, for single assets and for the structure of a composed scene. This spec asks every piece to pass SimReady's `Robotics-Prop` profile (Asset Conformance) and adds nothing of its own. |
| How far is the model from the place, in centimetres? | The building trade: USIBD's Level of Accuracy specification. Geometric Accuracy here is the same kind of condition, for furniture. |
| **Is the scene like the place to a robot: does a robot sense in it what it sensed on the spot?** | This spec (Scene Fidelity). We found no published condition, metric or data for it indoors; see [RELATED_WORK.md](RELATED_WORK.md). |

How to say it: "the pieces pass NVIDIA SimReady's Robotics-Prop, and the scene meets the Site Scene Spec". It is
not a certification by NVIDIA.

## Grades

| Grade | What you can do with it | What it takes |
|---|---|---|
| Navigation | Put a robot in and navigate; its lidar finds what the real one found | Built by program from a robot's runs, no person needed |
| Full | Also: labelled pieces, scenes rearranged for scenarios, physical interaction | Also: each thing judged from photos (by a person or a model), and a person's approval |

A scan with a sensor held in the hand (a phone) has a grade of its own, outside that order:

| Grade | What you can do with it | What it takes |
|---|---|---|
| Overhead | Walls, tables, and chairs seen from above, each a piece that can be moved; scenes rearranged, labels | One walk round with a phone, then judging |

The overhead grade asks Format Conformance, Collision Completeness and Asset Conformance through Visual Completeness to pass. Scene Fidelity, Object Separability and Geometric Accuracy are not asked but are reported as found. Its limit
has to be stated in the report: from standing height, what is low (a chair's base) or under a table top (a chair
pushed in) is not seen, so it does not stand in for a robot's scene where navigation is to be validated. Loosening
the lidar condition so that a phone's scene could be called full was considered and rejected: one name would mean
two standards.

A picture layer (Gaussian splats and the like) belongs to no grade. It may be attached; the manifest then says so.

## Navigation grade

**Format Conformance**
- One folder per site: layered USD and a manifest. Metres, Z up; the scene's frame is the robot's map frame.
- The manifest holds: the site's name, the map's id, the runs it was built from, the spec's version, the grade,
  and the result of every check.

**Collision Completeness**
- Everything that stands has a collider and a class label. What lies flat on the floor need not collide.
- A navigation map (Nav2 format) is attached that is occupied exactly where the scene has something standing.
- Glass is told apart: the outer walls are cut into stretches, each judged from photos as wall, glass wall or
  something else. The number of stretches not yet judged is in the manifest.

**Scene Fidelity**
- **Sensor-level fidelity: Occupancy Boundary Deviation of 5 cm at most in the mean and 15 cm at the 95th
  percentile**, measured on a real run of the state the scene was built in and that it was not built from
  (definition below). The discrepancy and the normalized discrepancy are reported beside it and not asked.
- A route is driven in the scene to its end with every stop reached and nothing touched. The stops are places
  the real robot was. The reference test drives a body of the robot's size along a path planned on the scene's own
  map; a navigation stack of one's own may be used instead, and the manifest says which.

### The lidar gap ratio

It answers: does the robot's lidar find in the scene what it found on the spot, to within what two real runs of
the same place differ by?

1. Take two real runs of the place, A and B, neither used to build the scene. Count each run's lidar into 5 cm
   cells: a cell is *occupied* once returns ended in it in at least 3 scans, and *free* once rays passed through
   it in at least 2 scans and at least four times as often as they ended in it.
2. Replay run A in the scene: cast the same beams from the same poses against the scene's colliders at the lidar's
   height, with the lidar's own field of view, step and range, and count them into cells the same way.
3. The *gap* between two countings is the number of cells one has occupied where the other has free and has
   nothing occupied within 10 cm, counted both ways, as a share of all the cells either has occupied. Only cells
   within 3 m of where the robot went count.
4. The ratio is gap(scene, A) / gap(A, B).

The denominator is the yardstick: two runs of a real place never agree exactly (people, chairs moved, a few
centimetres of localisation), and a scene need not agree with the place better than the place agrees with itself.
A ratio of 1 means the scene is as far from run A as another real run is. No simulator is needed to compute it.

The ratio is a condition on what the lidar senses. That a scene meeting it also gives the same navigation results
as the place is a separate claim, not yet shown.

### Sensor-level fidelity in three quantities (set 25 Nov 2026)

The leading quantity is a distance; the other two are reported beside it.

- **Occupancy Boundary Deviation**: from each cell the scene's lidar found occupied to the nearest cell the real
  run found occupied, and the other way; the mean and the 95th percentile, in centimetres. A cell with nothing of
  the other's within 50 cm counts as 50 cm (something is missing, not misplaced).
- **LiDAR Occupancy Discrepancy**: the gap of step 3.
- **Normalized Discrepancy**: the ratio of step 4.

The **Test–retest Baseline** is the same three quantities between two real runs of the same route in the same
state of the place. The same route matters: in the office two real runs of different routes differ by 13 to 17% of
cells, two of the same route by 0.2%. The tested run is one of the state the scene was built in, and not one it
was built from.

Office, room B (the patrol of the morning after it was built): boundary deviation 4.6 cm mean, 14 cm at the 95th
percentile, against a baseline of 1.4 cm and 5 cm; discrepancy 2.58% against 0.19%; normalized 13.7. The 5 cm is the
size of a cell and what Geometric Accuracy asks of furniture; the 15 cm is near what it allows chairs; both are at or
under this robot's localisation error in this office (7 cm in the median). The thresholds were set on one place's
figures and are to be looked at again when a second place has been measured.

### Task-level fidelity (set 26 Nov 2026, provisional)

Sensing alike is not enough: a scene whose boundary deviation passed lacked six traffic cones lower than the
lidar, and another had stray cells beside its walls; in both the robot drove otherwise than on the spot, and only
driving showed it. So the same patrol route is driven several times on the spot and in the scene, and compared
stop by stop (`task-fidelity`):

- **Goal-reach agreement**: every stop's usual outcome is the same on both sides, a stop counting as reached when
  the leg to it ends within one distance of it, the same on both sides (not by what each side's software said).
- **Path deviation**: the mean distance from where the robot went in the scene to where it went on the spot, leg
  by leg; beside it the same between the real runs themselves (the test–retest baseline). What is asked is of the
  excess, the deviation less the baseline: at most 10 cm in the mean over the stops, and at most 25 cm on any leg.
- **Traversal time**: the correlation of the legs' times and the ratio of their sums are reported, and asked of
  nothing: they follow the legs' lengths more than the scene.

At least 8 runs on each side: with 4, one leg's baseline came out as 6 cm where it was 22 cm. It is reported beside
the grade and is no condition of any grade yet. The marks were set on five cases (the office: an excess of 4 cm and
14 cm on its worst leg; the simulated garage as mended: 1 cm and 6 cm; with cones built in: 4 cm and 13 cm; with
stray cells beside the walls: 13 cm and 53 cm; lacking the cones: 29 cm and 98 cm), one of them a real place: they
are to be looked at again with a second. Where the navigation software differs between the two sides (the robot
maker's on the spot, Nav2 in the scene) the excess holds that difference too.

## Full grade adds

**Object Separability**
- The full grade may be asked of a part of the site only (the area is in the manifest); what is outside stays in
  the structure, and the navigation grade still covers the whole map.
- What the lidar met in fewer than 4 cells (100 cm²) and nobody can name is left in the structure.
- What is judged to be of the building (wall, column, glass wall, fixture, a door found shut whose swing cannot be
  told) stays in the structure, each labelled apart.
- Every piece of furniture and every door leaf is an asset of its own, referenced into the scene; the structure is
  a layer of its own.
- Every piece has an id that is not repeated, and a class.

**Asset Conformance**
- Every piece and door leaf passes `simready-validate` with the `Robotics-Prop` profile (the version is in the
  manifest).
- The structure has no profile of SimReady's to answer to: it is made to the same units, hierarchy, labels,
  colliders and materials, and passes the requirements that apply.

**Semantic Labeling**
- Everything, the structure too, has a class label; nothing seen in the scene is unlabelled.
- The classes are a small set of our own (wall, column, door, glass wall, fixture, floor, table, desk, chair,
  stool, cabinet, shelf, unknown), each piece's mapped to a public identifier (Wikidata).

**Reconfigurability**
- Each piece can be moved or taken out alone, and each door set open or closed, without breaking the scene. The
  scene holds each door's hinge and its two positions. A scenario sets doors before it starts; whatever runs the
  simulation may open and close them by that record while it runs.
- The manifest says for each piece whether moving it is advised, and why not.

**Physical Plausibility**
- Every piece has colliders, mass and friction. Mass is estimated by class and volume, and the manifest says it is
  an estimate.
- Rest test: left alone in the simulator for 30 s, no piece moves more than 2 cm or leans more than 2°.

**Visual Completeness**
- Every piece has a visible shape and a material. Nothing collides without being seen.

**Geometric Accuracy**
- Each piece's collider is within 5 cm of a real measurement, in place and in size. Chairs: 11 cm in place, 18 cm
  in size. (A lidar meets only a chair's feet; the same chairs, untouched, measured on two nights differ by that
  much at the 90th percentile.) A chair is measured where it was put, its base being made there by its class: not
  by the feet it was found standing on, which pass whatever is made of them.
- The measurement is from runs the scene was not built from. Where several runs measured a piece, the first is
  taken; if it is over the limit and another is within, that one is taken, and all are kept in the manifest.
- A piece standing against the structure cannot be told from it by lidar: only that something is there is
  confirmed, and the report lists each such piece.
- A person has approved it, and the date is in the manifest. What is approved is the list of pieces and their
  measurements as they then were: rebuilt with either changed, approval is to be given again. Changing only how a
  wall is judged, or how pieces look, does not ask for it.
