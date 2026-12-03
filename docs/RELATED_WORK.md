# Related work and standards: has anyone settled when a site twin is good enough?

[繁體中文](RELATED_WORK.zh-TW.md)

Looked up on 2026-11-25, before building on the claim.

**In short: nobody holds the whole of it, but the open part is narrower than "scene-level specs do not exist".**
What we found no published condition, metric or data for is this: *whether a scene matches the place it stands
for, measured by the robot's own sensor data, indoors, for a mobile robot.*

The limits of this survey: a dozen searches, mostly abstracts and official pages, no paper read in full. Something
may have been missed. Each item says how far it was read.

## 1. What exists

### 1.1 The structure of a scene: NVIDIA does it

SimReady is mostly about single assets, but its documentation has a page on validating a composed scene, in three
scopes: each asset conforms; the scene is integrated (references, units, connections, configuration); and its
behaviour in the target runtime is compared with expected results. The scene checks it lists are structural: an
environment and robots can be found, sensors are attached to robots, references resolve. The page says itself that
these do not establish that a scene gives the expected results, and what "expected results" are is not defined.

For us: no spec of our own for structure; conditions are written to be checked by program, as theirs are. What it
does not touch is whether the scene is like the place. *(Both official pages read in full.)*

### 1.2 How far a model is from the building: the building trade has a standard

USIBD's Level of Accuracy specification (v3.1) separates measured accuracy (reality against the point cloud) from
represented accuracy (the cloud against the model), each in five levels, in millimetres. Scan-to-BIM work is
accepted by it. It does not say how to check, and has nothing on movable furniture, physics or robot sensing.

For us: conditions like "how far off is the wall" borrow its two accuracies and its levels, and cite it. This part
is not ours to claim. *(Search summaries and abstracts of papers citing it; the specification itself not read.)*

### 1.3 Whether simulated results predict real ones: measured, at the level of task scores

| Work | What it does | How it differs from ours |
|---|---|---|
| Sim2Real Predictivity (Kadian et al., 2020) | A lab scanned into a simulator; nine navigation models run on both sides; the correlation of their scores (SRCC), 0.18 raised to 0.84 by tuning the simulator | Task scores; needs several policies run on both sides |
| Measuring Asset and Scene Reconstruction Effects (2026-09) | One bimanual cell reconstructed two ways, scored against the same real trials: correlation 0.90 against 0.51. Harness, scores and both scenes released | Table-top manipulation. Shows that reconstruction quality changes how true the simulation is: the best support for our premise |
| Idealworks intralogistics (2026-10) | An R&D centre as a digital twin; the same scenarios run in it and on site | Compares navigation policies; does not say when a scene is good enough |
| A low-cost UGV's digital twin (Sensors, 2026) | Real vehicle and Isaac twin given the same commands; path length, clearance, time compared | About calibrating the vehicle, not the scene |
| Navigation in flexible assembly (2025) | Real robot and Isaac twin compared on localisation accuracy, with motion capture as truth | Needs motion capture |

For us: all of these rerun the task many times on a real robot. The lidar gap ratio needs one run already recorded:
no policy, no rerun. The two are complementary, and we owe one proof: **does a low lidar gap mean the same
navigation results?** *(The second and third: abstracts read. The rest: search summaries.)*

### 1.4 Whether a simulated lidar is like the real one: metrics exist, outdoors

UrbanTwin (roadside perception) uses Hausdorff distance, Jensen-Shannon divergence and point-to-mesh distance;
another work compares real and CARLA point clouds by graph spectra (50 pairs). For an indoor mobile robot's planar
lidar we found no study comparing real and simulated scans beam by beam and reporting numbers; the one found
(Rmagine) says they "look similar". *(One abstract read; the rest search summaries.)*

### 1.5 Paired data: exists, without real robot sensor logs

| Data | What it holds | What it lacks |
|---|---|---|
| RoboTHOR (2020) | Real apartments with simulated counterparts; a real-robot challenge | The simulated scenes are hand-built; no real lidar logs released |
| LIVIN (2026-10) | Digital twins of 30 homes, corrected by people against the source at each stage | No real robot sensor data, by its abstract |
| RenderBench (2026-10) | 12 real scenes each with an editable twin | Made for image transfer, not robots |

We found no public data of the form: one workplace's real lidar, depth and pose logs, with a built USD scene of it.
*(LIVIN: abstract read. The rest: search summaries.)*

### 1.6 Building scenes: many do it

SimRecon, Fysiverse-3D-SimReady, CoDimRecon, ReplicateAnyScene, VR-Robo, and earlier HOV-SG, ConceptGraphs and
Real2USD. They are scored on geometry (Chamfer distance), images (PSNR and the like) and whether things stand
physically. This confirms that being one more scene builder is the most crowded place to stand. Fysiverse notes
that penetration checks are not enough and looks at kinetic energy and drift: the same thought as our rest test.
*(SimRecon and Fysiverse: abstracts read. The rest: search summaries.)*

### 1.7 Validation standards for digital twins: manufacturing is writing them

ISO 23247 is a digital twin framework for manufacturing; its part 8 (verification, validation, uncertainty) is
being drafted. NIST has written on the credibility of digital twins. These are general frameworks and do not
reach robot simulation scenes. *(Search summaries.)*

## 2. What is open

1. **Whether a scene matches the place, measured with the robot's sensor data**, against a baseline of real runs.
   Not found indoors.
2. **Graded acceptance conditions** that join structure, geometry, physics and "can it be patrolled", each grade
   saying what the scene may be used for. SimReady has structure and LOA has geometry; nobody joins them to
   whether a robot finds the scene the same.
3. **Public paired data**: real sensor logs with the built scene.

## 3. What this changed in how the project is put forward

- "SimReady only covers single assets, scenes are open" was dropped. Structure is SimReady's, geometry is LOA's;
  what is missing is whether the scene is like the place to a robot. We add that, and align with the other two.
- The article needs one more experiment: the lidar gap ratio against navigation results.
- The work to cite and set ours beside is the 2026-09 study of reconstruction quality: it shows on a table top
  what we claim for sites and mobile robots.

## 4. Risks

- NVIDIA's page already names "compare with expected results in the runtime" as a third scope without defining
  it. If they define it, part of our place is covered; aligning with it, as a supplement, is the safer course.
- The topic is busy in the second half of 2026 (several of the papers above are from September and October). An
  indoor version by someone else within months is likely. Being public early matters more than being complete.

## Sources

- NVIDIA SimReady: [validating a composed scene](https://docs.omniverse.nvidia.com/simready/latest/validate-a-simready-scene.html), [FAQ](https://docs.omniverse.nvidia.com/simready/latest/simready-faq.html), [SimReady Foundation](https://github.com/nvidia/simready-foundation)
- USIBD LOA: [an introduction in Structure magazine](https://www.structuremag.org/article/leveraging-the-usibds-updated-loa-specification-to-enhance-structural-engineering-projects/), [a study citing it](https://isprs-archives.copernicus.org/articles/XLII-2-W8/45/2017/isprs-archives-XLII-2-W8-45-2017.pdf)
- [Sim2Real Predictivity](https://arxiv.org/abs/1912.06321)
- [Measuring Asset and Scene Reconstruction Effects in Real-to-Sim Robot Evaluation](https://arxiv.org/abs/2610.00731)
- [Physical AI for Intralogistics](https://arxiv.org/abs/2610.28432)
- [Real-to-Sim Calibration and Cross-Domain Trajectory Validation of a Low-Cost Multi-Sensor UGV Digital Twin](https://www.mdpi.com/1424-8220/26/18/5729)
- [Evaluating mobile robot navigation behavior in flexible assembly systems](https://link.springer.com/article/10.1007/s44430-025-00010-4)
- [UrbanTwin](https://arxiv.org/abs/2509.02903), [Geometry vs Structure](https://arxiv.org/abs/2609.16378), [Rmagine](https://arxiv.org/abs/2209.13397)
- [RoboTHOR](https://arxiv.org/abs/2004.06799), [LIVIN](https://arxiv.org/abs/2610.12069), [RenderBench](https://arxiv.org/abs/2610.08684)
- [SimRecon](https://arxiv.org/abs/2603.02133), [Fysiverse-3D-SimReady](https://arxiv.org/abs/2609.31715), [CoDimRecon](https://arxiv.org/abs/2609.36024), [ReplicateAnyScene](https://arxiv.org/abs/2604.10789), [VR-Robo](https://arxiv.org/abs/2502.01536)
- [ISO/AWI 23247-8](https://www.iso.org/standard/94858.html), [NIST on the credibility of digital twins](https://nist.gov/publications/credibility-consideration-digital-twins-manufacturing)
