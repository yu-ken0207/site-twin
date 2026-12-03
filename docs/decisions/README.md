# Decision records

Each record is written in Chinese, short, at the time the decision was made. One line each in English:

| Decision | Why, in a line |
|---|---|
| [Colliders are measured, looks are generated: two things for each piece](collision-measured-appearance-generated.md) | A mesh generated from a photo guesses what it did not see; as a collider it would spoil the lidar |
| [A picture layer (splats) is carved out only where a piece is moved](picture-layer-carved-on-move.md) | Applies only while the optional picture layer is on (see the record on the SimReady scene) |
| [Programs measure, a judge names, a person approves](programs-measure-a-judge-names.md) | What can be measured is the same on every run; only naming is left to judgment |
| [People are masked in every photo before anyone or anything sees it](photos-masked-before-judging.md) | Photos of real workplaces; only the few needed for judging are used at all |
| [Handheld photos do not go into the picture layer](handheld-not-in-picture-layer.md) | Another lens's exposure would make the robot's own view less true |
| [What is delivered is a SimReady scene; the picture layer is optional](simready-scene-first.md) | A scene has to be usable, and handed on, without it |
| [A phone scan can build a site by itself](phone-scan-builds-a-site.md) | People without a robot should be able to build something |
| [The full grade is promised, with judging as part of the project](full-grade-with-ai-judgment-built-in.md) | Judging done by hand in a chat is not something others can run |
| [The office is the public sample, with only the photos used for judging](office-as-public-sample-data.md) | Enough to run the whole way; what goes out cannot be taken back |
| [Two checks need Isaac Sim; the scripts are the project's own and no robot is written in](isaac-required-own-scripts-any-robot.md) | The project has to stand without our other projects |
| [A phone reaches the overhead grade only; other robots come in by ROS 2 recording](phone-reaches-overhead-grade-robots-come-by-rosbag.md) | Measured: from standing height what is low or under a table is not seen |
| [What is promised in the open: core and optional parts, licences, languages, the judging exam](what-is-promised-in-the-open.md) | |
| [The project is put forward as a standard with a reference implementation, not as a scene builder](a-standard-with-a-reference-implementation.md) | Scene builders are many; nobody says when a scene is like the place to a robot |
| [The route test drives a plain body of the robot's size, not navigation software](the-route-is-driven-by-a-plain-body.md) | The question is whether the scene can be driven, not how good a planner is |
| [The overhead grade asks Format Conformance, Collision Completeness, Asset Conformance through Visual Completeness; Scene Fidelity, Object Separability, Geometric Accuracy are reported, not asked](what-the-overhead-grade-asks.md) | Asking Scene Fidelity of a phone would mean the grade does not exist |
| [**Proposal, not decided:** fix the tested run and the yardstick of the lidar gap](proposal-the-yardstick-and-the-tested-run.md) | "Any two real runs" lets the same scene score 0.3 to 3.5 |
| [Scene fidelity is measured in full: sixteen metrics in six groups, all of them asked while the project is private, first on one room](sixteen-metrics-all-measured-on-room-b.md) | Only two of the ten conditions were about the gap to the place, and that one only by lidar |
