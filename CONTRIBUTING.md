# Contributing

The project is young: one site, one robot. What helps most, in this order:

1. **Measure a scene of your own** with `measure-scene` and tell us the numbers: the gap along a run of the same
   session as the scene, two runs of that session against each other, and how the scene was built. The spec's
   thresholds cannot be set from one office.
2. **A recording of a real robot** that `from-rosbag` fails on, with what it said.
3. **A place the spec is wrong or unclear.** Open an issue naming the condition (Format Conformance to Scene Fidelity, Object Separability to Geometric Accuracy).

## Changing the code

```bash
python3 -m venv .venv && .venv/bin/pip install -e ".[dev]"
.venv/bin/python -m pytest -q
```

- The tests need no simulator, no GPU and no network.
- A condition of the spec is changed in `docs/SITE_SCENE_SPEC.md` first, with the reason in `docs/decisions/`, then in
  `site_twin/checks.py`.
- Words mean what `CONTEXT.md` says they mean; a new one is added there.
- Photos of real places: nothing unmasked is committed, shown or sent anywhere. `site_twin/people.py` masks
  before anything else touches a photo.

## Licence

By contributing you agree that your contribution is under Apache-2.0, as the code is.
