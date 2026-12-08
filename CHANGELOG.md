# Changelog

## 0.2.0 (2026-12-07)

Adds the reality-gap atlas: which unmodelled effects break a released policy first, and how
they interact. It is a simulation proxy for the gap between a training simulator and hardware,
run in CPU MuJoCo only.

- `humanoid_zoo.gap`: perturbation axes as a plain dict `{axis: value}` passed to `GapRig`.
  Action and observation delay (whole and fractional control steps), motor strength, torque
  limit, first-order actuator lag, position and velocity gain error, sensor noise and bias per
  channel relative to the upstream training noise, foot-floor friction, ground slope, heightfield
  roughness, contact softness, mass, torso centre-of-mass offset, armature, joint friction loss,
  physics timestep and integrator. The upstream training ranges are recorded per robot.
- `humanoid_zoo.sensitivity`: Saltelli design, first-order and total-order Sobol indices with
  bootstrap intervals, and 50% survival boundaries with seed-bootstrap intervals, in numpy.
- `humanoid_zoo.atlas` and `humanoid-zoo gap axes | run | atlas`: the experiments and the report.
- `ATLAS.md`, `atlas/*.png` and `gap_results/*.json`: results for the four controllers.
- `PREDICTIONS.md` (written before the runs, with outcomes), `docs/DERIVATIONS.md`, `docs/NOTE.md`.
- `Rig` gained two hooks that are off by default (`pre_step`, `ground`), and the Playground
  adapters gained `load_spec()`. An empty perturbation reproduces v0.1 episodes bit for bit;
  a test checks this against the committed v0.1 result files.

Corrected before release, after an independent review: the trained-box count for Apollo (ten
distinct episodes, not 200); the post hoc binned first-order estimator (it pooled dependent
points and gave inputs with no effect a positive index); the atlas now gives delay boundaries in
control steps, sensor-bias boundaries in physical units and the noise-against-bias comparison by
RMS as well as by amplitude. `examples/gap_checks.py` holds the extra checks.

No change to the v0.1 scorecard, its protocol or its numbers.

## 0.1.0 (2026-12-07)

First release: one interface and a robustness scorecard for four released MuJoCo Playground
humanoid joystick policies.
