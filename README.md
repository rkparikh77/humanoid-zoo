# humanoid-zoo: one interface and one robustness scorecard for released humanoid controllers, in CPU MuJoCo

humanoid-zoo loads locomotion policies that other groups have released for humanoid robots, runs each one in plain CPU MuJoCo through the same small interface, and scores them all on the same seeded tests: velocity tracking, push recovery, survival, energy and mild model mismatch. Version 0.2 adds a reality-gap atlas that maps which unmodelled effects (delay, actuator and sensor error, terrain, body parameters, simulator settings) break each policy first. It runs on a laptop with no GPU. Everything here is simulation only.

**The policies and robot models are not mine.** The four controllers in this release are the joystick policies trained and published by the [MuJoCo Playground](https://github.com/google-deepmind/mujoco_playground) authors (Zakka, Tabanpour, Liao, Haiderbhai, Holt, Luo, Allshire, Frey, Sreenath, Kahrs, Sferrazza, Tassa and Abbeel, "MuJoCo Playground", [arXiv:2502.08844](https://arxiv.org/abs/2502.08844), 2025). They run on robot models from [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie), which were made from the descriptions published by Unitree Robotics, Booster Robotics, Apptronik and the Hybrid Robotics lab at UC Berkeley. The policy files are used exactly as released, unmodified. This project adds the common interface, the test protocol and the scorecard. No policy or model file is stored in this repository: they are downloaded from the official repos at pinned commits the first time you use a controller. See [Provenance and licences](#provenance-and-licences).

**What this is not.** It is not an evaluation of any robot, and not of any company's own controller. Every number is for one released research checkpoint, in simulation, on flat ground, under tests that are partly outside what the checkpoint was trained for. Robot and company names are used only to say which model a policy drives. This project is not affiliated with or endorsed by any of them.

## Scorecard

One profile per robot, not a ranking. The robots differ in mass (16 to 81 kg), height and number of joints, and the push lands at a different height on each (see the table below), so a row can be read on its own but the rows do not order the policies. Rows are in alphabetical order.

Measured on an Apple Silicon Mac, Python 3.13, mujoco 4.1.0, onnxruntime 1.32.0, 10 seeds per test, with:

```bash
for c in playground-g1 playground-t1 playground-apollo playground-berkeley; do humanoid-zoo run $c --seeds 10; done
humanoid-zoo scorecard
```

| Controller | Robot (mass) | Velocity RMSE, m/s | Yaw-rate RMSE, rad/s | Largest push survived, standing | Largest push survived, walking | Survived the 30 s walk | Cost of transport, commanded 0.5 / 1.0 m/s | Worst mass case | Worst friction case |
|---|---|---|---|---|---|---|---|---|---|
| playground-apollo | Apptronik Apollo (80.9 kg) | 0.07 [0.07, 0.07] | 0.04 [0.04, 0.04] | 0.60 m/s (49 N s) [0.60, 0.60] | 0.60 m/s (49 N s) [0.60, 0.80] | 10/10 [0.72, 1.00] | 0.65 / 0.53 | 21/40 at x1.2 | 29/40 at x1.0 |
| playground-berkeley | Berkeley Humanoid (16.1 kg) | 0.12 [0.12, 0.12] | 0.02 [0.02, 0.02] | 0.80 m/s (13 N s) [0.80, 0.80] | 0.80 m/s (13 N s) [0.80, 0.80] | 10/10 [0.72, 1.00] | 0.42 / 0.30 | 39/40 at x1.2 | 40/40 at x0.8 |
| playground-g1 | Unitree G1 (33.3 kg) | 0.20 [0.20, 0.21] | 0.08 [0.08, 0.09] | 0.60 m/s (20 N s) [0.60, 0.60] | 0.60 m/s (20 N s) [0.40, 0.60] | 10/10 [0.72, 1.00] | 0.60 / 0.60 | 13/40 at x1.2 | 22/40 at x0.8 |
| playground-t1 | Booster T1 (31.6 kg) | 0.09 [0.09, 0.09] | 0.03 [0.03, 0.03] | 0.40 m/s (13 N s) [0.40, 0.40] | 0.60 m/s (19 N s) [0.60, 0.60] | 10/10 [0.72, 1.00] | 0.34 / 0.41 | 30/40 at x1.2 | 32/40 at x0.9 |

How to read it:

- **Velocity RMSE / yaw-rate RMSE**: error between commanded and realised base velocity, averaged over five commands (forward 0.5 and 1.0 m/s, backward 0.5, lateral 0.3, yaw 0.5 rad/s). Lower is better. The bracket is a bootstrap interval over the 10 seeds. A seed only moves each starting joint angle by up to 0.02 rad, so the bracket shows how repeatable the number is under that small change and nothing more. A different MuJoCo version or a small change in timing can move the RMSE by more than the bracket.
- **Largest push survived**: the largest push for which the robot stayed up in at least half of 40 trials (4 directions x 10 seeds), at that size and every smaller size. Sizes go up in steps of 0.2 m/s, so the true 50% point lies between the value shown and the next step. The bracket is a 95% interval from resampling whole seeds (the four directions of one seed share a start pose and a push time). Its size is impulse divided by robot mass (m/s); the impulse in N s is in round brackets.
- **Survived the 30 s walk**: runs out of 10 with no fall in 30 s of walking with a new random command every 3 s, with a 95% Wilson interval on the rate. Ten clean runs only show that the fall rate is probably below about 28%.
- **Cost of transport**: sum over joints of |torque x joint velocity|, integrated, divided by (mass x g x distance), for the forward commands of 0.5 and 1.0 m/s. The realised speed differs from the command (see SCORECARD.md). Mechanical only; no motor model.
- **Worst mass / friction case**: fewest survivals of a 0.6 m/s push while walking when robot mass or contact friction is scaled by 0.8 to 1.2.

**What exactly a push is.** A constant horizontal force on one link for 0.1 s, equal to (push size x nominal robot mass) / 0.1 s. It acts at the centre of mass of that link (MuJoCo `xfrc_applied`): `torso_link` for G1 and Apollo, which sits above a waist joint, and the floating base for T1 (`Trunk`) and Berkeley Humanoid (`torso`). The direction (front, left, back or right) is fixed in the robot's heading frame when the push starts and then held in the world frame. The start time is drawn by the seed between 3 and 4 s, so the gait phase at impact varies from seed to seed; all sizes and directions of one seed use the same start time. The robot must then stay up for 4 s. The push point is above the whole-body centre of mass, so the push tips the robot as well as moving it, by a different lever arm on each robot:

| Robot | Mass, kg | Centre-of-mass height, m | Push point above centre of mass, m | Trained command range: vx m/s, vy m/s, yaw rate rad/s | Trained kick, m/s |
|---|---|---|---|---|---|
| Apptronik Apollo | 80.9 | 0.93 | 0.36 | -1.5 to 1.5, -0.8 to 0.8, -1.5 to 1.5 | 0.1 to 2 |
| Berkeley Humanoid | 16.1 | 0.43 | 0.20 | -1 to 1, -1 to 1, -1 to 1 | 0.1 to 2 |
| Unitree G1 | 33.3 | 0.67 | 0.32 | -1 to 1, -0.5 to 0.5, -1 to 1 | 0.1 to 2 |
| Booster T1 | 31.6 | 0.58 | 0.19 | -1 to 1, -0.8 to 0.8, -1 to 1 | 0.1 to 1 |

The trained ranges are copied from each `joystick.py` `default_config()` in Playground at the pinned commit (`lin_vel_x`, `lin_vel_y`, `ang_vel_yaw`, or `command_config` for Apollo, and `push_config.magnitude_range`). They are the same at the commits that first published each policy file, and the policy files and robot MJCFs have not changed since. The repository does not record whether each released checkpoint was trained with exactly these defaults, and the Playground paper reports no tracking error for these policies to compare against. Every command this protocol uses is inside every policy's range (a test checks this). Forward 1.0 m/s is the upper edge of the range for G1, T1 and Berkeley Humanoid.

Per-command and per-push-size tables with intervals are in [SCORECARD.md](https://github.com/rkparikh77/humanoid-zoo/blob/main/SCORECARD.md); raw results, with the outcome of every push trial, are in [scorecard.json](https://github.com/rkparikh77/humanoid-zoo/blob/main/scorecard.json) and [results/](https://github.com/rkparikh77/humanoid-zoo/blob/main/results).

![Survival rate against push size for the four controllers, standing and walking](https://raw.githubusercontent.com/rkparikh77/humanoid-zoo/main/push_survival.png)

What the numbers say, and no more than that:

- All four policies walked for the full 30 s in all 10 survival runs, and none fell in any tracking run or in the no-push control runs of the push test.
- Under a torso shove, survival drops from at least 90% at 0.4 m/s to at most 10% at 1.2 m/s for every controller.
- The G1 policy follows commands least closely in this setup (0.20 m/s mean RMSE). Asked to step sideways at 0.3 m/s it moves forward at 0.23 m/s and sideways at 0.07; asked to turn in place it also walks forward at 0.21 m/s; asked to back up at 0.5 m/s it does 0.26. I checked that this is not my adapter: a slow test runs the authors' own `play_g1_joystick.py` headless and gets the same compiled model and, on every state, exactly the same observation and joint targets as the adapter (the same test passes for the other three). The policy's own velocity observation agrees with what the harness measures, so it is not a measurement-frame effect either. So the number describes this checkpoint fed exactly what its authors' sim2sim script feeds it, in C MuJoCo (the only difference from that script's loop is the simulator step on which the first policy call happens). It does not tell you how the policy tracked in MJX, where it was trained and which I did not run, and it says nothing about the robot. The upstream G1 training code carries its own note about a known bug in one reward term (`_cost_joint_deviation_hip`); I do not know whether that is related.
- Scaling friction by 0.8 to 1.2 changed push survival by at most 2 trials in 40. Making the robot 20% heavier cost the G1 policy 11 of its 24 survivals and Apollo 8 of 29; the T1 and Berkeley policies barely changed.
- With a zero command, the Apollo policy sometimes falls late. [examples/fall_check.py](https://github.com/rkparikh77/humanoid-zoo/blob/main/examples/fall_check.py) reruns part of the push test for 10 s instead of 4: of 78 Apollo trials that passed the 4 s window, 7 fell in the next 6 s, all of them standing. For G1 it was 1 of 77, for T1 0 of 67 and for Berkeley Humanoid 0 of 121. So Apollo's standing numbers are a little optimistic, and I cannot say whether those late falls come from the push or from standing itself.

**How this push compares with training.** In training, every 5 to 10 s the simulator adds a velocity of 0.1 to 2 m/s (0.1 to 1 for T1) in a random horizontal direction to the floating base. That moves the whole robot at once and does not turn it. This harness instead applies a force to the torso, above the centre of mass, which also tips the robot. So the push test here is outside what these policies were trained on, and the two kinds of "m/s" are not the same thing. [examples/kick_vs_push.py](https://github.com/rkparikh77/humanoid-zoo/blob/main/examples/kick_vs_push.py) applies three disturbances of the same nominal size: the torso push, the same impulse spread over all bodies by mass (so it acts through the centre of mass), and a training-style velocity kick. Survived out of 12 trials (4 directions x 3 seeds), walking, at 0.8 / 1.2 / 1.6 / 2.0 m/s:

| Controller | Torso push (this harness) | Same impulse through the centre of mass | Velocity kick (training style) |
|---|---|---|---|
| playground-apollo | 4 / 0 / 0 / 0 | 12 / 12 / 8 / 3 | 12 / 9 / 9 / 6 |
| playground-berkeley | 11 / 3 / 0 / 0 | 12 / 12 / 12 / 12 | 12 / 12 / 12 / 10 |
| playground-g1 | 3 / 0 / 0 / 0 | 9 / 9 / 9 / 1 | 9 / 9 / 3 / 2 |
| playground-t1 | 3 / 0 / 0 / 0 | 9 / 9 / 3 / 0 | 9 / 9 / 0 / 0 |

The same impulse through the centre of mass is survived about as often as the training kick, so it is the tipping from the off-centre force that makes the torso push hard. A low push score is therefore not a defect in the released policy. Training with kicks up to some size also does not promise survival at that size: a fall simply ends the training episode.

## Reality-gap atlas (new in 0.2)

Which unmodelled effects break a released policy first, and how do they interact? Version 0.2 perturbs the simulation along 19 axes (action and observation delay, actuator strength, torque limit, lag and gain error, sensor noise and bias, friction, slope, roughness, contact softness, mass, centre of mass, armature, joint friction, timestep and integrator), each with physical units, a documented model and a known-answer test, and finds where each policy stops walking. The range each policy was trained on, read from the upstream config, is marked on every plot and table.

**This is a simulation proxy for the gap between a training simulator and a robot. It is not a hardware result**, and a boundary here says nothing certain about any real robot. The policies are MuJoCo Playground's, unmodified, and the fair-comparison rules below still apply: one profile per robot, not a ranking.

The task is the v0.1 tracking walk (0.5 m/s forward, 10 s, seeds 0 to 9, same fall rule). The table gives the value at which survival drops below 50% with one axis changed at a time (midpoint of the bisection bracket; "none" means 5/10 or more survived to the end of the tested grid, given in brackets). Intervals, all 27 axes and the plots are in [ATLAS.md](https://github.com/rkparikh77/humanoid-zoo/blob/main/ATLAS.md).

| Axis (nominal) | Trained range upstream | playground-apollo | playground-berkeley | playground-g1 | playground-t1 |
|---|---|---|---|---|---|
| Action delay, ms (0); control period 20 ms | none | 63 | 55 | 44 | 58 |
| Observation delay, ms (0) | none | 60 | 62 | 43 | 58 |
| Actuator lag time constant, ms (0) | none | 89 | 93 | 61 | 111 |
| Motor strength, x (1) | none | 0.80 | 0.65 | 0.81 | 0.70 |
| Torque limit, x (1) | none | 0.30 | 0.44 | 0.28 | 0.45 |
| Position gain, x (1), low / high | T1: 0.9 to 1.1; others none | 0.82 / 3.0 | 0.64 / none (3) | 0.82 / 2.9 | 0.71 / none (3) |
| Velocity gain, x (1), high | none (T1 ankles only, not mapped) | 2.4 | 4.1 | 2.0 | 2.5 |
| Sensor noise, x training amplitude (0) | 1x, all four | 3.2 | 4.2 | 2.2 | 3.5 |
| Sensor bias, x training amplitude (0) | none | 1.6 | 2.0 | 1.1 | 1.2 |
| Friction coefficient (0.6), low | Berkeley, G1: 0.4 to 1.0; T1: 0.2 to 0.6; Apollo none | 0.29 | 0.11 | 0.23 | none (0.05) |
| Slope, degrees (0), downhill / uphill | none | -17 / none (20) | -13 / 19 | -18 / 8.8 | -19 / 5.4 |
| Roughness, cm peak to peak (0) | none | 5.9 | 6.8 | 6.3 | 7.8 |
| Mass, x (1), high | Berkeley, G1: 0.9 to 1.1; T1: 0.98 to 1.02; Apollo none | 1.29 | 1.52 | 1.25 | 1.44 |

Every boundary in this table lies outside the trained range of its axis. A policy that falls there has been asked for something it was never trained to do; the number is the released checkpoint's margin, not a fault in it.

![Survival of the Berkeley Humanoid policy as each axis moves away from nominal, with the trained range shaded](https://raw.githubusercontent.com/rkparikh77/humanoid-zoo/main/atlas/oat_survival_playground-berkeley.png)

What the atlas found (details and intervals in [ATLAS.md](https://github.com/rkparikh77/humanoid-zoo/blob/main/ATLAS.md) and the 3-page [technical note](https://github.com/rkparikh77/humanoid-zoo/blob/main/docs/NOTE.md)):

- **Inside the trained ranges nothing broke, in 10 s walks.** No one-at-a-time value inside an upstream randomisation range caused a fall. For the Berkeley, G1 and T1 policies, 200 of 200 points drawn uniformly from all their randomised axes at once (noise at the training amplitude, axes with no upstream range held at nominal, ten seeds shared among the points) survived: 95% Wilson interval 0.98 to 1.00, so a failure rate of at most 1.9% for this sampling scheme, this command and a 10 s episode, under the v0.1 fall rule (torso tilt above 60 degrees or base below 0.6 of its starting height). Apollo has no randomised axis upstream, so its check is only the ten seeds at training noise: 10/10 [0.72, 1.00].
- **Timing breaks all four at about the same place.** Each policy stops walking at 44 to 63 ms of action delay and 43 to 62 ms of observation delay, which is 2.2 to 3.2 control steps of 20 ms. Fractions of a step use a blend model; at whole steps, which need none, every robot kept at least 8/10 at two steps (40 ms), between 0/10 and 8/10 at three, and 0/10 at four. None of that was in training.
- **A constant sensor bias breaks the policies at a smaller amplitude than noise, mostly because it is a larger error.** In multiples of the training noise amplitude the boundary is 2.2 to 4.2 for zero-mean noise and 1.1 to 2.0 for a constant offset. Uniform noise of amplitude A has a root-mean-square size of A/sqrt(3); by RMS the bias boundary is 0.60 to 0.87 of the noise boundary. The unit differs by channel (1x is 1.5 rad/s of joint velocity, 0.2 rad/s of gyro, 0.05 per gravity component or about 4 degrees of tilt), so calling bias "the most damaging axis" is true only relative to those reference sizes. The lowest single-channel boundaries are joint velocity (2.0 to 4.1 rad/s on every joint) and gravity (7 to 13 degrees of apparent tilt). A biased gravity reading tells the robot it is tilted, and it leans and speeds up as it should: a G1 commanded 0.5 m/s walked at 0.66 to 1.29 m/s with 1x gravity bias ([examples/gap_checks.py](https://github.com/rkparikh77/humanoid-zoo/blob/main/examples/gap_checks.py)). Bias has the largest total-order index on all four robots in the pre-registered box; that box reaches past the bias boundary and stops short of the delay boundary, so the ranking partly restates the box.
- **Effects compound.** When all 17 continuous axes vary together inside a box that I fixed in advance as "plausible model error", only 18 to 41 of 512 points survive per robot (4% to 8%), although most box edges are survivable one at a time. Some pairs interact strongly: the Apollo policy survives position gain x0.86 alone (10/10) and velocity gain x1.94 alone (10/10) but not the two together (0/10).
- **Simulator numerics matter for one robot.** Berkeley, G1 and T1 walk under all four MuJoCo integrators at their released timestep and below. Apollo falls under Euler and RK4 at its released 5 ms; a check with no policy in the loop shows the model itself diverges there, so this is mostly the simulator.
- **Several of my predictions were wrong**, and are reported as such in [PREDICTIONS.md](https://github.com/rkparikh77/humanoid-zoo/blob/main/PREDICTIONS.md), which was committed before the runs: action delay is among the three most important axes by total-order index on one robot only, the slope and roughness boundaries are wider than I guessed, and Apollo tolerates 60 ms of delay.

```bash
humanoid-zoo gap axes                       # the axes, their units, grids and models
humanoid-zoo gap run playground-berkeley    # writes gap_results/playground-berkeley.json (about 10,600 episodes)
humanoid-zoo gap atlas                      # reads gap_results/*.json, writes ATLAS.md and atlas/*.png
```

From Python a perturbation is a dict, and perturbations compose ([examples/gap_quickstart.py](https://github.com/rkparikh77/humanoid-zoo/blob/main/examples/gap_quickstart.py)):

```python
from humanoid_zoo import GapRig
from humanoid_zoo.adapters import controller_class

rig = GapRig(controller_class("playground-berkeley")())
ep = rig.set_gap({"action_delay": 20, "friction": 0.3, "noise": 1}).run(duration=10.0, command=(0.5, 0.0, 0.0), seed=0)
```

Output of the example on this machine:

```text
nominal                                              walked 4.33 m
20 ms action delay                                   walked 4.96 m
friction 0.3                                         walked 4.15 m
20 ms delay + friction 0.3 + training-level noise    walked 4.69 m
60 ms action delay                                   fell at 0.7 s
```

An empty dict reproduces a v0.1 episode bit for bit; a test checks this against the committed v0.1 result files. Compute: 10 seeds; 222 to 228 one-at-a-time values per robot; a Saltelli design with N = 256 base rows over 17 axes (4864 episodes per robot); 3 pair maps of 7 x 7 values; 200 trained-box points (10 for Apollo, which has no randomised axis); about 10,600 episodes per robot and 42,300 in all. That took about 55 minutes of wall time on 4 to 6 processes (about 113 CPU-minutes, which includes rerunning the joint stages after a seed-assignment bug was found in review) on a laptop that other jobs were loading heavily at the time; a single episode takes 0.06 to 0.11 s on an idle machine.

Caveats that matter most: one command (0.5 m/s forward) and one 10 s episode length; the joint box is my own guess and the Sobol indices describe that box only, in which most points fall; the pre-registered first-order estimator is too noisy to use at this sample size and is reported as such, while the binned first-order indices and the "chaos floor" in the atlas were added after seeing the first results, are labelled post hoc and carry no headline on their own; with ten seeds a single cell is weak evidence. The models and formulas are derived in [docs/DERIVATIONS.md](https://github.com/rkparikh77/humanoid-zoo/blob/main/docs/DERIVATIONS.md).

### Related work

- [MuJoCo Playground](https://github.com/google-deepmind/mujoco_playground) trains these policies with domain randomisation and sensor noise; the atlas reads its ranges from that code and asks what lies outside them.
- [Real-World RL suite](https://github.com/google-research/realworldrl_suite) (Dulac-Arnold et al.) adds delays, noise and perturbations to dm_control tasks for training and benchmarking RL algorithms. It does not target released humanoid policies or report failure boundaries.
- [Robust Gymnasium](https://github.com/SAIL-Research-Lab/Robust-Gymnasium) is a benchmark of robust-RL tasks with perturbed observations, actions and dynamics, again aimed at training algorithms.
- [SALib](https://github.com/SALib/SALib) is the standard Python library for Sobol and Morris analysis. The estimators here are a small numpy implementation of the same Saltelli and Jansen formulas, tested on the Ishigami function, to keep the dependency list short; use SALib for anything beyond this.

I did not find an existing tool that maps failure boundaries of these released humanoid checkpoints against their own training ranges. The search was short (GitHub and PyPI, about 15 minutes), so I may have missed one.

## What it looks like

Each clip: walking at 0.5 m/s, then a 0.4 m/s push from the right (red arrow). Made with `humanoid-zoo video <controller> --push 0.4`.

| Unitree G1 | Booster T1 | Apptronik Apollo | Berkeley Humanoid |
|---|---|---|---|
| ![G1 walking and taking a push](https://raw.githubusercontent.com/rkparikh77/humanoid-zoo/main/media/playground-g1.gif) | ![T1 walking and taking a push](https://raw.githubusercontent.com/rkparikh77/humanoid-zoo/main/media/playground-t1.gif) | ![Apollo walking and taking a push](https://raw.githubusercontent.com/rkparikh77/humanoid-zoo/main/media/playground-apollo.gif) | ![Berkeley Humanoid walking and taking a push](https://raw.githubusercontent.com/rkparikh77/humanoid-zoo/main/media/playground-berkeley.gif) |

Policies: MuJoCo Playground authors (Apache-2.0). Robot models: Unitree Robotics (BSD-3-Clause), Booster Robotics (Apache-2.0), Apptronik (Apache-2.0) and Hybrid Robotics (BSD-3-Clause), via MuJoCo Menagerie. The clips are my renderings; they show simulation, not hardware.

## Install

```bash
pip install humanoid-zoo            # numpy, mujoco, onnxruntime, matplotlib
pip install "humanoid-zoo[video]"   # for GIFs (Pillow)
```

The first use of a controller downloads its policy and model (about 150 MB for all four) from GitHub into `~/.cache/humanoid-zoo` (override with `HUMANOID_ZOO_CACHE`). Each file is checked against its git blob hash.

## Usage

```bash
humanoid-zoo list
humanoid-zoo run playground-t1 --tests track,push,survive,mismatch --seeds 10   # writes results/playground-t1.json
humanoid-zoo scorecard        # reads results/*.json, writes scorecard.json, SCORECARD.md, push_survival.png
humanoid-zoo video playground-t1
```

A full run of one controller with 10 seeds took 65 to 100 s on this machine, with the four running at the same time.

From Python ([examples/quickstart.py](https://github.com/rkparikh77/humanoid-zoo/blob/main/examples/quickstart.py)):

```python
from humanoid_zoo import Push, Rig
from humanoid_zoo.adapters import controller_class

rig = Rig(controller_class("playground-t1")())
episode = rig.run(duration=8.0, command=(0.5, 0.0, 0.0), seed=0, pushes=[Push(time=3.0, delta_v=0.4, direction_deg=90)])
```

Output on this machine:

```text
robot mass      31.6 kg
push impulse    12.6 N s from the right, at t = 3.0 s
fell            False
distance walked 3.54 m forward in 8.0 s
largest tilt    5.2 deg
```

## How it works

**One interface** ([controller.py](https://github.com/rkparikh77/humanoid-zoo/blob/main/src/humanoid_zoo/controller.py)). A controller has a `Spec` (robot, source, licence, simulator timestep, control period, action scale, base and torso body names, where its gains come from, and any settings it needs that differ from the common protocol) and five methods: `load_model()`, `init_state(model, data)`, `reset()`, `observe(model, data) -> dict` and `act(obs, command) -> data.ctrl`. The command is (forward speed, leftward speed, yaw rate) in the robot's heading frame. `act` returns joint position targets for position-actuated models or torques for motor-actuated ones.

**One episode runner** ([sim.py](https://github.com/rkparikh77/humanoid-zoo/blob/main/src/humanoid_zoo/sim.py)). `Rig.run` steps MuJoCo, calls the controller at its control rate, applies pushes, and records base position, heading-frame velocity, yaw rate, torso tilt and joint work, all from simulator state.

**One protocol** ([protocol.py](https://github.com/rkparikh77/humanoid-zoo/blob/main/src/humanoid_zoo/protocol.py)). Every constant that defines a test is in that file.

| Test | What is run | Score |
|---|---|---|
| Velocity tracking | 5 commands x seeds, 10 s each, first 2 s ignored | RMSE of 1 s window means of heading-frame velocity (m/s) and yaw rate (rad/s) against the command |
| Push recovery | push sizes 0.2 to 1.6 m/s in steps of 0.2 x 4 directions (front, left, back, right in the heading frame) x seeds, standing (zero command) and walking (0.5 m/s); onset between 3 and 4 s chosen by the seed; watched for 4 s; plus the same episodes with no push as a control | survival rate per size with a 95% Wilson interval; largest size with at least 50% survival at it and below it, with an interval from resampling seeds |
| Survival | 30 s, new command every 3 s drawn by the seed from vx in [-0.5, 1.0], vy in [-0.3, 0.3], yaw rate in [-0.5, 0.5] | count that never fell with a 95% Wilson interval; mean upright time if any fell |
| Energy | the forward 0.5 and 1.0 m/s tracking episodes, after the first 2 s | mechanical cost of transport |
| Model mismatch | mass (with inertia) or contact friction (foot-floor, and the few self-collision pairs) scaled by 0.8, 0.9, 1.0, 1.1, 1.2; walking at 0.5 m/s with one 0.6 m/s push sized from the nominal mass | survival rate per scale |

**What a seed changes.** MuJoCo and a fixed policy are deterministic, so repeating a trial would give a fake interval. The seed sets a small perturbation of every starting joint angle (up to 0.02 rad), the push onset time (and so the gait phase at impact), and the command sequence in the survival test. The same seed gives bit-identical results (the ONNX session runs on one thread). For tracking and survival the policy is deterministic and the only thing a seed changes is that small start perturbation (and the commands, for survival), so those intervals are narrow and should be read as repeatability, not as uncertainty about the policy.

**What counts as a fall.** The torso's vertical axis is more than 60 degrees from upright, or the base is below 60% of its starting height, or the simulation diverged (non-finite state, or MuJoCo reset itself after a bad acceleration). The episode stops there. Height is needed because in these models only the feet collide with the floor, so a fallen robot sinks through it. [examples/fall_check.py](https://github.com/rkparikh77/humanoid-zoo/blob/main/examples/fall_check.py) switches the rule off and lets 640 push trials run on for 10 s: all 297 trials that the rule flags within 4 s did end on the ground (82 Apollo, 39 Berkeley Humanoid, 83 G1, 93 T1), and none recovered after being flagged.

## Fair-comparison rules

The idea is borrowed from Kunapuli, Welde, Jayaraman and Kumar, "Leveling the Playing Field: Carefully Comparing Classical and Learned Controllers for Quadrotor Trajectory Tracking" ([arXiv:2506.17832](https://arxiv.org/abs/2506.17832), 2025). That paper is about quadrotors, not humanoids; what carries over is its point that a comparison only means something if every controller gets the same task, the same information and the same care.

The same for every controller:

- control rate (50 Hz) and command definition;
- the test protocol, the seeds, the fall definition and the scoring code;
- pushes defined relative to robot mass and heading, with a fixed 0.1 s duration;
- foot-floor friction (0.6 in every model as shipped), MuJoCo's Newton solver with 3 iterations, pyramidal friction cones (all as set in the released MJCFs);
- no tuning of any controller by me: gains, action scale and default pose are the ones in the release.

Where a controller needs its own settings (also printed in each result file):

- **Timestep and integrator.** G1, T1 and Berkeley Humanoid run at 0.002 s with the Euler integrator. Apollo was released at 0.005 s with implicitfast, and is run that way.
- **Start pose.** Each controller starts from the keyframe its upstream play script uses: G1 `knees_bent`, T1 `home`, Apollo `stand`. The upstream Berkeley Humanoid script asks for a keyframe index the model does not have, so MuJoCo gives it the model's default pose; I start it from `home`, the training start pose, instead.
- **Scene.** The upstream T1 play script loads the rough-terrain scene. This project tests on flat ground only, so T1 runs in Playground's flat-terrain scene for the same robot. The other three use the scene their script uses. Apollo started from `knees_bent` with a zero command fell in some of my trial runs; change `start_key` in its adapter to see this.
- **Gait clock.** T1 and Apollo freeze the gait clock at zero command and Apollo's gait frequency rises with command size, as in their upstream scripts. G1 and Berkeley Humanoid keep stepping at 1.5 Hz.
- **Damping.** G1, T1 and Berkeley Humanoid model the PD damping term as joint damping. Apollo has actuator damping and joint damping as well. Joint torque for the energy score is actuator force plus passive joint force for every robot, so any real passive damping in a joint is counted as if the motor produced it.

Things that are not equal and that you should keep in mind: the robots differ in size, mass and number of joints (12 to 32), and the push point is at a different height on each, so this describes released controller-plus-robot packages one by one. It does not rank them and it does not compare learning algorithms. All four policies also come from one training pipeline, so the comparison is narrower than the table makes it look.

## Add a controller

One adapter file plus one registry line. [adapters/builtin.py](https://github.com/rkparikh77/humanoid-zoo/blob/main/src/humanoid_zoo/adapters/builtin.py) is a complete torque-actuated example in about 50 lines, and [adapters/playground_t1.py](https://github.com/rkparikh77/humanoid-zoo/blob/main/src/humanoid_zoo/adapters/playground_t1.py) is a real one.

1. Subclass `Controller` in `src/humanoid_zoo/adapters/<name>.py`. Fill in the `Spec`, including source URL, licence, and the command and kick ranges the policy was trained on (`trained_commands`, `trained_kick`). A test fails if a protocol command is outside them.
2. `load_model()` returns the `mujoco.MjModel` (download it with `assets.fetch` at a pinned commit; do not copy other people's weights into the repo). Set the timestep the policy needs.
3. `observe(model, data)` is the observation builder. Match the release exactly: sensor names, frames, ordering, default pose, masked joints. A policy only works if these match.
4. `act(obs, command)` returns `data.ctrl`.
5. Add `"<name>": "humanoid_zoo.adapters.<name>:<Class>"` to `REGISTRY` in [adapters/__init__.py](https://github.com/rkparikh77/humanoid-zoo/blob/main/src/humanoid_zoo/adapters/__init__.py).
6. Run `humanoid-zoo run <name>` and add it to the slow test.

## Provenance and licences

Downloaded at runtime, never redistributed here. Policies and scene files come from [google-deepmind/mujoco_playground](https://github.com/google-deepmind/mujoco_playground) at commit `380e5bdc05fd9b5cbb8df3067e888b00f0f79c02` (Apache-2.0), folder `rss2025/mujoco_playground`. Meshes and base robot files come from [google-deepmind/mujoco_menagerie](https://github.com/google-deepmind/mujoco_menagerie) at commit `1b86ece576591213e2b666ebf59508454200ca97`, the commit Playground itself pins.

| Controller | Policy file (Playground, Apache-2.0) | Observation / action size | Scene and gains (Playground, Apache-2.0) | Robot model (Menagerie folder, model licence, maker) |
|---|---|---|---|---|
| playground-g1 | `experimental/sim2sim/onnx/g1_policy.onnx` | 103 / 29 | `_src/locomotion/g1/xmls` | `unitree_g1`, BSD-3-Clause, Unitree Robotics |
| playground-t1 | `experimental/sim2sim/onnx/t1_policy.onnx` | 85 / 23 | `_src/locomotion/t1/xmls` | `booster_t1`, Apache-2.0, Booster Robotics |
| playground-apollo | `experimental/sim2sim/onnx/apollo_policy.onnx` | 112 / 32 | `_src/locomotion/apollo/xmls` | `apptronik_apollo`, Apache-2.0, Apptronik |
| playground-berkeley | `experimental/sim2sim/onnx/bh_policy.onnx` | 52 / 12 | `_src/locomotion/berkeley_humanoid/xmls` | `berkeley_humanoid`, BSD-3-Clause, Hybrid Robotics |

Each adapter follows the matching `experimental/sim2sim/play_*_joystick.py` script in Playground: observation = base linear velocity, gyro, gravity direction, command, joint positions minus default pose, joint velocities, last action, gait phase (cos, sin); action x scale + default pose = joint position targets; 50 Hz. `pytest -m slow` downloads each of those scripts and runs it next to the adapter (see [Tests](#tests)). The policy files are fed exactly these inputs and are not retrained, fine-tuned or edited.

Copyright notices from the licence files at the pinned commits: MuJoCo Playground, Copyright Google LLC (file headers), Apache-2.0. Unitree G1 model, "Copyright (c) 2016-2023 HangZhou YuShu TECHNOLOGY CO.,LTD. ("Unitree Robotics")", BSD-3-Clause. Berkeley Humanoid model, "Copyright (c) 2024 Hybrid Robotics", BSD-3-Clause. Apptronik Apollo model, "Copyright 2024 Apptronik", Apache-2.0. Booster T1 model, Apache-2.0 (its licence file names no copyright holder; the model's README credits Booster Robotics).

The GIFs and plots in this repository are renderings I made of those models driven by those policies. As I read the two licences, both allow use and redistribution with attribution, which is given here; if you reuse the clips, keep the credits. The code in this repository is MIT.

If you use the policies or models, cite and credit their authors, not this project.

## Limitations

- Simulation only. These results say nothing about how any of these controllers or robots behave on hardware.
- The scorecard is on flat ground only. The atlas adds slopes and a random heightfield, with one fixed terrain pattern and a fall rule whose height check is at most the roughness height more lenient.
- The atlas is a simulation proxy for model error. Its perturbation models are simple on purpose (one time constant for all joints, a constant delay, uniform noise, one global mass scale), and real hardware differs from a simulator in ways none of these axes capture.
- These specific released checkpoints, at the pinned commits, in MuJoCo 4.1.0. A different checkpoint, MuJoCo version or contact setting can change the numbers.
- The atlas code (heightfield floor, model edits) was run on MuJoCo 4.1.0 only; older versions that the package still allows are untested for it.
- The policies were trained in MJX / MuJoCo Warp and are run here in C MuJoCo, as their authors' own sim2sim scripts do. Some sim-to-sim gap is already in every number.
- Each adapter is checked against the upstream play script by a test: same compiled model, and identical observations and joint targets on every state the upstream script visits in 4 s. That shows the adapters do what the authors' sim2sim scripts do. It does not show that those scripts reproduce the training setup exactly. I did not run the training environments (they need JAX).
- The intervals are nominal. A test simulates their coverage: the 95% Wilson interval contained the truth 92% to 98% of the time for 10 or 40 independent trials, about 87% when the four trials of a seed share a strongly seed-dependent survival chance, and the percentile bootstrap over 10 normal values about 89%. They reflect variation over seeds as defined above (start pose, push timing, commands) and do not cover model uncertainty.
- A push trial is watched for 4 s. Some robots fall later than that (see the Apollo note above).
- Cost of transport is mechanical joint work only, with negative work counted as cost (no regeneration). It ignores motor losses, friction inside the joints and rotor inertia, and it is not comparable across robots of different size in any deep sense.
- Pushes are four horizontal directions through the centre of mass of the torso link, which is not the robot's centre of mass. No pushes on limbs, no vertical or twisting pushes.
- The four controllers share one training pipeline, so this is not yet a comparison across methods.

## Not yet

- Controllers from other sources: unitree_rl_gym G1/H1 (TorchScript, needs torch), ASAP, AMO and others.
- Model-predictive control baselines (for example MuJoCo MPC) under the same pushes.
- Motion-tracking policies and tracking-error metrics.
- Stairs and structured terrain; the atlas has slopes and random roughness only.
- The global sensitivity analysis in a smaller joint box (`humanoid-zoo gap run <controller> --stages sobol --box-scale 0.5`), where more points survive.
- Training, GPU simulators, hardware.

## Tests

```bash
pip install -e ".[test,video]"
pytest            # 64 tests. 43 for the atlas: every perturbation against a known answer (a delay of k steps shifts the action sequence by k, lag step response, noise amplitude, friction stopping distance, slope by ray cast, Ishigami indices), and 21 harness tests on a built-in 2 kg puck and a falling pole: exact impulse, known velocity, energy, fall rule, determinism, intervals and their coverage, commands inside the trained ranges
pytest -m slow    # 36 tests; 16 for the atlas on the real robots (an empty perturbation reproduces the committed v0.1 results bit for bit; every axis really changes the episode; friction, contact softness and slope reach the foot contacts); the other 20 download the four real controllers; each must walk 10 s, stand 10 s, reach the push window without falling, match its upstream play script exactly, and observe the velocity the harness measures
```

## Licence

MIT for the code in this repository. Third-party policies and models keep their own licences, listed above.
