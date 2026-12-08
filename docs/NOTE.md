# What breaks a released humanoid walking policy first? A simulation atlas

Technical note for humanoid-zoo 0.2, 2026-12-07. Simulation only (CPU MuJoCo 4.1.0).

## 1. Question

A locomotion policy trained in simulation meets, on hardware, effects its simulator did not
model or modelled wrongly: latency, weaker or slower actuators, biased sensors, different
friction, ground that is not flat. Which of these breaks a policy first, and do they add up or
multiply? This note answers a narrower question that can be answered on a laptop: **inside one
simulator, which perturbations of the simulation loop break four released policies first.**
That is a proxy for the real gap. It is not a measurement of it, no robot was involved, and the
perturbation models are far simpler than hardware.

The policies are the four MuJoCo Playground joystick policies (Unitree G1, Booster T1,
Apptronik Apollo, Berkeley Humanoid) released by the Playground authors (Zakka et al.,
arXiv:2502.08844), run unmodified through the adapters of humanoid-zoo 0.1, which a test
matches to the authors' own sim2sim scripts. The robots differ in mass (16 to 81 kg), joints
and training settings, so results are read per robot. Nothing here ranks the policies or says
anything about the robots or their makers.

## 2. Method

**Task and outcome.** Walk at 0.5 m/s forward for 10 s (the v0.1 tracking protocol). A fall is
the v0.1 rule: torso tilt above 60 degrees or base below 0.6 of its starting height, measured
above the local ground on a slope. Outcomes: survived, fraction of the episode upright,
velocity-tracking RMSE. Ten seeds (0 to 9), the same at every setting; the seed sets the start
pose, the noise stream and bias signs.

**Perturbations.** Nineteen axes, each a small change to the simulation loop with a stated model
(derived and tested in [DERIVATIONS.md](https://github.com/rkparikh77/humanoid-zoo/blob/main/docs/DERIVATIONS.md)):
action and observation delay (first-order hold for fractions of a control step), motor
strength, torque limit, first-order actuator lag, position and velocity gain scale, sensor noise
and constant bias in units of the upstream training noise amplitude (all channels, and each of
five channels alone), friction coefficient, ground slope, heightfield roughness, contact time
constant, mass scale, torso centre-of-mass offset, armature, joint friction loss, physics
timestep and integrator. An empty perturbation reproduces v0.1 bit for bit.

**Trained ranges.** For each robot the noise scales and domain-randomisation ranges were read
from the upstream `joystick.py` and `randomize.py` at the pinned commit: friction 0.4 to 1.0
(G1, Berkeley) or 0.2 to 0.6 (T1), link mass x0.9 to 1.1 (G1, Berkeley) or x0.98 to 1.02 (T1),
armature x1 to 1.05, joint friction loss x0.5 to 2 (G1) or x0.9 to 1.1, position gain x0.9 to
1.1 (T1 only), uniform sensor noise at fixed amplitude (all four). Apollo has no registered
randomiser. None of the four configs contains delay, lag, bias, slope or roughness (these are
the flat-terrain tasks).

**Analyses**, fixed in [PREDICTIONS.md](https://github.com/rkparikh77/humanoid-zoo/blob/main/PREDICTIONS.md)
before any perturbed run:

1. One axis at a time: survival per value with Wilson intervals; the value where survival first
   drops below 50% moving away from nominal, with an interval from resampling seeds; a bisection
   bracket (5 halvings, all seeds).
2. All 17 continuous axes jointly, uniform in a pre-registered box of "plausible model error"
   (for example delays 0 to 40 ms, gains x0.7 to 1.3, noise and bias 0 to 3x, friction 0.3 to
   1.0, slope within 5 degrees): Saltelli design, N = 256 base rows, 4864 episodes per robot,
   first-order and total-order Sobol indices of the time upright, bootstrap over rows. The
   estimators are tested against the closed-form indices of the Ishigami function.
3. 7 x 7 survival maps for the pairs among each robot's three axes with the largest total-order index.
4. Survival at every tested value inside a trained range, and of 200 points drawn from each
   robot's whole trained box with noise at the training amplitude.

About 10,600 episodes per robot, 42,300 in all.

## 3. Results

Full tables, intervals and figures: [ATLAS.md](https://github.com/rkparikh77/humanoid-zoo/blob/main/ATLAS.md).

**3.1 Inside the trained ranges, nothing broke.** Every one-at-a-time value inside an upstream
range gave 10/10, and 200/200 trained-box points survived for each robot (95% Wilson interval
0.98 to 1.00). The prediction that such failures are rare held.

**3.2 Boundaries, one axis at a time** (bisection midpoints; Apollo / Berkeley / G1 / T1):

| Axis | Trained? | 50% boundary |
|---|---|---|
| Action delay | no | 63 / 55 / 44 / 58 ms |
| Observation delay | no | 60 / 62 / 43 / 58 ms |
| Actuator lag time constant | no | 89 / 93 / 61 / 111 ms |
| Motor strength (kp, kd and limit together) | no | x0.80 / 0.66 / 0.81 / 0.70 |
| Torque limit alone | no | x0.30 / 0.44 / 0.28 / 0.45 |
| Position gain, low side | T1 only | x0.82 / 0.64 / 0.82 / 0.71 |
| Sensor noise, all channels | 1x | 3.2 / 4.2 / 2.2 / 3.5 x training |
| Sensor bias, all channels | no | 1.6 / 2.0 / 1.1 / 1.2 x training |
| Friction, low side | yes, except Apollo | 0.29 / 0.11 / 0.23 / not reached by 0.05 |
| Slope, downhill | no | 17 / 13 / 18 / 19 degrees |
| Slope, uphill | no | not reached by 20 / 19 / 8.8 / 5.4 degrees |
| Roughness | no | 5.9 / 6.8 / 6.3 / 7.8 cm |
| Mass, high side | yes, except Apollo | x1.29 / 1.52 / 1.25 / 1.44 |

Seed-bootstrap intervals are 4 to 13 ms wide for action delay and up to 1x wide for noise and
bias; they are in the atlas. Three things stand out.

*Timing.* All four policies stop walking at two to three control steps of delay, in either
direction of the loop, and tolerate one step (20 ms) with 10/10. A first-order lag is more
benign than a pure delay of the same size (boundaries 61 to 111 ms).

*Bias against noise.* A constant offset breaks the policies at roughly half the amplitude that
zero-mean noise does. The policies were trained with noise that averages out; an offset on the
gravity vector or on joint velocity does not. Per channel, the lowest bias boundaries are on
joint velocity (1.3 to 2.7x, where 1x is 1.5 rad/s) and gravity (1.7 to 3.2x, where 1x is 0.05).

*Torque margin and strength.* Halving the torque limit costs nothing (10/10 on every robot), but
scaling the whole actuator to x0.7 makes Apollo and the G1 fall 10/10 and the T1 5/10. The
low-gain side is what hurts, not saturation.

Contact softness (x0.5 to 8) never reached a boundary on any robot, nor did lighter-than-nominal
mass (down to x0.5).

**3.3 Simulator numerics.** Berkeley, G1 and T1 gave 10/10 under Euler, RK4, implicit and
implicitfast at their released 2 ms and at 1 ms; failures begin at 4 to 5 ms for the implicit
integrators and at 5 to 10 ms for Euler. Apollo (released: implicitfast, 5 ms) fell 10/10 under
Euler at 2 to 5 ms and under RK4 at 4 and 5 ms. Holding Apollo's keyframe targets with no policy
shows the model itself diverging under Euler from 2.5 ms and under RK4 from 4 ms. A likely cause:
its actuators carry a velocity gain, and the largest ratio of that gain times the step to the
rotor inertia is 9.8 at 5 ms, where explicit Euler on a bare damped rotor is unstable above 2
(link inertia relaxes that bound, which is why 2 ms still holds). So most of Apollo's dependence on the
integrator is the simulator's stability, not the policy. Two cells (Euler 2 ms, RK4 2.5 ms) are
stable without the policy and fail with it; I have no explanation for those.

**3.4 Jointly, effects compound.** In the pre-registered box only 30, 50, 18 and 39 of 512
independent points survived (Apollo, Berkeley, G1, T1; Wilson intervals within 0.02 to 0.13),
and the mean time upright was 18% to 28% of the episode. A few box edges are fatal alone (bias
at 3x on every robot; position gain at x0.7 on Apollo, the G1 and the T1; noise at 3x
on the G1), but most are survivable alone, so the joint failure rate is mainly compounding.

The Sobol indices in this box have to be read with care, and two post hoc additions make that
possible (both labelled as such in the atlas):

- The Saltelli first-order estimator at N = 256 is noise here (its sum over axes is -0.5 for
  Apollo and 1.7 for Berkeley). A binned estimator that uses all 4864 points gives stable
  values. **Sensor bias has the largest first-order index on every robot** (0.14 to 0.28, lower
  interval ends 0.11 to 0.23), followed by action delay (0.06 to 0.10) and motor strength or
  position gain (0.03 to 0.09). Friction is 0.02 to 0.03 on every robot. First-order indices sum to 0.5
  to 0.7.
- Total-order indices are large for almost every axis (0.2 to 0.6), including ones that are
  harmless alone. Part of that is chaos: rerunning the same points with one input changed by
  one part in 1e9 changes the length of 78 to 187 of 256 episodes and gives a "total-order
  index" of 0.02 [0.00, 0.05] (T1), 0.09 [0.04, 0.17] (Apollo), 0.11 [0.03, 0.21] (G1) and
  0.19 [0.13, 0.27] (Berkeley). A total-order index near that floor says nothing about its axis.
  Above it, bias leads on Apollo, Berkeley and T1 (0.57 to 0.68); on the G1, actuator lag, slope
  and bias tie at 0.57 with wide intervals.

The prediction that action delay is among the three most important axes by total-order index
was wrong (ranks 6, 3, 7 and 5). It is second or fourth by the binned first-order index. Delay
does beat friction on every robot by either index, but with overlapping intervals.

**3.5 Pairs.** The 2-D maps show 50% contours that run diagonally. For the Berkeley policy,
position gain x0.75 is survived 10/10 alone and bias 1.25x is survived 9/10 alone; together
4/10. Action delay and position gain interact less (the contour is close to a rectangle until
both are near their own limits). The maps are 10 seeds per cell, so single cells are uncertain
by about 0.3.

## 4. Limitations

- One simulator, one command, one 10 s episode length, one fixed terrain pattern. A policy that
  survives 10 s may fall later; boundaries would move with speed and command.
- The perturbation models are simple: a constant delay, one lag time constant for all joints,
  uniform noise, a single global mass scale, a constant bias with random signs. Hardware has
  backlash, torque-speed curves, thermal limits, state estimation and communication jitter, none
  of which is here.
- "Trained range" is what the pinned upstream config says. Upstream does not state that the
  released checkpoints were trained with exactly that config. My mass axis scales all links
  together while upstream scales each independently, so the trained-box draw is an approximation.
- The policies were trained in MJX or MuJoCo Warp and run here in C MuJoCo. The nominal point is
  already across one sim-to-sim gap.
- The joint box is my guess, fixed in advance. Sobol indices describe that box only, and in it
  4% to 10% of points survive, so they mostly describe time-to-fall, which is chaotic. The
  binned first-order indices and the chaos floor were added after seeing this. A smaller box
  was not run.
- Ten seeds. A 10/10 cell has a Wilson interval of [0.72, 1.00]; a boundary's bootstrap interval
  reflects seed variation only, not grid spacing. Where the bisection bracket lies outside the
  interval of the interpolated value, the grid was too coarse there and the bisection is the
  better number. Bisection assumes a single crossing; survival is not always monotone.
- 148 axis-by-robot boundaries and 10 predictions were examined. No correction for
  multiple comparisons was applied; the conclusions above rest on patterns that repeat across
  all four robots, not on single cells.
- Units for noise and bias are multiples of the training noise amplitude, which is large for
  joint velocity (1.5 rad/s). "Bias is worse than noise" is a statement in those units.

## 5. What a reader should not conclude

- Not that any of these robots would fail at these values on hardware, or survive below them.
- Not that one policy is better than another. Thresholds in physical units (ms, degrees) on
  robots of different size and actuation are not a common scale.
- Not that friction or mass "do not matter" in general: they were randomised in training, and
  the result is that the randomisation did its job inside its range.
- Not that the released policies are fragile. They were evaluated far outside what they were
  trained for, on purpose.

## 6. Reproduce

```bash
pip install humanoid-zoo==0.2.0
for c in playground-apollo playground-berkeley playground-g1 playground-t1; do
  humanoid-zoo gap run $c          # oat, numerics, sobol, pairs, trained, floor
done
humanoid-zoo gap atlas              # ATLAS.md and atlas/*.png
python examples/integrator_check.py
```

Seeds, grids and the joint box are constants in `humanoid_zoo/gap.py` and `humanoid_zoo/atlas.py`.
The committed `gap_results/*.json` hold every per-seed outcome behind the tables.
