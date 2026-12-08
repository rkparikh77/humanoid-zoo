# Predictions for the reality-gap atlas (humanoid-zoo 0.2)

Written on 2026-12-07, before any perturbed episode was run. This file is not edited after
results exist; outcomes go in a dated "Outcome" section at the end.

## Question

Which unmodelled effects break a released humanoid locomotion policy first, and how do they
interact? Everything here is CPU MuJoCo. It is a simulation proxy for the gap between a
training simulator and a robot. No hardware is involved and no result here is a statement
about a real robot.

## Fixed design

- Policies: the four MuJoCo Playground joystick policies of v0.1, unmodified.
- Task: walk forward at 0.5 m/s for 10 s on the v0.1 tracking protocol (2 s warm-up, 1 s windows).
- Fall definition: the v0.1 one (torso tilt above 60 degrees or base below 0.6 of its starting
  height, measured above the local ground when the ground is sloped).
- Seeds: 0 to 9, the same ten at every parameter value (the seed sets the starting joint
  angles, the noise stream and the sign of sensor biases).
- Outputs: survived (yes/no), fraction of the 10 s spent upright, velocity-tracking RMSE.
- One-at-a-time grids and the joint box for the global analysis (17 continuous axes):

| Axis | Unit | Nominal | One-at-a-time values | Joint box |
|---|---|---|---|---|
| action_delay | ms | 0 | 0, 10, 20, 30, 40, 60, 80, 100 | 0 to 40 |
| obs_delay | ms | 0 | 0, 10, 20, 30, 40, 60, 80, 100 | 0 to 40 |
| motor_strength | x | 1 | 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1, 1.2, 1.5 | 0.7 to 1.1 |
| torque_limit | x | 1 | 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.8, 1 | 0.5 to 1 |
| actuator_lag | ms | 0 | 0, 5, 10, 20, 30, 50, 80, 120 | 0 to 30 |
| kp_scale | x | 1 | 0.3, 0.5, 0.7, 0.85, 1, 1.15, 1.3, 1.5, 2, 3 | 0.7 to 1.3 |
| kd_scale | x | 1 | 0.1, 0.25, 0.5, 0.75, 1, 1.5, 2, 3, 5 | 0.5 to 2 |
| noise (all channels) | x training amplitude | 0 | 0, 1, 2, 3, 5, 8, 12, 20 | 0 to 3 |
| bias (all channels) | x training amplitude | 0 | 0, 1, 2, 3, 5, 8, 12, 20 | 0 to 3 |
| friction | coefficient | 0.6 | 0.05, 0.1, 0.2, 0.3, 0.4, 0.6, 0.8, 1, 1.5 | 0.3 to 1 |
| slope | degrees, uphill positive | 0 | -20, -15, -10, -5, 0, 5, 10, 15, 20 | -5 to 5 |
| roughness | cm peak to peak | 0 | 0, 1, 2, 3, 4, 6, 8, 12 | 0 to 3 |
| solref_scale | x contact time constant | 1 | 0.5, 1, 2, 3, 5, 8 | 0.5 to 2 |
| mass_scale | x | 1 | 0.5, 0.7, 0.8, 0.9, 1, 1.1, 1.2, 1.3, 1.5, 2 | 0.85 to 1.15 |
| com_offset | cm, torso centre of mass forward | 0 | -15, -10, -5, -2, 0, 2, 5, 10, 15 | -3 to 3 |
| armature_scale | x | 1 | 0.5, 1, 1.05, 2, 4, 8, 16 | 1 to 2 |
| frictionloss_scale | x | 1 | 0, 0.5, 1, 2, 4, 8, 16 | 0.5 to 2 |

  Noise and bias are also swept one channel at a time (gyro, gravity, joint position, joint
  velocity, base linear velocity). Simulator numerics are swept one at a time only: timestep
  1, 2, 2.5, 4, 5, 10 ms crossed with the Euler, RK4, implicit and implicitfast integrators.
  The joint box is my guess at "plausible error when a simulator model meets hardware", fixed
  here. Sobol indices describe this box and no other.
- Analyses: (1) survival with Wilson intervals per value, the value where survival first
  crosses 50% moving away from nominal (linear interpolation, interval from resampling seeds)
  and a bisection refinement; (2) Saltelli design with N = 256 base rows, first-order
  (Saltelli 2010) and total-order (Jansen) indices, bootstrap over rows, primary output the
  fraction of time upright; (3) 2-D survival maps for the pairs among the three axes with the
  largest total-order index for each robot; (4) survival at every grid value inside the
  upstream training range, and survival of 200 points drawn from the whole training box.

## Hypotheses

| # | Prediction | Refuted if |
|---|---|---|
| P1 | Action delay matters more than friction: for every robot the total-order index of action_delay is larger than that of friction. | friction has the larger index for any robot |
| P2 | Action delay is among the three largest total-order indices for every robot. | it is fourth or lower for any robot |
| P3 | The 50% survival boundary for action delay is below 60 ms (three control steps) for every robot. | any robot survives 5/10 or more at 60 ms |
| P4 | Failures inside the trained range are rare: every one-at-a-time value inside an upstream randomisation range gives at least 9/10 survival, and at least 95% of the 200 training-box points survive, for every robot. | either condition fails for any robot |
| P5 | Sensor noise at the training amplitude (1x) causes no falls, and the 50% boundary for all-channel noise is above 3x, for every robot. | a fall at 1x, or a boundary at or below 3x |
| P6 | The policies do not depend on the simulator's numerics near the trained setting: 10/10 survival for all four integrators at the trained timestep and at every smaller timestep. | any such cell below 10/10 |
| P7 | These flat-ground policies have a slope boundary below 10 degrees in both directions and a roughness boundary below 5 cm. | any robot survives 5/10 or more at +10 or -10 degrees, or at 6 cm |
| P8 | Torque limits have margin: every robot survives 10/10 with half the torque limit. | any fall at torque_limit 0.5 |
| P9 | Effects interact: for every robot at least one of the three most important axes has a total-order index more than 0.1 above its first-order index. | no such axis for some robot |
| P10 | Apollo, the one policy with no registered dynamics randomiser upstream, has the narrowest boundaries on friction and mass. | another robot has a narrower surviving interval on both axes |

P4 and P6 are each many comparisons; they are stated as "all cells" so one failure refutes them.
With ten seeds a 9/10 cell has a Wilson interval of about [0.60, 0.98], so single cells are weak
evidence either way and are reported with their intervals.

## Outcome (2026-12-07, after the runs)

Everything above this line is as written before the runs. Numbers are from
[ATLAS.md](https://github.com/rkparikh77/humanoid-zoo/blob/main/ATLAS.md) and
`gap_results/*.json`; all of it is CPU MuJoCo simulation.

Correction made the same day: the first joint (Saltelli) run numbered its stacked points
straight through when assigning seeds, so the B block and 14 of the 17 AB blocks used a different
seed from the A block on the same row, against the design stated above. A review caught it from
the pattern in the indices. The joint, chaos-floor and pair stages were rerun with the fix (a test
now guards it); the verdicts for P1, P2 and P9 below are from the corrected run. The
one-at-a-time, numerics and trained-box stages were not affected.

| # | Verdict | What happened |
|---|---|---|
| P1 | Not refuted, but not established | The total-order index of action_delay is above that of friction for all four robots (Apollo 0.19 vs 0.16, Berkeley 0.33 vs 0.28, G1 0.31 vs 0.14, T1 0.24 vs 0.08), which is the stated test. The 95% intervals overlap on every robot (only slightly on the T1). The post hoc binned first-order index points the same way (0.07 to 0.11 against 0.02 to 0.03 for friction). |
| P2 | **Refuted** | By total-order index, action_delay ranks 8th (Apollo), 6th (Berkeley), 2nd (G1) and 4th (T1) of 17. Sensor bias ranks first on every robot. |
| P3 | **Refuted** | Apollo survives 7/10 at 60 ms; its boundary is 63 ms (bisection). The other three are below 60 ms: Berkeley 55, G1 44, T1 58 ms. |
| P4 | Confirmed | No one-at-a-time value inside an upstream randomisation range produced a fall (10/10 everywhere), and 200/200 points of each robot's trained box survived [0.98, 1.00]. |
| P5 | **Refuted** for the G1 | No robot fell at 1x noise. The all-channel boundary is above 3x for Apollo (3.2), Berkeley (4.2) and T1 (3.5), but the G1's is 2.2x and it fell 10/10 at 3x. |
| P6 | **Refuted** for Apollo | Berkeley, G1 and T1: 10/10 for all four integrators at the released timestep and below. Apollo (released: implicitfast, 5 ms) fell 10/10 under Euler at 2 to 5 ms and under RK4 at 4 and 5 ms, and 3/10 under RK4 at 2.5 ms. [examples/integrator_check.py](https://github.com/rkparikh77/humanoid-zoo/blob/main/examples/integrator_check.py) shows that with no policy in the loop the Apollo model itself diverges under Euler from 2.5 ms and under RK4 from 4 ms, so most of this is the simulator, not the policy. The Euler 2 ms and RK4 2.5 ms cells (model stable alone, falls with the policy) are the exceptions and are not explained. |
| P7 | **Refuted** | Downhill, every robot survived 10/10 at -10 degrees; boundaries are -13 to -19 degrees. Uphill, Apollo was never below 9/10 up to +20 and Berkeley's boundary is +19 degrees; only the G1 (+8.8) and T1 (+5.4) are below 10. Roughness boundaries are 5.9 to 7.8 cm, above the predicted 5 cm; three robots survived 6/10 or more at 6 cm. |
| P8 | Confirmed | 10/10 at half the torque limit for every robot. Boundaries: 0.28 to 0.45 of the limit. |
| P9 | Confirmed, with a caveat | For every robot each of the three largest total-order indices exceeds the first-order index of the same axis by more than 0.1 (0.26 to 0.51 with the Saltelli estimator, 0.19 to 0.46 with the post hoc binned one). The post hoc chaos floor (the index of a change of one part in 1e9) is 0.02 to 0.21, so for the second and third axes part of that gap is sensitivity to anything at all; for bias the gap (0.41 to 0.45) is above the floor's upper interval end on every robot. The 2-D maps show interaction directly on some pairs (diagonal 50% contours) and none on others. |
| P10 | Not refuted as worded; half right | Apollo has the narrowest friction interval (boundary 0.29; Berkeley 0.11, G1 0.23, T1 none down to 0.05). On mass the G1 is narrower (upper boundary 1.25 against Apollo's 1.29). No robot is narrower on both. |

What I did not predict and should have:

- **Constant sensor bias is the most damaging axis in the units used here.** Its boundary is 1.1 to
  2.0 times the training noise amplitude on every robot, well below the 2.2 to 4.2 for zero-mean
  noise of the same size. It has the largest total-order index and the largest binned
  first-order index on all four robots. Training randomised noise but not bias.
- **The joint box was too harsh to resolve the indices well.** Only 18 to 41 of 512 points
  survived (4% to 8%), although every axis alone is survivable over most of its range. That is
  itself the main interaction result, but it leaves the Sobol analysis describing time-to-fall
  in a mostly failing regime, where the Saltelli first-order estimator at N = 256 is too noisy
  to use (its sum over axes was -0.28 for the T1 and 1.09 for Berkeley; a valid set sums to at
  most 1). Two post hoc additions address this: a binned first-order estimator that uses all
  4864 points, and a measured chaos floor for the total-order index. A box half as wide is the
  obvious next run (`--box-scale 0.5`); it was not run, to stay near the compute budget.
- For three robots the 60 ms prediction was about right, but I gave no thought to observation
  delay, which breaks each policy at about the same delay as action delay (43 to 62 ms).
