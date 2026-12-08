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
