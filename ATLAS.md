# Reality-gap atlas

Which unmodelled effects break a released humanoid locomotion policy first? Every number here is from CPU MuJoCo. It is a simulation proxy for the gap between a training simulator and a robot: no hardware was involved and nothing below is a statement about a real robot.

Task: walk at 0.5 m/s forward for 10 s. A fall is torso tilt above 60 degrees or the base below 0.6 of its starting height (above the local ground on a slope); surviving means no fall in those 10 s and says nothing about longer walks. Seeds (0 to 9, the same at every value) and tracking windows are those of the v0.1 scorecard. The policies are MuJoCo Playground's, unmodified. Each robot gets its own profile; the robots differ in size, actuation and training, so this is not a ranking.

Produced by `humanoid-zoo gap run <controller>` for each controller, then `humanoid-zoo gap atlas`. Axis definitions: `humanoid-zoo gap axes` and [docs/DERIVATIONS.md](docs/DERIVATIONS.md). "Trained range" is the range in the upstream training config at the pinned commit; it is marked in green in every plot. An axis with no upstream range reads "not randomised"; in the joint draw of section 5 such axes stay at their nominal value. Upstream sensor noise has one fixed amplitude (1x); "0 to 1" marks amplitudes up to it. Outside its trained range a policy is being asked for something it was never trained to do, so a boundary there describes the released checkpoint's margin and is not a defect of it. Predictions and their outcomes: [PREDICTIONS.md](PREDICTIONS.md).

## 1. Failure boundaries, one axis at a time

The boundary is where survival first drops below 50% moving away from the nominal value, by linear interpolation on the tested grid, with a 95% interval from resampling the 10 seeds, then a bisection bracket (5 halvings, all seeds). "Not reached" means survival stayed at or above 50% to the end of the grid. With many axes and robots, a single boundary is one of many comparisons; read the intervals. An interval of zero width (such as [0.775, 0.775]) means every seed changed between the same two grid values: the uncertainty is then the grid gap, not zero, and the bisection bracket is the better number. The bracket is fitted to these ten seeds, so its width understates the uncertainty too.

### playground-apollo (Apptronik Apollo)

| Axis | Unit | Nominal | Trained range | Boundary below nominal [95% CI] | Boundary above nominal [95% CI] | Lowest survival inside trained range |
|---|---|---|---|---|---|---|
| action_delay | ms | 0 | not randomised | - | 65.7 [56.7, 70]; bisection 63.1 to 63.8 | - |
| obs_delay | ms | 0 | not randomised | - | 63.3 [54.3, 68.9]; bisection 60 to 60.6 | - |
| motor_strength | x | 1 | not randomised | 0.762 [0.75, 0.8]; bisection 0.797 to 0.794 | not reached by 1.5 | - |
| torque_limit | x | 1 | not randomised | 0.338 [0.3, 0.35]; bisection 0.303 to 0.3 | - | - |
| actuator_lag | ms | 0 | not randomised | - | 100 [100, 100]; bisection 88.8 to 90 | - |
| kp_scale | x | 1 | not randomised | 0.775 [0.775, 0.775]; bisection 0.822 to 0.817 | 2.83 [2.56, beyond 3]; bisection 2.97 to 3 | - |
| kd_scale | x | 1 | not randomised | not reached by 0.1 | 2.5 [2.5, 2.5]; bisection 2.34 to 2.38 | - |
| noise | x training | 0 | 0 to 1 | - | 3.75 [3, 4]; bisection 3.19 to 3.25 | 10/10 at 1 |
| bias | x training | 0 | not randomised | - | 1.44 [1.29, 1.5]; bisection 1.59 to 1.62 | - |
| friction | coefficient | 0.6 | not randomised | 0.283 [0.256, 0.329]; bisection 0.291 to 0.287 | not reached by 1.5 | - |
| slope | deg | 0 | not randomised | -17.5 [-17.5, -17.5]; bisection -16.9 to -17 | not reached by 20 | - |
| roughness | cm | 0 | not randomised | - | 5.67 [5.11, 8]; bisection 5.88 to 5.94 | - |
| solref_scale | x | 1 | not randomised | not reached by 0.5 | not reached by 8 | - |
| mass_scale | x | 1 | not randomised | not reached by 0.5 | 1.26 [1.25, 1.27]; bisection 1.29 to 1.29 | - |
| com_offset | cm | 0 | not randomised | not reached by -15 | not reached by 15 | - |
| armature_scale | x | 1 | not randomised | not reached by 0.5 | 12 [12, 12]; bisection 12.5 to 12.8 | - |
| frictionloss_scale | x | 1 | not randomised | not reached by 0 | 3 [3, 3]; bisection 2.38 to 2.44 | - |
| noise_linvel | x training | 0 | 0 to 1 | - | 10 [10, 10]; bisection 10.1 to 10.2 | 10/10 at 1 |
| noise_gyro | x training | 0 | 0 to 1 | - | 15.6 [14.3, 16]; bisection 13 to 13.2 | 10/10 at 1 |
| noise_gravity | x training | 0 | 0 to 1 | - | 6.88 [6.5, 8]; bisection 7.81 to 7.91 | 10/10 at 1 |
| noise_joint_pos | x training | 0 | 0 to 1 | - | 6.5 [6.5, 6.5]; bisection 6.78 to 6.88 | 10/10 at 1 |
| noise_joint_vel | x training | 0 | 0 to 1 | - | 4 [4, 4]; bisection 4.19 to 4.25 | 10/10 at 1 |
| bias_linvel | x training | 0 | not randomised | - | 3.89 [3.57, 4]; bisection 3.62 to 3.69 | - |
| bias_gyro | x training | 0 | not randomised | - | 6.12 [5, 6.5]; bisection 5.38 to 5.47 | - |
| bias_gravity | x training | 0 | not randomised | - | 3 [2.62, 3.75]; bisection 3.19 to 3.25 | - |
| bias_joint_pos | x training | 0 | not randomised | - | 3.33 [2.71, 3.89]; bisection 4.19 to 4.25 | - |
| bias_joint_vel | x training | 0 | not randomised | - | 1.83 [1.56, 2.29]; bisection 1.94 to 1.97 | - |

![survival, playground-apollo](atlas/oat_survival_playground-apollo.png)

![tracking error, playground-apollo](atlas/oat_tracking_playground-apollo.png)

### playground-berkeley (Berkeley Humanoid)

| Axis | Unit | Nominal | Trained range | Boundary below nominal [95% CI] | Boundary above nominal [95% CI] | Lowest survival inside trained range |
|---|---|---|---|---|---|---|
| action_delay | ms | 0 | not randomised | - | 51.1 [50, 54.3]; bisection 54.4 to 55 | - |
| obs_delay | ms | 0 | not randomised | - | 67.5 [60, 70]; bisection 61.9 to 62.5 | - |
| motor_strength | x | 1 | not randomised | 0.65 [0.65, 0.65]; bisection 0.656 to 0.653 | not reached by 1.5 | - |
| torque_limit | x | 1 | not randomised | 0.45 [0.45, 0.45]; bisection 0.438 to 0.434 | - | - |
| actuator_lag | ms | 0 | not randomised | - | 97.8 [91.4, 100]; bisection 92.5 to 93.8 | - |
| kp_scale | x | 1 | not randomised | 0.6 [0.6, 0.6]; bisection 0.644 to 0.637 | not reached by 3 | - |
| kd_scale | x | 1 | not randomised | not reached by 0.1 | 4.11 [4, 4.43]; bisection 4.06 to 4.12 | - |
| noise | x training | 0 | 0 to 1 | - | 4 [4, 4]; bisection 4.19 to 4.25 | 10/10 at 1 |
| bias | x training | 0 | not randomised | - | 2 [1.62, 2.5]; bisection 2 to 2.03 | - |
| friction | coefficient | 0.6 | 0.4 to 1 | 0.144 [0.129, 0.15]; bisection 0.113 to 0.109 | not reached by 1.5 | 10/10 at 1 |
| slope | deg | 0 | not randomised | -13.1 [-15, -12.5]; bisection -13.3 to -13.4 | 18.1 [17.5, beyond 20]; bisection 18.6 to 18.8 | - |
| roughness | cm | 0 | not randomised | - | 7.14 [7, 8]; bisection 6.75 to 6.81 | - |
| solref_scale | x | 1 | not randomised | not reached by 0.5 | not reached by 8 | - |
| mass_scale | x | 1 | 0.9 to 1.1 | not reached by 0.5 | 1.75 [1.75, 1.75]; bisection 1.52 to 1.53 | 10/10 at 1.1 |
| com_offset | cm | 0 | not randomised | -12.5 [-12.5, -12.5]; bisection -13.8 to -13.9 | 12.5 [12.5, 12.5]; bisection 12.5 to 12.7 | - |
| armature_scale | x | 1 | 1 to 1.05 | not reached by 0.5 | not reached by 16 | 10/10 at 1.05 |
| frictionloss_scale | x | 1 | 0.9 to 1.1 | not reached by 0 | 12 [12, 12]; bisection 15.5 to 15.8 | 10/10 at 1.1 |
| noise_linvel | x training | 0 | 0 to 1 | - | 12 [10, 15]; bisection 12 to 12.2 | 10/10 at 1 |
| noise_gyro | x training | 0 | 0 to 1 | - | 16 [16, 16]; bisection 13.8 to 14 | 10/10 at 1 |
| noise_gravity | x training | 0 | 0 to 1 | - | 9.5 [8, 10]; bisection 9 to 9.12 | 10/10 at 1 |
| noise_joint_pos | x training | 0 | 0 to 1 | - | 9.14 [7.5, 10]; bisection 8.88 to 9 | 10/10 at 1 |
| noise_joint_vel | x training | 0 | 0 to 1 | - | 6.5 [6.5, 6.5]; bisection 6.31 to 6.41 | 10/10 at 1 |
| bias_linvel | x training | 0 | not randomised | - | 3.75 [3, 4]; bisection 4.5 to 4.56 | - |
| bias_gyro | x training | 0 | not randomised | - | 4.67 [4.11, 5.86]; bisection 4.75 to 4.81 | - |
| bias_gravity | x training | 0 | not randomised | - | 3.33 [2.71, 3.89]; bisection 3.19 to 3.25 | - |
| bias_joint_pos | x training | 0 | not randomised | - | 4.11 [4, 4.43]; bisection 4.5 to 4.56 | - |
| bias_joint_vel | x training | 0 | not randomised | - | 2.83 [2.56, 3.57]; bisection 2.72 to 2.75 | - |

![survival, playground-berkeley](atlas/oat_survival_playground-berkeley.png)

![tracking error, playground-berkeley](atlas/oat_tracking_playground-berkeley.png)

### playground-g1 (Unitree G1)

| Axis | Unit | Nominal | Trained range | Boundary below nominal [95% CI] | Boundary above nominal [95% CI] | Lowest survival inside trained range |
|---|---|---|---|---|---|---|
| action_delay | ms | 0 | not randomised | - | 47.5 [40, 50]; bisection 43.8 to 44.4 | - |
| obs_delay | ms | 0 | not randomised | - | 50 [50, 50]; bisection 43.1 to 43.8 | - |
| motor_strength | x | 1 | not randomised | 0.838 [0.8, 0.85]; bisection 0.816 to 0.812 | not reached by 1.5 | - |
| torque_limit | x | 1 | not randomised | 0.25 [0.25, 0.25]; bisection 0.284 to 0.281 | - | - |
| actuator_lag | ms | 0 | not randomised | - | 65 [65, 65]; bisection 60.3 to 61.2 | - |
| kp_scale | x | 1 | not randomised | 0.775 [0.775, 0.775]; bisection 0.827 to 0.822 | 2.62 [2.5, beyond 3]; bisection 2.84 to 2.88 | - |
| kd_scale | x | 1 | not randomised | not reached by 0.1 | 2 [1.81, 2.38]; bisection 2.03 to 2.06 | - |
| noise | x training | 0 | 0 to 1 | - | 2.17 [1.71, 2.44]; bisection 2.22 to 2.25 | 10/10 at 1 |
| bias | x training | 0 | not randomised | - | 1.17 [0.714, 1.44]; bisection 1.06 to 1.09 | - |
| friction | coefficient | 0.6 | 0.4 to 1 | 0.244 [0.229, 0.25]; bisection 0.231 to 0.228 | not reached by 1.5 | 10/10 at 1 |
| slope | deg | 0 | not randomised | -17.5 [-17.5, -17.5]; bisection -18.3 to -18.4 | 8.57 [7.5, 10.8]; bisection 8.75 to 8.91 | - |
| roughness | cm | 0 | not randomised | - | 6.4 [5.14, 7.14]; bisection 6.25 to 6.31 | - |
| solref_scale | x | 1 | not randomised | not reached by 0.5 | not reached by 8 | - |
| mass_scale | x | 1 | 0.9 to 1.1 | not reached by 0.5 | 1.25 [1.25, 1.25]; bisection 1.24 to 1.25 | 10/10 at 1.1 |
| com_offset | cm | 0 | not randomised | not reached by -15 | 12.5 [12.5, 12.5]; bisection 13.1 to 13.3 | - |
| armature_scale | x | 1 | 1 to 1.05 | not reached by 0.5 | not reached by 16 | 10/10 at 1.05 |
| frictionloss_scale | x | 1 | 0.5 to 2 | not reached by 0 | not reached by 16 | 10/10 at 2 |
| noise_linvel | x training | 0 | 0 to 1 | - | 8 [6.88, 9.5]; bisection 8.38 to 8.5 | 10/10 at 1 |
| noise_gyro | x training | 0 | 0 to 1 | - | 14.3 [11.3, 16]; bisection 14 to 14.2 | 10/10 at 1 |
| noise_gravity | x training | 0 | 0 to 1 | - | 3.89 [3.57, 4]; bisection 4.25 to 4.31 | 10/10 at 1 |
| noise_joint_pos | x training | 0 | 0 to 1 | - | 6.5 [6.5, 6.5]; bisection 6.5 to 6.59 | 10/10 at 1 |
| noise_joint_vel | x training | 0 | 0 to 1 | - | 3.75 [3, 4]; bisection 3.25 to 3.31 | 10/10 at 1 |
| bias_linvel | x training | 0 | not randomised | - | 3.4 [2.71, 4.2]; bisection 3.81 to 3.88 | - |
| bias_gyro | x training | 0 | not randomised | - | 3.5 [2, 5]; bisection 3.19 to 3.25 | - |
| bias_gravity | x training | 0 | not randomised | - | 1.5 [1.29, 1.71]; bisection 1.72 to 1.75 | - |
| bias_joint_pos | x training | 0 | not randomised | - | 3 [2, 4]; bisection 3.12 to 3.19 | - |
| bias_joint_vel | x training | 0 | not randomised | - | 1.38 [1, 1.5]; bisection 1.31 to 1.34 | - |

![survival, playground-g1](atlas/oat_survival_playground-g1.png)

![tracking error, playground-g1](atlas/oat_tracking_playground-g1.png)

### playground-t1 (Booster T1)

| Axis | Unit | Nominal | Trained range | Boundary below nominal [95% CI] | Boundary above nominal [95% CI] | Lowest survival inside trained range |
|---|---|---|---|---|---|---|
| action_delay | ms | 0 | not randomised | - | 54.3 [51.1, 63.3]; bisection 57.5 to 58.1 | - |
| obs_delay | ms | 0 | not randomised | - | 56.7 [51.1, 65.7]; bisection 57.5 to 58.1 | - |
| motor_strength | x | 1 | not randomised | 0.7 [0.662, 0.738]; bisection 0.7 to 0.697 | not reached by 1.5 | - |
| torque_limit | x | 1 | not randomised | 0.45 [0.45, 0.45]; bisection 0.447 to 0.444 | - | - |
| actuator_lag | ms | 0 | not randomised | - | 105 [100, beyond 120]; bisection 110 to 111 | - |
| kp_scale | x | 1 | 0.9 to 1.1 | 0.775 [0.775, 0.775]; bisection 0.709 to 0.705 | not reached by 3 | 10/10 at 1.1 |
| kd_scale | x | 1 | not randomised | 0.175 [0.175, 0.175]; bisection 0.156 to 0.152 | 2.5 [2.5, 2.5]; bisection 2.44 to 2.47 | - |
| noise | x training | 0 | 0 to 1 | - | 3.89 [3.57, 4]; bisection 3.44 to 3.5 | 10/10 at 1 |
| bias | x training | 0 | not randomised | - | 1.43 [1, 1.67]; bisection 1.19 to 1.22 | - |
| friction | coefficient | 0.6 | 0.2 to 0.6 | not reached by 0.05 | not reached by 1.5 | 10/10 at 0.2 |
| slope | deg | 0 | not randomised | -17.8 [-18.6, -17.5]; bisection -19.2 to -19.4 | 6.43 [4.17, 7.5]; bisection 5.31 to 5.47 | - |
| roughness | cm | 0 | not randomised | - | 7.33 [6.67, 8.67]; bisection 7.81 to 7.88 | - |
| solref_scale | x | 1 | not randomised | not reached by 0.5 | not reached by 8 | - |
| mass_scale | x | 1 | 0.98 to 1.02 | not reached by 0.5 | 1.4 [1.4, 1.4]; bisection 1.44 to 1.44 | 10/10 at 0.98 |
| com_offset | cm | 0 | not randomised | -7.5 [-7.5, -7.5]; bisection -9.06 to -9.22 | 12.5 [12.5, 12.5]; bisection 10.8 to 10.9 | - |
| armature_scale | x | 1 | 1 to 1.05 | not reached by 0.5 | not reached by 16 | 10/10 at 1.05 |
| frictionloss_scale | x | 1 | 0.9 to 1.1 | not reached by 0 | not reached by 16 | 10/10 at 1.1 |
| noise_linvel | x training | 0 | 0 to 1 | - | 8.67 [7.14, 9.78]; bisection 8 to 8.12 | 10/10 at 1 |
| noise_gyro | x training | 0 | 0 to 1 | - | 12 [10.5, 15]; bisection 12 to 12.2 | 10/10 at 1 |
| noise_gravity | x training | 0 | 0 to 1 | - | 6.5 [6.5, 6.5]; bisection 6.5 to 6.59 | 10/10 at 1 |
| noise_joint_pos | x training | 0 | 0 to 1 | - | 10 [10, 10]; bisection 10 to 10.1 | 10/10 at 1 |
| noise_joint_vel | x training | 0 | 0 to 1 | - | 6.5 [6.5, 6.5]; bisection 5.47 to 5.56 | 10/10 at 1 |
| bias_linvel | x training | 0 | not randomised | - | 2.83 [2.56, 3.57]; bisection 2.94 to 2.97 | - |
| bias_gyro | x training | 0 | not randomised | - | 4.11 [4, 4.43]; bisection 3.69 to 3.75 | - |
| bias_gravity | x training | 0 | not randomised | - | 2.17 [1.71, 2.44]; bisection 2 to 2.03 | - |
| bias_joint_pos | x training | 0 | not randomised | - | 4.6 [3.8, 5.86]; bisection 4.81 to 4.88 | - |
| bias_joint_vel | x training | 0 | not randomised | - | 2.43 [2, 2.71]; bisection 2.34 to 2.38 | - |

![survival, playground-t1](atlas/oat_survival_playground-t1.png)

![tracking error, playground-t1](atlas/oat_tracking_playground-t1.png)

### Delay in control steps

A delay of a whole number of control steps is a pure shift of the sequence and needs no model. Between whole steps the delayed signal is a straight-line blend of the two neighbouring samples (first-order hold); a real loop that holds each target for a period would instead switch part-way through it, so a boundary that falls between two whole steps is a result of that blend. Under action delay the policy's own memory of its last action is what it output, undelayed, as on a robot whose policy computer remembers what it sent. No delay was randomised in training on any of the four robots, so every row here is outside the trained range.

| Controller | Control period | Axis | Survived at 1 / 2 / 3 / 4 control steps | 50% bracket, ms | 50% bracket, control steps |
|---|---|---|---|---|---|
| playground-apollo | 20 ms | action_delay | 10/10 / 10/10 / 7/10 / 0/10 | 63.1 to 63.8 | 3.16 to 3.19 |
| playground-apollo | 20 ms | obs_delay | 10/10 / 10/10 / 6/10 / 0/10 | 60 to 60.6 | 3.00 to 3.03 |
| playground-berkeley | 20 ms | action_delay | 10/10 / 10/10 / 1/10 / 0/10 | 54.4 to 55 | 2.72 to 2.75 |
| playground-berkeley | 20 ms | obs_delay | 10/10 / 10/10 / 8/10 / 0/10 | 61.9 to 62.5 | 3.09 to 3.12 |
| playground-g1 | 20 ms | action_delay | 10/10 / 8/10 / 0/10 / 0/10 | 43.8 to 44.4 | 2.19 to 2.22 |
| playground-g1 | 20 ms | obs_delay | 10/10 / 10/10 / 0/10 / 0/10 | 43.1 to 43.8 | 2.16 to 2.19 |
| playground-t1 | 20 ms | action_delay | 10/10 / 10/10 / 3/10 / 0/10 | 57.5 to 58.1 | 2.88 to 2.91 |
| playground-t1 | 20 ms | obs_delay | 10/10 / 10/10 / 4/10 / 0/10 | 57.5 to 58.1 | 2.88 to 2.91 |

### Sensor noise and bias in physical units

Noise and bias are measured in multiples of the upstream training noise amplitude, which is a different physical size on each channel (first column below; a multiple of 1.5 rad/s of joint velocity is a large number). Any comparison of these two axes with other axes, or of one channel with another, is therefore relative to those reference sizes and would change with them. The all-channel bias axis offsets every entry of every channel at once, each with a random sign. Training used zero-mean noise at 1x on all four robots and no bias, so every bias value is outside the trained range.

What a bias means: an offset on the gravity channel tells the policy that the robot is tilted, and one on base velocity that it is moving. Leaning or speeding up is then the correct response to a wrong reading, so these boundaries measure how far the reading can be wrong before that response ends in a fall, not a flaw in the controller.

| Bias on one channel (1x) | playground-apollo | playground-berkeley | playground-g1 | playground-t1 |
|---|---|---|---|---|
| linvel (0.1 m/s) | 3.66x = 0.366 m/s | 4.53x = 0.453 m/s | 3.84x = 0.384 m/s | 2.95x = 0.295 m/s |
| gyro (0.2 rad/s) | 5.42x = 1.08 rad/s | 4.78x = 0.956 rad/s | 3.22x = 0.644 rad/s | 3.72x = 0.744 rad/s |
| gravity (0.05 per component, about 4 deg of apparent tilt) | 3.22x = 0.161 per component, about 13 deg of apparent tilt | 3.22x = 0.161 per component, about 13 deg of apparent tilt | 1.73x = 0.0867 per component, about 7 deg of apparent tilt | 2.02x = 0.101 per component, about 8 deg of apparent tilt |
| joint_pos (playground-apollo: 0.03 rad; playground-berkeley: 0.03 to 0.08 rad; playground-g1: 0.03 rad; playground-t1: 0.03 rad) | 4.22x = 0.127 rad | 4.53x = 0.136 to 0.362 rad | 3.16x = 0.0947 rad | 4.84x = 0.145 rad |
| joint_vel (1.5 rad/s) | 1.95x = 2.93 rad/s | 2.73x = 4.1 rad/s | 1.33x = 1.99 rad/s | 2.36x = 3.54 rad/s |

Noise against bias. Uniform noise of amplitude A has a root-mean-square size of A / sqrt(3); a constant offset of size A has RMS A. At equal amplitude a bias is therefore sqrt(3) times larger in RMS, which accounts for most of the difference:

| Controller | Noise boundary, x amplitude | Noise boundary as RMS | Bias boundary (amplitude = RMS) | Bias / noise by amplitude | Bias / noise by RMS |
|---|---|---|---|---|---|
| playground-apollo | 3.22 | 1.86 | 1.61 | 0.50 | 0.87 |
| playground-berkeley | 4.22 | 2.44 | 2.02 | 0.48 | 0.83 |
| playground-g1 | 2.23 | 1.29 | 1.08 | 0.48 | 0.84 |
| playground-t1 | 3.47 | 2.00 | 1.20 | 0.35 | 0.60 |

## 2. Simulator numerics

Survived out of 10, by integrator and physics timestep. The released setting is in bold.

**playground-apollo**

| Integrator | 1 ms | 2 ms | 2.5 ms | 4 ms | 5 ms | 10 ms |
|---|---|---|---|---|---|---|
| Euler | 10/10 | 0/10 | 0/10 | 0/10 | 0/10 | 0/10 |
| RK4 | 10/10 | 10/10 | 7/10 | 0/10 | 0/10 | 0/10 |
| implicit | 10/10 | 10/10 | 10/10 | 10/10 | 10/10 | 7/10 |
| implicitfast | 10/10 | 10/10 | 10/10 | 10/10 | **10/10** | 8/10 |

**playground-berkeley**

| Integrator | 1 ms | 2 ms | 2.5 ms | 4 ms | 5 ms | 10 ms |
|---|---|---|---|---|---|---|
| Euler | 10/10 | **10/10** | 10/10 | 10/10 | 10/10 | 0/10 |
| RK4 | 10/10 | 10/10 | 10/10 | 10/10 | 10/10 | 10/10 |
| implicit | 10/10 | 10/10 | 10/10 | 6/10 | 6/10 | 0/10 |
| implicitfast | 10/10 | 10/10 | 10/10 | 10/10 | 7/10 | 0/10 |

**playground-g1**

| Integrator | 1 ms | 2 ms | 2.5 ms | 4 ms | 5 ms | 10 ms |
|---|---|---|---|---|---|---|
| Euler | 10/10 | **10/10** | 10/10 | 10/10 | 10/10 | 0/10 |
| RK4 | 10/10 | 10/10 | 10/10 | 10/10 | 10/10 | 10/10 |
| implicit | 10/10 | 10/10 | 10/10 | 9/10 | 8/10 | 1/10 |
| implicitfast | 10/10 | 10/10 | 10/10 | 10/10 | 6/10 | 0/10 |

**playground-t1**

| Integrator | 1 ms | 2 ms | 2.5 ms | 4 ms | 5 ms | 10 ms |
|---|---|---|---|---|---|---|
| Euler | 10/10 | **10/10** | 10/10 | 10/10 | 0/10 | 0/10 |
| RK4 | 10/10 | 10/10 | 10/10 | 10/10 | 10/10 | 0/10 |
| implicit | 10/10 | 10/10 | 10/10 | 9/10 | 3/10 | 0/10 |
| implicitfast | 10/10 | 10/10 | 10/10 | 10/10 | 9/10 | 0/10 |

## 3. Global sensitivity

All 17 continuous axes varied together and uniformly inside the box fixed in PREDICTIONS.md (Saltelli design, N = 256 base rows, 4864 episodes per robot, one seed per row shared across its A, B and AB rows). Output: fraction of the episode spent upright. S1 is the share of output variance explained by an axis alone, ST the share that involves it at all (alone or through interactions); intervals are 95% bootstrap over rows. The indices describe this box only: widen an axis and its index grows.

**How to read the tables.** Pre-registered in PREDICTIONS.md: ST and the Saltelli S1, both for time upright. They are reported as specified, but the Saltelli S1 carries almost no information at this N: its interval includes zero in 64 of 68 axis-robot cells, 29 estimates are negative, and its sum over axes is 0.29, 1.09, 0.02, -0.28 per robot (a valid set sums to at most 1). Post hoc and exploratory, added after seeing the first results: the binned S1 (the 2N independent A and B points in 8 equal-count bins, interval from resampling rows; on a test function an axis with no effect gets an interval above zero about 10% of the time) and the chaos floor (the ST of a change of one part in 1e9; an ST at or below it says nothing about its axis). A ranking by index is relative to how the box was drawn: the bias box (0 to 3x) reaches past the one-at-a-time bias boundary on 4 of 4 robots, while the action-delay box (0 to 40 ms) does on 0, so bias coming first partly restates the choice of box and of the unit for bias.

![Sobol indices](atlas/sobol.png)

**playground-apollo**: 29/512 of the A and B rows survived [0.04, 0.08]; mean fraction of time upright 0.23. Chaos floor for ST: 0.10 [0.04, 0.18] (187/256 episodes changed length). One axis alone at a box edge (edges that are on the one-at-a-time grid) with a fall: motor_strength = 0.7: 0/10; kp_scale = 0.7: 0/10; noise = 3: 8/10; bias = 3: 0/10; friction = 0.3: 6/10.

| Axis | Box | Trained range | ST, pre-registered [95% CI] | S1, binned, post hoc [95% CI] | S1, Saltelli estimator, pre-registered [95% CI] | ST, survival output |
|---|---|---|---|---|---|---|
| bias | 0 to 3 x training | not randomised | 0.60 [0.42, 0.82] | 0.18 [0.15, 0.25] | 0.12 [-0.04, 0.34] | 0.69 |
| kp_scale | 0.7 to 1.3 x | not randomised | 0.55 [0.36, 0.79] | 0.09 [0.06, 0.15] | 0.04 [-0.07, 0.17] | 0.73 |
| kd_scale | 0.5 to 2 x | not randomised | 0.27 [0.16, 0.40] | -0.00 [-0.01, 0.04] | -0.01 [-0.08, 0.08] | 0.37 |
| mass_scale | 0.85 to 1.15 x | not randomised | 0.27 [0.15, 0.41] | 0.03 [0.01, 0.08] | 0.05 [-0.04, 0.17] | 0.51 |
| motor_strength | 0.7 to 1.1 x | not randomised | 0.25 [0.14, 0.38] | 0.07 [0.04, 0.13] | -0.10 [-0.23, 0.01] | 0.29 |
| frictionloss_scale | 0.5 to 2 x | not randomised | 0.25 [0.13, 0.40] | -0.00 [-0.01, 0.04] | 0.01 [-0.05, 0.08] | 0.55 |
| obs_delay | 0 to 40 ms | not randomised | 0.25 [0.14, 0.38] | 0.02 [0.00, 0.07] | 0.09 [-0.01, 0.21] | 0.51 |
| action_delay | 0 to 40 ms | not randomised | 0.19 [0.11, 0.29] | 0.04 [0.02, 0.10] | 0.06 [-0.03, 0.17] | 0.26 |
| noise | 0 to 3 x training | 0 to 1 | 0.18 [0.09, 0.28] | -0.00 [-0.01, 0.03] | 0.03 [-0.07, 0.18] | 0.29 |
| armature_scale | 1 to 2 x | not randomised | 0.18 [0.09, 0.29] | -0.01 [-0.01, 0.02] | 0.04 [-0.04, 0.13] | 0.40 |
| friction | 0.3 to 1 coefficient | not randomised | 0.16 [0.09, 0.25] | 0.01 [0.00, 0.05] | 0.03 [-0.08, 0.17] | 0.26 |
| solref_scale | 0.5 to 2 x | not randomised | 0.13 [0.06, 0.23] | 0.01 [-0.00, 0.05] | -0.02 [-0.08, 0.03] | 0.18 |
| com_offset | -3 to 3 cm | not randomised | 0.12 [0.05, 0.20] | 0.01 [0.00, 0.06] | 0.00 [-0.06, 0.07] | 0.29 |
| actuator_lag | 0 to 30 ms | not randomised | 0.11 [0.05, 0.19] | 0.00 [-0.01, 0.04] | -0.04 [-0.08, 0.01] | 0.22 |
| roughness | 0 to 3 cm | not randomised | 0.11 [0.05, 0.18] | 0.00 [-0.00, 0.05] | 0.04 [-0.03, 0.14] | 0.26 |
| torque_limit | 0.5 to 1 x | not randomised | 0.10 [0.05, 0.16] | -0.01 [-0.01, 0.03] | -0.04 [-0.08, 0.01] | 0.22 |
| slope | -5 to 5 deg | not randomised | 0.10 [0.05, 0.16] | -0.01 [-0.01, 0.03] | -0.03 [-0.07, 0.02] | 0.26 |

**playground-berkeley**: 41/512 of the A and B rows survived [0.06, 0.11]; mean fraction of time upright 0.27. Chaos floor for ST: 0.21 [0.13, 0.30] (145/256 episodes changed length). One axis alone at a box edge (edges that are on the one-at-a-time grid) with a fall: bias = 3: 1/10.

| Axis | Box | Trained range | ST, pre-registered [95% CI] | S1, binned, post hoc [95% CI] | S1, Saltelli estimator, pre-registered [95% CI] | ST, survival output |
|---|---|---|---|---|---|---|
| bias | 0 to 3 x training | not randomised | 0.74 [0.58, 0.94] | 0.25 [0.20, 0.32] | 0.36 [0.12, 0.62] | 0.90 |
| motor_strength | 0.7 to 1.1 x | not randomised | 0.35 [0.24, 0.49] | 0.07 [0.05, 0.13] | 0.02 [-0.10, 0.15] | 0.50 |
| kp_scale | 0.7 to 1.3 x | not randomised | 0.34 [0.24, 0.46] | 0.04 [0.02, 0.10] | 0.06 [-0.07, 0.21] | 0.56 |
| com_offset | -3 to 3 cm | not randomised | 0.34 [0.23, 0.47] | -0.00 [-0.01, 0.04] | 0.16 [0.02, 0.33] | 0.72 |
| obs_delay | 0 to 40 ms | not randomised | 0.33 [0.23, 0.46] | 0.03 [0.01, 0.08] | 0.15 [0.02, 0.30] | 0.56 |
| action_delay | 0 to 40 ms | not randomised | 0.33 [0.22, 0.45] | 0.04 [0.01, 0.10] | 0.05 [-0.08, 0.22] | 0.53 |
| noise | 0 to 3 x training | 0 to 1 | 0.32 [0.22, 0.45] | 0.01 [0.00, 0.06] | 0.04 [-0.09, 0.20] | 0.53 |
| actuator_lag | 0 to 30 ms | not randomised | 0.31 [0.21, 0.44] | 0.02 [0.01, 0.07] | 0.02 [-0.08, 0.13] | 0.58 |
| kd_scale | 0.5 to 2 x | not randomised | 0.30 [0.19, 0.43] | -0.00 [-0.01, 0.04] | 0.06 [-0.09, 0.21] | 0.50 |
| torque_limit | 0.5 to 1 x | not randomised | 0.28 [0.18, 0.39] | 0.04 [0.02, 0.09] | 0.04 [-0.08, 0.17] | 0.61 |
| mass_scale | 0.85 to 1.15 x | 0.9 to 1.1 | 0.28 [0.18, 0.40] | -0.00 [-0.01, 0.04] | 0.07 [-0.05, 0.22] | 0.56 |
| friction | 0.3 to 1 coefficient | 0.4 to 1 | 0.28 [0.17, 0.39] | 0.00 [-0.00, 0.04] | 0.03 [-0.08, 0.17] | 0.50 |
| roughness | 0 to 3 cm | not randomised | 0.23 [0.15, 0.33] | -0.01 [-0.01, 0.03] | -0.03 [-0.11, 0.05] | 0.48 |
| solref_scale | 0.5 to 2 x | not randomised | 0.22 [0.13, 0.32] | 0.01 [-0.00, 0.06] | 0.02 [-0.10, 0.15] | 0.45 |
| slope | -5 to 5 deg | not randomised | 0.22 [0.14, 0.31] | -0.00 [-0.01, 0.03] | 0.02 [-0.06, 0.10] | 0.42 |
| frictionloss_scale | 0.5 to 2 x | 0.9 to 1.1 | 0.19 [0.11, 0.28] | -0.00 [-0.00, 0.04] | 0.07 [-0.03, 0.20] | 0.27 |
| armature_scale | 1 to 2 x | 1 to 1.05 | 0.18 [0.11, 0.26] | -0.00 [-0.01, 0.04] | -0.04 [-0.13, 0.05] | 0.40 |

**playground-g1**: 18/512 of the A and B rows survived [0.02, 0.05]; mean fraction of time upright 0.18. Chaos floor for ST: 0.10 [0.03, 0.20] (121/256 episodes changed length). One axis alone at a box edge (edges that are on the one-at-a-time grid) with a fall: action_delay = 40: 8/10; motor_strength = 0.7: 0/10; kp_scale = 0.7: 0/10; kd_scale = 2: 5/10; noise = 3: 0/10; bias = 3: 0/10.

| Axis | Box | Trained range | ST, pre-registered [95% CI] | S1, binned, post hoc [95% CI] | S1, Saltelli estimator, pre-registered [95% CI] | ST, survival output |
|---|---|---|---|---|---|---|
| bias | 0 to 3 x training | not randomised | 0.54 [0.33, 0.83] | 0.12 [0.08, 0.18] | 0.09 [-0.05, 0.28] | 0.63 |
| action_delay | 0 to 40 ms | not randomised | 0.31 [0.17, 0.48] | 0.07 [0.02, 0.15] | 0.02 [-0.07, 0.16] | 0.52 |
| kp_scale | 0.7 to 1.3 x | not randomised | 0.28 [0.15, 0.49] | 0.02 [0.01, 0.06] | 0.02 [-0.10, 0.14] | 0.35 |
| obs_delay | 0 to 40 ms | not randomised | 0.21 [0.11, 0.34] | 0.03 [0.01, 0.08] | -0.03 [-0.20, 0.17] | 0.40 |
| actuator_lag | 0 to 30 ms | not randomised | 0.21 [0.11, 0.35] | 0.02 [0.01, 0.07] | 0.01 [-0.09, 0.11] | 0.23 |
| motor_strength | 0.7 to 1.1 x | not randomised | 0.15 [0.06, 0.29] | 0.01 [-0.00, 0.05] | -0.05 [-0.17, 0.06] | 0.29 |
| slope | -5 to 5 deg | not randomised | 0.15 [0.05, 0.27] | -0.01 [-0.01, 0.03] | -0.05 [-0.16, 0.02] | 0.23 |
| friction | 0.3 to 1 coefficient | 0.4 to 1 | 0.14 [0.05, 0.27] | 0.01 [0.00, 0.06] | 0.04 [-0.04, 0.15] | 0.17 |
| noise | 0 to 3 x training | 0 to 1 | 0.13 [0.08, 0.22] | 0.02 [0.00, 0.08] | 0.01 [-0.05, 0.08] | 0.35 |
| torque_limit | 0.5 to 1 x | not randomised | 0.11 [0.03, 0.23] | -0.00 [-0.01, 0.04] | 0.02 [-0.02, 0.07] | 0.17 |
| com_offset | -3 to 3 cm | not randomised | 0.11 [0.04, 0.21] | -0.00 [-0.01, 0.04] | -0.02 [-0.12, 0.06] | 0.29 |
| kd_scale | 0.5 to 2 x | not randomised | 0.10 [0.05, 0.17] | 0.01 [-0.00, 0.05] | -0.01 [-0.05, 0.04] | 0.23 |
| frictionloss_scale | 0.5 to 2 x | 0.5 to 2 | 0.10 [0.04, 0.18] | 0.01 [-0.00, 0.05] | -0.01 [-0.05, 0.04] | 0.29 |
| mass_scale | 0.85 to 1.15 x | 0.9 to 1.1 | 0.07 [0.04, 0.12] | 0.03 [0.01, 0.08] | -0.02 [-0.08, 0.04] | 0.17 |
| armature_scale | 1 to 2 x | 1 to 1.05 | 0.07 [0.02, 0.13] | -0.00 [-0.01, 0.03] | -0.04 [-0.08, 0.00] | 0.23 |
| solref_scale | 0.5 to 2 x | not randomised | 0.07 [0.02, 0.13] | -0.01 [-0.01, 0.03] | 0.02 [-0.02, 0.07] | 0.23 |
| roughness | 0 to 3 cm | not randomised | 0.03 [0.01, 0.08] | 0.00 [-0.00, 0.05] | 0.00 [-0.02, 0.03] | 0.06 |

**playground-t1**: 32/512 of the A and B rows survived [0.04, 0.09]; mean fraction of time upright 0.22. Chaos floor for ST: 0.02 [0.01, 0.06] (78/256 episodes changed length). One axis alone at a box edge (edges that are on the one-at-a-time grid) with a fall: motor_strength = 0.7: 5/10; kp_scale = 0.7: 0/10; noise = 3: 9/10; bias = 3: 0/10; slope = 5: 7/10.

| Axis | Box | Trained range | ST, pre-registered [95% CI] | S1, binned, post hoc [95% CI] | S1, Saltelli estimator, pre-registered [95% CI] | ST, survival output |
|---|---|---|---|---|---|---|
| bias | 0 to 3 x training | not randomised | 0.66 [0.46, 0.92] | 0.22 [0.17, 0.30] | 0.15 [-0.07, 0.42] | 0.70 |
| kp_scale | 0.7 to 1.3 x | 0.9 to 1.1 | 0.32 [0.20, 0.46] | 0.04 [0.02, 0.09] | 0.00 [-0.16, 0.19] | 0.57 |
| torque_limit | 0.5 to 1 x | not randomised | 0.29 [0.16, 0.45] | 0.02 [0.01, 0.06] | -0.03 [-0.15, 0.07] | 0.43 |
| action_delay | 0 to 40 ms | not randomised | 0.24 [0.14, 0.37] | 0.05 [0.02, 0.11] | -0.01 [-0.11, 0.07] | 0.33 |
| motor_strength | 0.7 to 1.1 x | not randomised | 0.24 [0.13, 0.37] | 0.04 [0.03, 0.09] | -0.05 [-0.14, 0.04] | 0.50 |
| com_offset | -3 to 3 cm | not randomised | 0.22 [0.13, 0.36] | 0.00 [-0.00, 0.05] | 0.00 [-0.08, 0.09] | 0.37 |
| obs_delay | 0 to 40 ms | not randomised | 0.22 [0.12, 0.36] | 0.02 [0.00, 0.06] | -0.11 [-0.26, 0.03] | 0.30 |
| kd_scale | 0.5 to 2 x | not randomised | 0.18 [0.09, 0.31] | 0.02 [0.01, 0.07] | -0.00 [-0.05, 0.06] | 0.40 |
| mass_scale | 0.85 to 1.15 x | 0.98 to 1.02 | 0.18 [0.09, 0.31] | 0.01 [-0.00, 0.05] | -0.02 [-0.10, 0.05] | 0.40 |
| slope | -5 to 5 deg | not randomised | 0.16 [0.08, 0.25] | 0.00 [-0.00, 0.04] | -0.05 [-0.11, 0.01] | 0.27 |
| noise | 0 to 3 x training | 0 to 1 | 0.12 [0.05, 0.22] | 0.01 [-0.00, 0.05] | 0.02 [-0.06, 0.09] | 0.17 |
| solref_scale | 0.5 to 2 x | not randomised | 0.09 [0.04, 0.16] | 0.01 [-0.00, 0.05] | -0.02 [-0.07, 0.02] | 0.20 |
| friction | 0.3 to 1 coefficient | 0.2 to 0.6 | 0.08 [0.03, 0.15] | -0.00 [-0.01, 0.04] | -0.03 [-0.11, 0.04] | 0.20 |
| actuator_lag | 0 to 30 ms | not randomised | 0.06 [0.03, 0.12] | 0.00 [-0.00, 0.04] | -0.00 [-0.07, 0.06] | 0.03 |
| roughness | 0 to 3 cm | not randomised | 0.05 [0.01, 0.11] | -0.00 [-0.01, 0.03] | -0.00 [-0.03, 0.02] | 0.17 |
| armature_scale | 1 to 2 x | 1 to 1.05 | 0.04 [0.01, 0.08] | -0.00 [-0.01, 0.05] | -0.07 [-0.19, 0.01] | 0.10 |
| frictionloss_scale | 0.5 to 2 x | 0.9 to 1.1 | 0.04 [0.01, 0.07] | -0.01 [-0.01, 0.03] | -0.05 [-0.11, -0.01] | 0.10 |

## 4. Interactions

Survival over 10 seeds on a 7 x 7 grid for each pair among the three axes with the largest ST for that robot. Each axis runs from its nominal value to 1.25 times its one-at-a-time boundary. If the axes did not interact, the 50% contour would be a rectangle.

![pairs, playground-apollo](atlas/pairs_playground-apollo.png)

![pairs, playground-berkeley](atlas/pairs_playground-berkeley.png)

![pairs, playground-g1](atlas/pairs_playground-g1.png)

![pairs, playground-t1](atlas/pairs_playground-t1.png)

## 5. Failures inside the trained range

Column 2 counts one-at-a-time grid values that lie inside an upstream randomisation range and gave fewer than 10/10. Column 3 draws 200 points uniformly from all of that robot's randomised axes at once, with sensor noise at the training amplitude and every axis that has no upstream range at its nominal value; each point is one 10 s walk under the fall rule above. Point i runs on seed i mod 10, so the draws share 10 seeds. A robot with no randomised axis upstream (Apollo) has nothing to draw, so its entry is the 10 seeds at 1x noise. The last column is the 95% Wilson upper limit on the failure probability under this sampling scheme, this command and this episode length; it is not a bound for longer walks, other commands or anything outside the box.

The box approximates the upstream randomiser and leaves parts of it out: upstream scales each link's mass independently and leaves its inertia alone (my mass axis scales all links and inertias together), adds -1 to +1 kg to the torso, jitters the default joint pose by up to 0.05 rad, and on the T1 scales ankle damping x0.5 to 2. Whether the released checkpoints were trained with exactly the pinned config is not stated upstream.

| Controller | Axes randomised upstream (as mapped here) | One-at-a-time values inside the range with a fall | Joint draw from the trained box: survived [95% Wilson] | Failure probability at most |
|---|---|---|---|---|
| playground-apollo | noise | none | 10/10 [0.72, 1.00] | 27.8% |
| playground-berkeley | noise, friction, frictionloss_scale, armature_scale, mass_scale | none | 200/200 [0.98, 1.00] | 1.9% |
| playground-g1 | noise, friction, frictionloss_scale, armature_scale, mass_scale | none | 200/200 [0.98, 1.00] | 1.9% |
| playground-t1 | noise, friction, frictionloss_scale, armature_scale, mass_scale, kp_scale | none | 200/200 [0.98, 1.00] | 1.9% |
