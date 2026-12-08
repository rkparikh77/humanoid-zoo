# Models and formulas behind the reality-gap atlas

Each section states a model or a formula, derives it, lists its assumptions and names the test
in [tests/test_gap.py](https://github.com/rkparikh77/humanoid-zoo/blob/main/tests/test_gap.py)
that checks it numerically. Everything is simulation (CPU MuJoCo).

Notation: control period $T = 20$ ms, physics timestep $h$, policy output (joint position
target) at control step $n$ is $a_n$, observation at step $n$ is $o_n$.

## 1. Delay with a first-order hold

**Model.** A delay of $d$ seconds is $d/T = k + f$ control steps, with $k$ a whole number and
$0 \le f < 1$. The policy output is only known at control instants, so the continuous signal
between them has to be reconstructed. A first-order hold joins consecutive samples by straight
lines, $\tilde a(t) = a_n + (a_{n+1} - a_n)(t - nT)/T$ for $nT \le t \le (n+1)T$. Sampling the
reconstructed signal $d$ seconds in the past, at $t = nT - d = (n - k - 1)T + (1 - f)T$, gives

$$u_n = \tilde a(nT - d) = (1 - f)\,a_{n-k} + f\,a_{n-k-1}.$$

For $f = 0$ this is the pure shift $u_n = a_{n-k}$. The same formula, applied to every entry of
the observation, gives the observation delay. Before the first sample exists the signal is taken
to equal the first sample ($a_m = a_0$ for $m < 0$): the motors hold the first target.

**Assumptions.** The target is held constant over a control step once chosen (zero-order hold
towards the motors, as in the upstream environments); the delay is constant; the policy's own
memory of its last action and its gait clock are not delayed. That is what a real delayed loop
gives when the policy computer stores its own output: it knows what it sent, not what has
reached the motors. (Upstream training has no delay, so there "last action" and "action being
applied" are the same thing; under delay they differ and the policy sees the first.)

**What the fractional model is not.** A real loop that holds each target for one period and
delays it by $(k + f)T$ applies $a_{n-k-1}$ for the first $fT$ of the period and $a_{n-k}$ for the
rest. The formula above is the time average of that over the period, applied for the whole
period. The two agree at whole steps ($f = 0$), which are therefore the model-free results;
`examples/gap_checks.py` compares them at 2.5 steps on two robots.

**Tests.** `test_held_shifts_by_whole_steps_and_interpolates_fractions`,
`test_action_delay_of_k_steps_shifts_the_action_sequence_by_k` (exact equality),
`test_fractional_action_delay_is_a_first_order_hold`, `test_observation_delay_shifts_what_the_policy_sees`.

## 2. First-order actuator lag

**Model.** The position target that the PD loop tracks is a low-passed copy $y$ of the commanded
target $u$: $\tau\,\dot y = u - y$.

**Derivation.** With $u$ constant over one physics step, the equation is linear with solution
$y(t + h) = u + (y(t) - u)\,e^{-h/\tau}$. This is exact, so the update has no discretisation
error and is stable for any $h/\tau$ (an explicit Euler update would need $h < 2\tau$). For a unit
step in $u$ at $t = 0$ from rest, $y(t) = 1 - e^{-t/\tau}$.

**Assumptions.** One time constant for all joints; the filter starts settled on the first target.

**Test.** `test_actuator_lag_step_response_is_one_minus_exp` (to $10^{-12}$).

## 3. Actuator scales

The four robots are driven by MuJoCo position actuators with joint torque
$\tau_j = \mathrm{clip}\big(k_p (q^\ast - q) - k_v \dot q,\ \pm\tau_{\max}\big) - c\,\dot q$,
where $c$ is passive joint damping. Three of the four MJCFs set $k_v = 0$ and put the whole
velocity gain in $c$; Apollo uses $k_v$. The axes are therefore defined so that they mean the
same thing on every robot:

- `kp_scale` $s$: $k_p \to s\,k_p$.
- `kd_scale` $s$: $k_v \to s\,k_v$ and $c \to s\,c$ on actuated joints.
- `torque_limit` $s$: $\tau_{\max} \to s\,\tau_{\max}$.
- `motor_strength` $s$: all three at once, which multiplies the delivered torque by $s$.

**Tests.** `test_gain_and_joint_scales_touch_only_what_they_name_and_only_actuated_joints`,
`test_motor_strength_is_kp_kd_and_torque_limit_together`, `test_torque_limit_saturates_the_actuator_torque`.

## 4. Sensor noise and bias

Upstream training adds, to each observation entry at each step, independent uniform noise
$\epsilon \sim U(-1, 1)\cdot \ell \cdot \sigma_c$ with level $\ell = 1$ and a per-channel scale
$\sigma_c$ (`noise_config` in each robot's `joystick.py`: base linear velocity 0.1 m/s, gyro
0.2 rad/s, gravity vector 0.05, joint position 0.03 rad, joint velocity 1.5 rad/s; the Berkeley
Humanoid uses 0.03, 0.05, 0.08, 0.03 rad for hip, knee, ankle pitch and ankle roll positions). The
atlas uses the same distribution and reports $\ell$, so 1 is the training amplitude. A uniform
variable on $[-A, A]$ has standard deviation $A/\sqrt 3$. Bias is a constant offset
$\pm\,\ell\,\sigma_c$ per entry, the sign drawn once per episode from the seed. Noise uses its own
random stream, so it does not change the seed's start pose. A bias of level $\ell$ therefore
has RMS $\ell\sigma_c$, which is $\sqrt 3$ times the RMS of noise at the same level; the atlas
reports the noise and bias boundaries both ways. On the gravity channel a level robot reads
$(0, 0, -1)$; offsets of $\pm b$ on the two horizontal components turn that reading by
$\arctan(\sqrt 2\, b)$, which is 4.0 degrees at $b = 0.05$ (the offset on the vertical component
changes this by a factor $1/(1 \mp b)$). The term-by-term comparison with upstream: the same five
quantities (local base velocity, gyro, gravity in the IMU frame, joint positions, joint
velocities), the same order of operations (noise on the raw reading, then the default pose is
subtracted from joint positions, which commutes), uniform and not Gaussian, level 1.0, and no
noise on the command, last action or gait phase. Noise is added after the adapter
builds the observation; for the T1, whose play script zeroes two head joints, those two entries
receive noise too (upstream training did not zero them).

**Tests.** `test_noise_is_uniform_at_level_times_the_training_scale_and_seeded`,
`test_noise_does_not_disturb_the_start_pose_stream`, `test_bias_is_constant_with_the_right_size_and_a_seeded_sign`.

## 5. Friction

`friction` sets the sliding coefficient $\mu$ of foot-floor contact (the floor geom's own value,
which has priority on the T1 and Berkeley models, and the explicit foot-floor contact pairs on
the G1 and Apollo models). A block launched at speed $v_0$ on level ground decelerates at
$\mu g$ and stops after $v_0^2 / (2\mu g)$.

**Tests.** `test_friction_sets_the_sliding_coefficient` (within 3%; MuJoCo contacts are soft);
on the real robots, `test_friction_solref_and_slope_reach_the_foot_contacts` reads the
coefficient from the active contacts.

## 6. Slope

The floor plane is rotated about the world $y$ axis by $-\theta$, giving the unit normal
$n = (-\sin\theta, 0, \cos\theta)$. The plane through the origin is $n \cdot p = 0$, that is

$$z_{\text{ground}}(x, y) = x \tan\theta .$$

Gravity stays along world $-z$, so the policy's gravity observation and the tilt in the fall
rule stay physically correct. The fall rule's height is measured above $z_{\text{ground}}$ under
the base (otherwise walking 5 m down a 10 degree slope would count as a fall). A block on the
slope with friction $\mu < \tan\theta$ accelerates down it at $g(\sin\theta - \mu\cos\theta)$,
whose horizontal part is that times $\cos\theta$. The start pose is raised by
$0.12\,|\tan\theta|$ m so that feet up to 0.12 m from the origin do not start inside the ground;
the robot drops by at most that much in the first instants.

**Tests.** `test_slope_tilts_the_floor_and_the_ground_height_matches` (ray casts, to $10^{-9}$),
`test_box_on_a_slope_accelerates_at_g_times_sin_minus_mu_cos` (within 2%).

## 7. Roughness, contact softness, body and simulator parameters

- `roughness` $r$: the floor geom becomes a heightfield with 0.1 m grid spacing and heights
  uniform in $[-r/2, r/2]$, linearly interpolated by MuJoCo, one fixed pattern for all seeds.
  Grid points within 0.5 m of the origin are at 0. The heightfield is 20 m square; a robot that
  leaves it falls off the edge and counts as fallen. With roughness 0 the original plane is used,
  so the nominal episode is unchanged; a flat heightfield is a different collision routine from a
  plane, so there is a (small, unmeasured) discontinuity at $r \to 0$.
- `solref_scale` $s$: MuJoCo models contact as a critically damped spring with time constant
  `solref[0]` (0.02 s in all four models); the axis multiplies it. MuJoCo clamps it to at least
  two timesteps.
- `mass_scale` scales every link's mass and inertia (v0.1 definition). `com_offset` $\delta$ moves
  the torso link's centre of mass by $\delta$ along the torso $x$ axis; the whole-body centre of
  mass moves by $\delta\, m_{\text{torso}}/M$.
- `armature_scale` and `frictionloss_scale` scale rotor inertia and dry joint friction of the
  actuated joints.
- `timestep` $h$ must satisfy $T/h \in \mathbb{N}$; `integrator` is MuJoCo's enum.

**Tests.** `test_roughness_is_a_heightfield_of_that_height_flat_under_the_start`,
`test_solref_scale_softens_every_contact`, `test_mass_scale_and_com_offset`, `test_timestep_and_integrator`,
and on the real robots `test_every_axis_changes_the_episode_on_the_real_robot`.

## 8. Wilson interval and the 50% boundary

Survival counts use the Wilson score interval already in v0.1 (`stats.wilson`). The boundary on
an axis with nominal value $x_0$ is defined per direction: walking through the tested values
away from $x_0$, let $x_b$ be the first with survival rate $p_b < 0.5$ and $x_a$ the value before
it ($p_a \ge 0.5$). Linear interpolation gives

$$x_{50} = x_a + (x_b - x_a)\,\frac{p_a - 0.5}{p_a - p_b}.$$

Later recoveries are ignored (first crossing). The interval comes from resampling the seeds
with replacement 2000 times and recomputing $x_{50}$; seeds are the independent unit because
every value is run on the same seeds. A resample in which the rate never drops below 0.5 gives
"beyond the grid". Bisection then halves $[x_a, x_b]$ five times using all seeds, which is
deterministic given the seeds and narrows the bracket to $1/32$ of the grid gap. It assumes one
crossing inside the bracket.

**Tests.** `test_crossing_interpolates_the_first_drop_below_half_in_each_direction`,
`test_crossing_interval_resamples_seeds`, `test_bisection_brackets_a_known_threshold`.

## 9. Sobol indices

For $Y = f(X_1, \dots, X_k)$ with independent inputs, the variance decomposes (Sobol 1993) and

$$S_i = \frac{\mathrm{Var}\big(\mathrm E[Y \mid X_i]\big)}{\mathrm{Var}(Y)}, \qquad
S_{Ti} = \frac{\mathrm E\big[\mathrm{Var}(Y \mid X_{\sim i})\big]}{\mathrm{Var}(Y)} .$$

$S_i$ is the share of variance explained by $X_i$ alone; $S_{Ti}$ adds every interaction that
involves $X_i$, so $S_{Ti} \ge S_i$ and $S_{Ti} - S_i$ measures interaction.

**Estimators.** Draw two independent $N \times k$ samples $A$, $B$ (here Latin hypercubes) and
form $A_B^{(i)}$: $A$ with column $i$ from $B$. Then (Saltelli et al. 2010, Table 2; Jansen 1999)

$$\hat V_i = \frac1N \sum_j f(B)_j\big(f(A_B^{(i)})_j - f(A)_j\big), \qquad
\hat V_{Ti} = \frac1{2N} \sum_j \big(f(A)_j - f(A_B^{(i)})_j\big)^2 ,$$

divided by the sample variance of $f(A) \cup f(B)$. Why the first works: $f(B)_j$ and
$f(A_B^{(i)})_j$ share only $X_i$, so $\mathrm E[f(B) f(A_B^{(i)})] = \mathrm E\big[\mathrm E[Y \mid X_i]^2\big]$,
while $f(B)_j$ and $f(A)_j$ are independent, so $\mathrm E[f(B) f(A)] = \mathrm E[Y]^2$; the
difference is $\mathrm{Var}(\mathrm E[Y \mid X_i])$. Why the second works: $f(A)_j$ and
$f(A_B^{(i)})_j$ differ only in $X_i$, and for two independent draws of $X_i$ at fixed $X_{\sim i}$
half the mean squared difference is $\mathrm{Var}(Y \mid X_{\sim i})$. Cost: $N(k + 2)$ runs.
Intervals: bootstrap over the $N$ rows.

**Seed handling.** The episode also depends on a seed. Row $j$ uses seed $j \bmod 10$ for
$f(A)_j$, $f(B)_j$ and every $f(A_B^{(i)})_j$. The differences in both estimators are then taken
at a common seed, so seed-to-seed variation does not inflate $S_{Ti}$; it still contributes to
$\mathrm{Var}(Y)$, so the indices need not sum to one.

**Known answer.** The Ishigami function $f = \sin x_1 + a \sin^2 x_2 + b\,x_3^4 \sin x_1$ with
$x_i \sim U(-\pi, \pi)$. Using $\mathrm E[\sin^2] = \tfrac12$, $\mathrm{Var}(\sin^2) = \tfrac38 - \tfrac14 = \tfrac18$,
$\mathrm E[x^4] = \pi^4/5$ and $\mathrm E[x^8] = \pi^8/9$:

- $\mathrm E[f \mid x_1] = \sin x_1\,(1 + b\pi^4/5) + a/2$, so $V_1 = \tfrac12 (1 + b\pi^4/5)^2$.
- $\mathrm E[f \mid x_2] = a \sin^2 x_2$, so $V_2 = a^2/8$.
- $\mathrm E[f \mid x_3] = a/2$, so $V_3 = 0$.
- The only interaction is $b \sin x_1 (x_3^4 - \pi^4/5)$, with variance
  $V_{13} = \tfrac12 b^2 (\pi^8/9 - \pi^8/25) = b^2 \pi^8 (\tfrac1{18} - \tfrac1{50})$.

With $a = 7$, $b = 0.1$: $S = (0.3139, 0.4424, 0)$ and $S_T = (0.5576, 0.4424, 0.2437)$.

**Tests.** `test_sobol_indices_match_the_ishigami_closed_form` (closed form coded from the lines
above; estimates at $N = 8192$ within 0.04 for $S$ and 0.02 for $S_T$),
`test_sobol_indices_of_an_additive_function_have_no_interaction`,
`test_saltelli_design_is_a_latin_hypercube_with_radial_columns`.

**Limits.** Indices describe the chosen input box and distribution (uniform, independent) only.
At $N = 256$ the intervals are wide; small indices cannot be told from zero, and the first-order
estimator can come out slightly negative. A simulation of 2,000 independent designs at $N = 256$
on Ishigami (`examples/sobol_coverage.py`; 300 bootstrap resamples each) gave coverage of the 95% intervals of 97%, 99.7% and
92% for $S_1, S_2, S_3$ and 97% for each $S_T$, with standard deviations of 0.05 to 0.07 for the
first-order estimates: the intervals are honest, and an index below about 0.15 is not resolved.

## 10. Two post hoc additions to the global analysis

Both were added after the first results (see PREDICTIONS.md, Outcome) and are labelled post hoc
wherever they appear.

**Binned first-order index.** $A$ and $B$ together are $2N$ independent uniform points of the
box, so $S_i = \mathrm{Var}(\mathrm E[Y \mid X_i]) / \mathrm{Var}(Y)$ can be estimated directly:
sort the points by $x_i$ into $m = 8$ equal-count bins and take the variance of the bin means. Bin
means of pure noise also vary, by $\sigma^2_{\text{within}}\,(m-1)/n$ in total (one-way ANOVA), so
that is subtracted. Binning smooths $\mathrm E[Y \mid X_i]$ within a bin, which biases the index
low: by $1/m^2$ for a linear effect, and by about 19% for the Ishigami $x_2$ term, which
oscillates twice across the range. The interval resamples the $N$ base rows ($A_j$ and $B_j$ share
a seed). Measured on Ishigami padded with inputs that do nothing (`examples/sobol_coverage.py`):
such an input gets a mean index below 0.002 and an interval above zero about 10% of the time (nominally 2.5%), so the intervals are
somewhat narrow.

The first version pooled all $N(k+2)$ points. Each $A_B^{(i)}$ repeats $A$'s value of every axis
but one, so for axis $j$ the pooled sample has only $2N$ distinct values of $x_j$, each with up to
$k$ strongly dependent outputs. The ANOVA correction assumes independent points; with dependent
ones it under-corrects, and an input with no effect got a mean index of 0.017 with an interval
that excluded zero in every trial. A review found this; the test below guards it.

**Chaos floor.** The simulator is deterministic, but a walking robot that is about to fall is a
chaotic system: any small change moves the time of the fall. The Jansen estimator then credits
*every* axis with a share of variance, because $f(A)_j - f(A_B^{(i)})_j \neq 0$ whatever axis $i$
does. To measure that share, the $A$ rows are rerun with one input multiplied by $1 + 10^{-9}$
(a change with no physical meaning) and the same estimator is applied. A total-order index at or
below this floor carries no information about its axis.

**Tests.** `test_binned_first_order_index_matches_the_ishigami_closed_form`,
`test_main_effects_recover_an_additive_function`,
`test_main_effects_do_not_credit_an_axis_that_has_no_effect`.

## References

- I. M. Sobol, "Sensitivity estimates for nonlinear mathematical models", Math. Model. Comput. Exp. 1, 1993.
- M. J. W. Jansen, "Analysis of variance designs for model output", Comput. Phys. Commun. 117, 1999.
- A. Saltelli et al., "Variance based sensitivity analysis of model output. Design and estimator for the total sensitivity index", Comput. Phys. Commun. 181, 2010.
- T. Ishigami and T. Homma, "An importance quantification technique in uncertainty analysis for computer models", ISUMA 1990.
- E. B. Wilson, "Probable inference, the law of succession, and statistical inference", J. Am. Stat. Assoc. 22, 1927.
