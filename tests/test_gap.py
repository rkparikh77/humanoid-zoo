"""Reality-gap perturbations: each one against a known answer, on tiny built-in models.
The checks on the four real robots are marked slow (pytest -m slow)."""
import json
from pathlib import Path

import mujoco
import numpy as np
import pytest

from humanoid_zoo import Controller, Rig, Spec, atlas
from humanoid_zoo.adapters import REGISTRY, controller_class
from humanoid_zoo.adapters.builtin import Puck
from humanoid_zoo.cli import main
from humanoid_zoo.gap import AXES, CHANNELS, GapRig, held, trained_ranges
from humanoid_zoo.sensitivity import bin_ids, binned_first_order, crossing, crossing_interval, saltelli_design, sobol_indices

G = 9.81
REAL = sorted(n for n in REGISTRY if n.startswith("playground-"))
ROOT = Path(__file__).resolve().parent.parent
SCALES = {c: 0.2 for c in CHANNELS}


class Probe(Puck):
    """A coasting puck whose controller only records: observation = control-step index (or zeros),
    action = `script(step)`."""

    def __init__(self, script=lambda n: np.zeros(3), size: int = 1, count: bool = True):
        super().__init__(gain=0.0)
        self.script, self.size, self.count = script, size, count

    def reset(self):
        self.n, self.seen = 0, []

    def observe(self, model, data):
        return {"gyro": np.full(self.size, float(self.n) if self.count else 0.0)}

    def act(self, obs, command):
        self.seen.append(obs["gyro"].copy())
        self.n += 1
        return np.asarray(self.script(self.n - 1), float)


def run_probe(gap, steps=10, seed=0, **kw):
    probe = Probe(**kw)
    rig = GapRig(probe, gap, noise_scales=SCALES)
    ctrl = []
    rig.run(steps * 0.02, (0, 0, 0), seed, on_step=lambda m, d, f: ctrl.append(d.ctrl.copy()))
    return probe, rig, np.array(ctrl)


# ---- zero perturbation ----

def test_empty_gap_reproduces_the_plain_rig_bit_for_bit():
    ref = Rig(Puck()).run(3.0, (0.5, -0.2, 0.3), seed=4)
    rig = GapRig(Puck())
    for gap in ({}, {"action_delay": 0, "noise": 0, "mass_scale": 1}):
        ep = rig.set_gap(gap).run(3.0, (0.5, -0.2, 0.3), seed=4)
        assert rig.controller is rig.inner and rig.model is rig._nominal
        assert all(np.array_equal(getattr(ep, k), getattr(ref, k)) for k in ("t", "pos", "vel", "yaw_rate", "tilt_deg", "energy"))
    rig.set_gap({"action_delay": 40, "mass_scale": 2.0}).run(1.0, (0.5, 0, 0))
    assert np.array_equal(rig.set_gap({}).run(3.0, (0.5, -0.2, 0.3), seed=4).pos, ref.pos)  # and it comes back


def test_unknown_axis_is_rejected():
    with pytest.raises(KeyError, match="unknown axes"):
        GapRig(Puck(), {"wind": 1.0})


# ---- delay ----

def test_held_shifts_by_whole_steps_and_interpolates_fractions():
    h = [0.0, 1.0, 4.0, 9.0]
    assert held(h, 0) == 9.0 and held(h, 1) == 4.0 and held(h, 2.0) == 1.0
    assert held(h, 0.25) == pytest.approx(0.75 * 9 + 0.25 * 4)
    assert held(h, 1.5) == pytest.approx(0.5 * 4 + 0.5 * 1)
    assert held(h, 7) == 0.0  # before the first sample the signal equals the first sample


@pytest.mark.parametrize("k", [1, 2, 3])
def test_action_delay_of_k_steps_shifts_the_action_sequence_by_k(k):
    script = lambda n: np.array([n * n, -n, 1.0])
    probe, rig, ctrl = run_probe({"action_delay": 20.0 * k}, script=script)
    commanded = np.array([script(n) for n in range(10)])
    assert np.array_equal(np.array(rig.controller.commanded), commanded)  # the policy's own output is untouched
    assert np.array_equal(ctrl[k:], commanded[:-k])  # what reached the motors is the sequence k steps late
    assert np.array_equal(ctrl[:k], np.repeat(commanded[:1], k, axis=0))


def test_fractional_action_delay_is_a_first_order_hold():
    script = lambda n: np.array([float(n * n), 0.0, 0.0])
    _, _, ctrl = run_probe({"action_delay": 30.0}, script=script)  # 1.5 control steps
    n = np.arange(2, 10)
    assert np.allclose(ctrl[2:, 0], 0.5 * (n - 1) ** 2 + 0.5 * (n - 2) ** 2)


def test_observation_delay_shifts_what_the_policy_sees():
    probe, _, _ = run_probe({"obs_delay": 40.0})
    assert [float(s[0]) for s in probe.seen] == [0, 0, 0, 1, 2, 3, 4, 5, 6, 7]
    probe, _, _ = run_probe({"obs_delay": 30.0})
    assert [float(s[0]) for s in probe.seen][2:] == [0.5, 1.5, 2.5, 3.5, 4.5, 5.5, 6.5, 7.5]


# ---- actuator lag ----

def test_actuator_lag_step_response_is_one_minus_exp():
    tau = 0.05
    _, _, ctrl = run_probe({"actuator_lag": tau * 1000}, steps=20, script=lambda n: np.full(3, float(n > 0)))
    t = 0.02 * np.arange(20)  # time since the target stepped from 0 to 1, at the end of each control step
    assert np.allclose(ctrl[:, 0], 1 - np.exp(-t / tau), atol=1e-12)


# ---- sensor noise and bias ----

def test_noise_is_uniform_at_level_times_the_training_scale_and_seeded():
    probe, _, _ = run_probe({"noise_gyro": 2.0}, steps=50, size=400, count=False)
    x = np.concatenate(probe.seen)
    assert np.abs(x).max() <= 0.4 and np.abs(x).max() > 0.39  # 2 x 0.2
    assert abs(x.mean()) < 0.01 and x.std() == pytest.approx(0.4 / np.sqrt(3), rel=0.02)
    again, _, _ = run_probe({"noise_gyro": 2.0}, steps=50, size=400, count=False)
    other, _, _ = run_probe({"noise_gyro": 2.0}, steps=50, size=400, count=False, seed=1)
    assert np.array_equal(x, np.concatenate(again.seen)) and not np.array_equal(x, np.concatenate(other.seen))
    all_channels, _, _ = run_probe({"noise": 2.0}, steps=50, size=400, count=False)
    assert np.array_equal(x, np.concatenate(all_channels.seen))  # "noise" drives every channel the same way


def test_noise_does_not_disturb_the_start_pose_stream():
    a = Rig(Puck(gain=0.0)).run(0.1, (0, 0, 0), seed=5)
    b = GapRig(Puck(gain=0.0), {"noise": 3.0}, noise_scales=SCALES).run(0.1, (0, 0, 0), seed=5)
    assert np.array_equal(a.pos, b.pos)  # the puck's observation has no noisy channel, and the seed's start pose is the same


def test_bias_is_constant_with_the_right_size_and_a_seeded_sign():
    probe, _, _ = run_probe({"bias_gyro": 3.0}, steps=5, size=200, count=False)
    x = np.array(probe.seen)
    assert np.array_equal(x[0], x[-1]) and np.allclose(np.abs(x), 0.6)  # 3 x 0.2 on every entry, every step
    assert 60 < (x[0] > 0).sum() < 140  # signs are mixed


# ---- model edits ----

ARM_XML = """
<mujoco>
  <option timestep="0.002" gravity="0 0 -9.81"/>
  <worldbody>
    <geom name="floor" type="plane" size="0 0 0.01" friction="0.6" priority="1"/>
    <body name="base" pos="0 0 2">
      <joint name="hinge" type="hinge" axis="0 0 1" damping="2" armature="0.1" frictionloss="0.3" actuatorfrcrange="-5 5"/>
      <geom type="sphere" size="0.05" mass="1" contype="0" conaffinity="0"/>
      <body name="tip" pos="0.4 0 0">
        <joint name="free_hinge" type="hinge" axis="0 0 1" damping="2" armature="0.1" frictionloss="0.3"/>
        <geom type="sphere" size="0.05" mass="3" contype="0" conaffinity="0"/>
      </body>
    </body>
    <body name="box" pos="0 0 0.05">
      <freejoint/>
      <geom name="box" type="box" size="0.1 0.1 0.05" mass="1"/>
    </body>
  </worldbody>
  <actuator><position joint="hinge" kp="10" kv="1"/></actuator>
</mujoco>
"""


class Arm(Controller):
    """One position-actuated hinge (plus an unactuated one) above a floor with a loose box on it.
    Both hinges are vertical, so the arm never tilts and an episode always runs its full length."""

    spec = Spec("arm", "arm", "test", "MIT", 0.002, 0.02, 1.0, "base", "tip", "kp 10, kv 1")

    def __init__(self, target=0.0, box_vx=0.0):
        self.target, self.box_vx = target, box_vx

    def load_model(self):
        return mujoco.MjModel.from_xml_string(ARM_XML)

    def load_spec(self):
        return mujoco.MjSpec.from_string(ARM_XML)

    def init_state(self, model, data):
        mujoco.mj_resetData(model, data)
        data.qvel[2] = self.box_vx  # the box's free joint comes after the two hinges

    def act(self, obs, command):
        return np.array([self.target])


def fields(gap):
    m = GapRig(Arm(), gap).model
    return {"kp": m.actuator_gainprm[0, 0], "kp_bias": m.actuator_biasprm[0, 1], "kv": m.actuator_biasprm[0, 2],
            "damping": m.dof_damping[:2].tolist(), "limit": m.jnt_actfrcrange[0].tolist(),
            "armature": m.dof_armature[:2].tolist(), "frictionloss": m.dof_frictionloss[:2].tolist()}


def test_gain_and_joint_scales_touch_only_what_they_name_and_only_actuated_joints():
    base = fields({})
    assert fields({"kp_scale": 0.5}) == {**base, "kp": 5.0, "kp_bias": -5.0}
    assert fields({"kd_scale": 3}) == {**base, "kv": -3.0, "damping": [6.0, 2.0]}
    assert fields({"torque_limit": 0.4}) == {**base, "limit": [-2.0, 2.0]}
    assert fields({"armature_scale": 4}) == {**base, "armature": [0.4, 0.1]}
    assert fields({"frictionloss_scale": 2}) == {**base, "frictionloss": [0.6, 0.3]}


def test_motor_strength_is_kp_kd_and_torque_limit_together():
    assert fields({"motor_strength": 0.8}) == fields({"kp_scale": 0.8, "kd_scale": 0.8, "torque_limit": 0.8})


def test_torque_limit_saturates_the_actuator_torque():
    seen = []
    GapRig(Arm(target=10.0), {"torque_limit": 0.4}).run(0.02, (0, 0, 0), init_noise=0.0, on_step=lambda m, d, f: seen.append(d.qfrc_actuator[0]))
    assert seen[0] == pytest.approx(2.0)  # kp x error = 100 N m asked for, 0.4 x 5 N m delivered


def test_mass_scale_and_com_offset():
    rig = GapRig(Arm(), {"mass_scale": 1.5})
    assert rig.mass == pytest.approx(1.5 * rig.nominal_mass) and rig.nominal_mass == pytest.approx(4.0)
    com = lambda r: (lambda d: (mujoco.mj_forward(r.model, d), d.subtree_com[r.base].copy())[1])(mujoco.MjData(r.model))
    shift = com(GapRig(Arm(), {"com_offset": 10})) - com(GapRig(Arm()))
    assert np.allclose(shift, [0.1 * 3 / 4, 0, 0])  # the 3 kg tip of a 4 kg arm moved 10 cm


def slide_distance(gap, v0=1.0):
    rig = GapRig(Arm(box_vx=v0), gap)
    box = rig.model.body("box").id
    xs = []
    rig.run(3.0, (0, 0, 0), init_noise=0.0, on_step=lambda m, d, f: xs.append(d.xpos[box][0]))
    return xs[-1]


@pytest.mark.parametrize("mu", [0.3, 0.6, 1.0])
def test_friction_sets_the_sliding_coefficient(mu):
    assert slide_distance({"friction": mu}) == pytest.approx(1.0 / (2 * mu * G), rel=0.03)  # v0^2 / (2 mu g)


def ray_height(model, x, y):
    d = mujoco.MjData(model)
    mujoco.mj_forward(model, d)
    floor = np.zeros(1, np.int32)
    dist = mujoco.mj_ray(model, d, np.array([x, y, 50.0]), np.array([0, 0, -1.0]), None, 1, model.body("base").id, floor)
    assert model.geom(floor[0]).name == "floor"
    return 50.0 - dist


@pytest.mark.parametrize("deg", [-15.0, 5.0, 10.0])
def test_slope_tilts_the_floor_and_the_ground_height_matches(deg):
    rig = GapRig(Arm(), {"slope": deg})
    for x, y in ((3.0, 0.0), (-2.0, 1.5), (7.0, -4.0)):
        assert ray_height(rig.model, x, y) == pytest.approx(x * np.tan(np.deg2rad(deg)), abs=1e-9)
        assert rig.ground(np.array([x, y, 0.0])) == pytest.approx(x * np.tan(np.deg2rad(deg)))


def test_box_on_a_slope_accelerates_at_g_times_sin_minus_mu_cos():
    theta, mu = np.deg2rad(10.0), 0.05
    x = slide_distance({"slope": 10.0, "friction": mu}, v0=0.0)  # 3 s from rest; world x is the horizontal part
    assert x == pytest.approx(-0.5 * G * (np.sin(theta) - mu * np.cos(theta)) * 9.0 * np.cos(theta), rel=0.02)


def test_fall_height_is_measured_above_the_sloped_ground():
    """The arm base is welded 2 m up at x = 0, so only the reference changes: no fall either way."""
    assert not GapRig(Arm(), {"slope": 15.0}).run(0.5, (0, 0, 0), init_noise=0.0).fell


def test_roughness_is_a_heightfield_of_that_height_flat_under_the_start():
    rig = GapRig(Arm(), {"roughness": 6.0})
    assert rig.model.opt.timestep == 0.002 and rig.model.nhfield == 1
    assert [ray_height(rig.model, x, y) for x, y in ((0.2, 0.2), (0.25, -0.15), (-0.25, 0.1))] == pytest.approx([0, 0, 0], abs=1e-9)  # beside the box
    pts = np.random.default_rng(0).uniform(-4, 4, (400, 2)) + [3, 0]
    z = np.array([ray_height(rig.model, x, y) for x, y in pts if np.hypot(x, y) > 0.7])
    assert z.min() >= -0.03 - 1e-9 and z.max() <= 0.03 + 1e-9 and z.max() - z.min() > 0.05  # 6 cm peak to peak, centred on 0
    both = GapRig(Arm(), {"roughness": 6.0, "slope": 10.0})
    assert abs(ray_height(both.model, 3.0, 1.0) - 3.0 * np.tan(np.deg2rad(10))) < 0.035  # the two compose


def test_solref_scale_softens_every_contact():
    m = GapRig(Arm(), {"solref_scale": 3}).model
    assert np.allclose(m.geom_solref[:, 0], 0.06) and np.allclose(m.geom_solref[:, 1], 1.0)


def test_timestep_and_integrator():
    rig = GapRig(Arm(), {"timestep": 4, "integrator": 3})
    assert rig.model.opt.timestep == 0.004 and rig.substeps == 5 and rig.model.opt.integrator == 3
    ep = rig.run(0.2, (0, 0, 0), init_noise=0.0)
    assert ep.t[-1] == pytest.approx(0.2) and len(ep.t) == 10
    with pytest.raises(ValueError, match="does not divide"):
        GapRig(Arm(), {"timestep": 3})


def test_every_axis_is_documented_and_grids_contain_the_nominal_value():
    for name, a in AXES.items():
        assert a.model and a.unit
        if a.nominal is not None:
            assert a.nominal in a.values, name
        if a.box:
            assert a.box[0] <= a.nominal <= a.box[1], name
    assert trained_ranges("playground-t1")["kp_scale"] == (0.9, 1.1) and "friction" not in trained_ranges("playground-apollo")
    assert trained_ranges("playground-apollo")["noise"] == (0.0, 1.0)


# ---- statistics ----

def ishigami(u, a=7.0, b=0.1):
    x = 2 * np.pi * u - np.pi
    return np.sin(x[..., 0]) + a * np.sin(x[..., 1]) ** 2 + b * x[..., 2] ** 4 * np.sin(x[..., 0])


def ishigami_exact(a=7.0, b=0.1):
    """Closed form, derived in docs/DERIVATIONS.md."""
    pi = np.pi
    v1, v2, v13 = 0.5 * (1 + b * pi**4 / 5) ** 2, a * a / 8, b * b * pi**8 * (1 / 18 - 1 / 50)
    v = v1 + v2 + v13
    return np.array([v1, v2, 0]) / v, np.array([v1 + v13, v2, v13]) / v


def test_sobol_indices_match_the_ishigami_closed_form():
    s1, st = ishigami_exact()
    assert np.allclose(s1, [0.3139, 0.4424, 0], atol=1e-4) and np.allclose(st, [0.5576, 0.4424, 0.2437], atol=1e-4)
    a, b, ab = saltelli_design(8192, 3)
    r = sobol_indices(ishigami(a), ishigami(b), ishigami(ab), n_boot=300)
    assert np.allclose(r["S1"], s1, atol=0.04) and np.allclose(r["ST"], st, atol=0.02)
    for key, truth in (("S1_ci", s1), ("ST_ci", st)):
        lo, hi = np.array(r[key]).T
        assert np.all(lo - 0.02 <= truth) and np.all(truth <= hi + 0.02) and np.all(hi - lo < 0.12)


def test_sobol_indices_of_an_additive_function_have_no_interaction():
    a, b, ab = saltelli_design(4096, 3)
    f = lambda u: u[..., 0] + 2 * u[..., 1]  # variances 1 : 4 : 0
    r = sobol_indices(f(a), f(b), f(ab), n_boot=50)
    assert np.allclose(r["S1"], [0.2, 0.8, 0.0], atol=0.03) and np.allclose(r["ST"], [0.2, 0.8, 0.0], atol=0.02)


def test_binned_first_order_index_matches_the_ishigami_closed_form():
    u = np.random.default_rng(0).uniform(size=(40000, 3))
    est = [binned_first_order(bin_ids(u[:, i], 32), ishigami(u), 32) for i in range(3)]
    assert np.allclose(est, ishigami_exact()[0], atol=0.02)
    assert sorted(np.bincount(bin_ids(u[:, 0], 8)).tolist()) == [5000] * 8  # equal-count bins
    noise = np.random.default_rng(1).normal(size=40000)
    assert abs(binned_first_order(bin_ids(u[:, 0]), noise)) < 0.002  # the correction removes what pure noise would show


def test_main_effects_recover_an_additive_function():
    a, b, ab = saltelli_design(256, 3)
    f = lambda u: u[..., 0] + 2 * u[..., 1]  # variances 1 : 4 : 0; 8 bins of a linear effect keep 1 - 1/64 of it
    s = {"axes": ["x", "y", "z"], "n": 256, "upright": {"fA": f(a).tolist(), "fB": f(b).tolist(), "fAB": f(ab).tolist()}}
    m, ci = atlas.main_effects(s, n_boot=200)
    assert np.allclose(m, np.array([0.2, 0.8, 0.0]) * (1 - 1 / 64), atol=0.03)
    assert np.all(ci[:, 0] <= m + 1e-9) and np.all(ci[:, 1] - ci[:, 0] < 0.15)


def test_main_effects_do_not_credit_an_axis_that_has_no_effect():
    """Ishigami on 3 of 6 inputs; the other 3 do nothing. Pooling the AB rows with A and B (dependent points)
    gave such an axis a mean index of 0.017 and an interval above zero every time."""
    a, b, ab = saltelli_design(256, 6)
    null, lower_above_zero, covers_x1, trials = [], 0, 0, 60
    for t in range(trials):
        shift = np.random.default_rng(t).uniform(size=6)  # a shifted copy of the design is still uniform
        f = lambda u: ishigami((u + shift) % 1)
        s = {"axes": list("abcdef"), "n": 256, "upright": {"fA": f(a).tolist(), "fB": f(b).tolist(), "fAB": f(ab).tolist()}}
        m, ci = atlas.main_effects(s, n_boot=100)
        null += m[3:].tolist()
        lower_above_zero += int((ci[3:, 0] > 0).sum())
        covers_x1 += int(ci[0, 0] <= ishigami_exact()[0][0] <= ci[0, 1])
    assert abs(np.mean(null)) < 0.005 and lower_above_zero / (3 * trials) < 0.2  # measured: 0.001 and 0.10
    assert covers_x1 / trials >= 0.8  # measured 0.85: the interval is somewhat narrow, as docs/DERIVATIONS.md says


def test_trained_box_points_are_distinct_episodes():
    """A robot with no randomised axis (Apollo) must not have its ten seeds counted twenty times over."""
    for name in REAL:
        box, gaps = atlas.trained_gaps(trained_ranges(name), 10)
        episodes = {(json.dumps(g, sort_keys=True), i % 10) for i, g in enumerate(gaps)}
        assert len(episodes) == len(gaps) == (200 if box else 10), name
        assert all(g["noise"] == 1.0 and all(lo <= g[k] <= hi for k, (lo, hi) in box.items()) for g in gaps)
    assert atlas.trained_gaps(trained_ranges("playground-apollo"), 10)[0] == {}


def test_saltelli_design_is_a_latin_hypercube_with_radial_columns():
    a, b, ab = saltelli_design(16, 4)
    assert a.shape == b.shape == (16, 4) and ab.shape == (4, 16, 4)
    assert all(sorted((col * 16).astype(int)) == list(range(16)) for col in a.T)  # one point per stratum
    assert np.array_equal(ab[2][:, 2], b[:, 2]) and np.array_equal(ab[2][:, [0, 1, 3]], a[:, [0, 1, 3]])


def test_crossing_interpolates_the_first_drop_below_half_in_each_direction():
    assert crossing([0, 10, 20, 30], [1, 1, 0.6, 0.2], 0, 1) == pytest.approx(22.5)
    assert crossing([0, 10, 20, 30], [1, 0.4, 1, 1], 0, 1) == pytest.approx(10 * 0.5 / 0.6)  # first crossing only
    assert crossing([0, 10, 20], [1, 1, 0.5], 0, 1) == float("inf")  # 50% still counts as surviving
    assert crossing([0.2, 0.4, 0.6, 1.0], [0, 0, 1, 1], 0.6, -1) == pytest.approx(0.5)
    assert crossing([0.2, 0.4, 0.6, 1.0], [0, 0, 1, 1], 0.6, 1) == float("inf")


def test_crossing_interval_resamples_seeds():
    same = [[1] * 10, [1] * 10, [0] * 10]  # every seed agrees: no spread
    assert crossing_interval([0, 1, 2], same, 0, 1) == (1.5, 1.5)
    split = [[1] * 10, [1] * 5 + [0] * 5, [0] * 10]  # the middle value is a coin flip
    lo, hi = crossing_interval([0, 1, 2], split, 0, 1)
    assert 0.5 <= lo < hi <= 1.5 and hi - lo > 0.2  # 0.5 if the middle value always fails, 1.5 if it never does


# ---- experiment driver ----

def test_evaluate_scores_the_walking_task_per_seed():
    r = atlas.evaluate("builtin-puck", {}, [0, 1])
    assert r["survived"] == [1, 1] and r["upright"] == [1.0, 1.0] and np.allclose(r["lin_rmse"], 0.0, atol=1e-6)
    slow = atlas.evaluate("builtin-puck", {"action_delay": 20.0}, [0])
    assert slow["survived"] == [1] and np.isfinite(slow["lin_rmse"][0])


def test_every_block_of_the_design_gives_row_j_the_same_seed():
    """256 is not a multiple of 10: numbering the stacked points straight through would give B and
    most AB blocks a different seed from A on the same row."""
    n, k, seeds = 256, 17, 10
    s = np.array(atlas.row_seeds(n * (k + 2), n, seeds)).reshape(k + 2, n)
    assert np.array_equal(s, np.tile(np.arange(n) % seeds, (k + 2, 1)))


def test_bisection_brackets_a_known_threshold(monkeypatch):
    monkeypatch.setattr(atlas, "evaluate", lambda name, gap, seeds: {"survived": [int(gap["action_delay"] < 37.0)] * 4})
    good, bad = atlas.bisect("x", "action_delay", 20.0, 60.0, range(4))
    assert good < 37.0 <= bad and bad - good == pytest.approx(40.0 / 2**atlas.BISECTIONS)


def test_report_gives_delay_in_control_steps_and_counts_the_trained_box_honestly():
    assert atlas.gravity_tilt_deg(0.05) == pytest.approx(np.degrees(np.arctan2(np.hypot(0.05, 0.05), 1.0))) == pytest.approx(4.04, abs=0.01)
    files = sorted((ROOT / "gap_results").glob("playground-*.json"))
    if len(files) < 4:
        pytest.skip("the committed result files are not in this install")
    md = atlas.markdown([json.loads(f.read_text()) for f in files])
    assert "| playground-g1 | 20 ms | action_delay | 10/10 / 8/10 / 0/10 / 0/10 | 43.8 to 44.4 | 2.19 to 2.22 |" in md
    assert "| playground-apollo | noise | none | 10/10 [0.72, 1.00] | 27.8% |" in md  # ten seeds, not 200 repeats of them
    assert "| playground-g1 | 2.23 | 1.29 | 1.08 | 0.48 | 0.84 |" in md  # noise and bias boundaries, by amplitude and by RMS
    assert "1.73x = 0.0867 per component, about 7 deg of apparent tilt" in md


def test_pair_values_run_from_nominal_past_the_nearest_boundary():
    bounds = [{"direction": -1, "limit": 0.3, "x50": 0.65}, {"direction": 1, "limit": 3.0, "x50": float("inf")}]
    v = atlas._pair_values("kp_scale", bounds, [])
    assert len(v) == atlas.PAIR_GRID and v[0] == 1 and v[-1] == pytest.approx(1 - 1.25 * 0.35)


def test_cli_lists_the_axes(capsys):
    main(["gap", "axes"])
    out = capsys.readouterr().out
    assert all(name in out for name in AXES)


# ---- the four real robots ----



@pytest.mark.slow
@pytest.mark.parametrize("name", REAL)
def test_zero_perturbation_reproduces_the_committed_v01_results_bit_for_bit(name):
    committed = json.loads((ROOT / "results" / f"{name}.json").read_text())["track"]["forward 0.5"]
    r = atlas.evaluate(name, {}, range(4))
    assert r["lin_rmse"] == committed["lin_rmse_seeds"][:4] and r["survived"] == [1] * 4


@pytest.mark.slow
@pytest.mark.parametrize("name", REAL)
def test_every_axis_changes_the_episode_on_the_real_robot(name):
    """Guards against an edit that MuJoCo silently ignores for one robot's model layout."""
    rig = GapRig(controller_class(name)())
    ref = rig.run(2.0, (0.5, 0, 0), seed=0).pos
    for axis, a in AXES.items():
        if a.nominal is None:
            continue
        value = max(a.values, key=lambda v: abs(v - a.nominal))  # the far end of the grid
        ep = rig.set_gap({axis: value}).run(2.0, (0.5, 0, 0), seed=0)
        assert ep.pos.shape != ref.shape or not np.array_equal(ep.pos, ref), axis
    assert np.array_equal(rig.set_gap({}).run(2.0, (0.5, 0, 0), seed=0).pos, ref)


@pytest.mark.slow
@pytest.mark.parametrize("name", REAL)
def test_friction_solref_and_slope_reach_the_foot_contacts(name):
    rig = GapRig(controller_class(name)(), {"friction": 0.25, "solref_scale": 2.0, "slope": 5.0})
    seen = set()

    def record(model, data, force):
        for c in data.contact[: data.ncon]:
            if "floor" in (model.geom(c.geom1).name, model.geom(c.geom2).name):
                seen.add((round(float(c.friction[0]), 6), round(float(c.solref[0]), 6), round(float(c.frame[2]), 6)))

    rig.run(1.0, (0.5, 0, 0), seed=0, on_step=record)
    assert seen == {(0.25, 0.04, round(float(np.cos(np.deg2rad(5.0))), 6))}  # mu, time constant, normal's z component


@pytest.mark.slow
@pytest.mark.parametrize("name", REAL)
def test_rough_model_keeps_the_feet_on_the_heightfield(name):
    rig = GapRig(controller_class(name)(), {"roughness": 1.0})
    ep = rig.run(3.0, (0.5, 0, 0), seed=0)
    assert rig.model.geom_type[rig.model.geom("floor").id] == mujoco.mjtGeom.mjGEOM_HFIELD
    assert not ep.fell and ep.pos[-1, 0] > 0.5 and abs(ep.pos[-1, 2] - ep.pos[0, 2]) < 0.1  # walked on it, did not sink through
