"""Harness logic on the tiny built-in models, each with a known answer."""
import json

import mujoco
import numpy as np
import pytest

from humanoid_zoo import Controller, Push, Rig, Spec, fallen
from humanoid_zoo import protocol, scorecard
from humanoid_zoo.adapters.builtin import Puck
from humanoid_zoo.cli import main
from humanoid_zoo.sim import MAX_TILT_DEG
from humanoid_zoo.stats import bootstrap_mean, wilson


class TurnedPuck(Puck):
    """Starts facing +y, to check that pushes and velocities use the heading frame."""

    def init_state(self, model, data):
        mujoco.mj_resetData(model, data)
        data.qpos[2] = np.pi / 2


POLE_XML = """
<mujoco>
  <option timestep="0.002"/>
  <worldbody>
    <body name="pole" pos="0 0 0">
      <joint name="hinge" type="hinge" axis="0 1 0"/>
      <geom type="capsule" fromto="0 0 0 0 0 1" size="0.02" mass="1"/>
    </body>
  </worldbody>
</mujoco>
"""


class Pole(Controller):
    """An unactuated inverted pendulum that starts 0.1 rad from upright, so it must fall."""

    spec = Spec("pole", "pole", "test", "MIT", 0.002, 0.02, 1.0, "pole", "pole", "none")

    def load_model(self):
        return mujoco.MjModel.from_xml_string(POLE_XML)

    def init_state(self, model, data):
        mujoco.mj_resetData(model, data)
        data.qpos[0] = 0.1

    def act(self, obs, command):
        return np.zeros(0)


def test_push_gives_exactly_delta_v_to_a_free_mass():
    ep = Rig(Puck(gain=0.0)).run(1.0, (0, 0, 0), pushes=[Push(0.2, 1.0, 90.0)], init_noise=0.0)
    assert ep.nominal_mass == pytest.approx(2.0)
    assert np.allclose(ep.vel[-1], [0.0, 1.0], atol=1e-9)  # 2 N s on 2 kg, to the left
    assert np.allclose(ep.vel[ep.t < 0.2], 0.0)  # nothing before the onset
    assert ep.pos[-1, 1] == pytest.approx(1.0 * (1.0 - 0.2 - 0.05), abs=2e-3)  # coasting distance


def test_push_direction_and_velocity_are_in_the_heading_frame():
    ep = Rig(TurnedPuck(gain=0.0)).run(1.0, (0, 0, 0), pushes=[Push(0.2, 1.0, 0.0)], init_noise=0.0)
    assert ep.pos[-1, 1] > 0.7 and abs(ep.pos[-1, 0]) < 1e-9  # "forward" is world +y for this puck
    assert np.allclose(ep.vel[-1], [1.0, 0.0], atol=1e-9)


def test_push_is_sized_from_the_nominal_mass():
    ep = Rig(Puck(gain=0.0), mass_scale=2.0).run(1.0, (0, 0, 0), pushes=[Push(0.2, 1.0, 0.0)], init_noise=0.0)
    assert ep.mass == pytest.approx(4.0)
    assert ep.vel[-1, 0] == pytest.approx(0.5)  # the same 2 N s on twice the mass


def test_known_velocity_is_measured():
    cmd = (0.5, -0.2, 0.0)
    ep = Rig(Puck()).run(6.0, cmd, init_noise=0.0)
    vel, yaw, dist, work = protocol.windowed(ep, 0.02)
    assert vel.shape == (4, 2)  # 6 s minus 2 s warm-up, in 1 s windows
    assert np.allclose(vel, cmd[:2], atol=1e-6) and np.allclose(yaw, 0.0, atol=1e-9)
    assert np.allclose(dist, np.hypot(0.5, 0.2), atol=1e-6)  # speed times 1 s


def test_turning_command_is_tracked_in_the_heading_frame():
    ep = Rig(Puck()).run(6.0, (0.5, 0.0, 0.3), init_noise=0.0)
    vel, yaw, _, _ = protocol.windowed(ep, 0.02)
    assert np.allclose(yaw, 0.3, atol=1e-3)
    assert np.allclose(vel, [0.5, 0.0], atol=0.02)  # small lag from the proportional gain


def test_energy_equals_kinetic_energy_gained():
    ep = Rig(Puck()).run(3.0, (0.5, 0.0, 0.0), init_noise=0.0)
    assert ep.energy[-1] == pytest.approx(0.5 * 2.0 * 0.5**2, rel=0.05)  # 0.25 J
    assert np.all(np.diff(ep.energy) >= 0)


def test_fall_rule():
    assert not fallen(0.0, 1.0, 1.0)
    assert not fallen(MAX_TILT_DEG, 0.6, 1.0)
    assert fallen(MAX_TILT_DEG + 0.1, 1.0, 1.0)  # tilted too far
    assert fallen(0.0, 0.59, 1.0)  # sunk too low
    assert fallen(float("nan"), 1.0, 1.0)  # diverged simulation


def test_falling_pole_is_detected_at_the_threshold_and_stops_the_episode():
    ep = Rig(Pole()).run(10.0, (0, 0, 0), init_noise=0.0)
    assert ep.fell and ep.fall_time < 5.0
    assert ep.tilt_deg[-1] > MAX_TILT_DEG >= ep.tilt_deg[-2]
    assert ep.fall_time == pytest.approx(ep.t[-1]) and len(ep.t) == round(ep.fall_time / 0.02)


class UnstablePuck(Puck):
    """A yaw gain far too high for the puck's inertia: the simulation blows up."""

    def act(self, obs, command):
        return 40.0 * (np.asarray(command) - obs["vel"])


def test_diverged_simulation_counts_as_a_fall():
    ep = Rig(UnstablePuck()).run(3.0, (0.5, 0.0, 0.3), init_noise=0.0)
    assert ep.fell and ep.fall_time < 1.0
    assert np.all(np.diff(ep.t) > 0) and np.isnan(ep.tilt_deg[-1])


def test_upright_puck_never_falls():
    ep = Rig(Puck()).run(5.0, (0.5, 0, 0), pushes=[Push(1.0, 3.0, 45.0)])
    assert not ep.fell and len(ep.t) == 250


def test_same_seed_is_bit_identical_and_seeds_differ():
    rig = Rig(Puck())
    a, b, c = (rig.run(2.0, protocol.command_schedule(s), seed=s, pushes=[Push(0.5, 0.3, 90.0)]) for s in (3, 3, 4))
    for field in ("pos", "vel", "yaw_rate", "energy"):
        assert np.array_equal(getattr(a, field), getattr(b, field))
    assert not np.array_equal(a.pos, c.pos)


def test_command_schedule_is_seeded_changes_every_segment_and_stays_in_range():
    f, g = protocol.command_schedule(0), protocol.command_schedule(0)
    times = np.arange(0, protocol.SURVIVAL_DURATION, 0.02)
    cmds = np.array([f(t) for t in times])
    assert np.array_equal(cmds, np.array([g(t) for t in times]))
    assert np.array_equal(f(0.0), f(2.98)) and not np.array_equal(f(2.98), f(3.0))
    lo, hi = np.array(protocol.SURVIVAL_RANGE).T
    assert np.all(cmds >= lo) and np.all(cmds <= hi)
    assert not np.array_equal(f(0.0), protocol.command_schedule(1)(0.0))


def test_wilson_and_bootstrap_known_values():
    assert wilson(5, 10) == pytest.approx((0.2366, 0.7634), abs=1e-4)
    assert wilson(0, 20) == pytest.approx((0.0, 0.1611), abs=1e-4)
    assert wilson(20, 20)[1] == 1.0
    assert bootstrap_mean([2.0, 2.0, 2.0]) == (2.0, 2.0, 2.0)
    mean, lo, hi = bootstrap_mean([0.0, 1.0] * 50)
    assert mean == 0.5 and lo < 0.5 < hi and hi - lo < 0.25
    assert bootstrap_mean([1.0, float("nan")])[0] == 1.0


def test_largest_survived_needs_every_smaller_push_to_pass():
    levels = [{"delta_v": d, "rate": r} for d, r in [(0.2, 1.0), (0.4, 0.5), (0.6, 0.4), (0.8, 0.9)]]
    assert protocol.largest_survived(levels) == 0.4
    assert protocol.largest_survived([{"delta_v": 0.2, "rate": 0.0}]) == 0.0


def test_full_protocol_and_scorecard_on_the_puck(tmp_path):
    result = protocol.run_tests(Puck(), seeds=2)
    for c in result["track"].values():
        assert c["falls"] == 0 and c["lin_rmse"][0] < 0.02 and c["yaw_rmse"][0] < 0.01
    # after the warm-up the frictionless puck is already at speed, so it needs no more work
    assert result["track"]["forward 1.0"]["cost_of_transport"][0] == pytest.approx(0.0, abs=1e-6)
    for mode in ("standing", "walking"):
        assert result["push"][mode]["max_delta_v"] == max(protocol.PUSH_DELTA_VS)
        assert all(lv["trials"] == 2 * len(protocol.PUSH_DIRECTIONS) for lv in result["push"][mode]["levels"])
    assert result["survive"]["survived"] == 2 and result["survive"]["time"][0] == protocol.SURVIVAL_DURATION
    assert [row["scale"] for row in result["mismatch"]["mass"]] == list(protocol.MISMATCH_SCALES)
    (tmp_path / "builtin-puck.json").write_text(json.dumps(result))
    md = scorecard.write(tmp_path, tmp_path / "out")
    assert md.count("\n") == 3 and "builtin-puck" in md and "1.60 m/s (3 N s)" in md
    assert (tmp_path / "out" / "push_survival.png").stat().st_size > 10_000
    assert json.loads((tmp_path / "out" / "scorecard.json").read_text())[0]["controller"] == "builtin-puck"


def test_cli_list_and_run(tmp_path, capsys):
    main(["list"])
    assert "playground-g1" in capsys.readouterr().out
    main(["run", "builtin-puck", "--tests", "survive", "--seeds", "1", "--out", str(tmp_path)])
    assert json.loads((tmp_path / "builtin-puck.json").read_text())["survive"]["trials"] == 1


def test_every_protocol_command_is_inside_every_trained_range():
    """Scoring a policy on a command it was never trained on would be unfair to it."""
    from humanoid_zoo.adapters import REGISTRY, controller_class

    commands = [*protocol.TRACK_COMMANDS.values(), *protocol.PUSH_MODES.values()]
    commands += [tuple(r[i] for r in protocol.SURVIVAL_RANGE) for i in (0, 1)]  # corners of the survival box
    released = [controller_class(n).spec for n in REGISTRY if not n.startswith("builtin-")]
    assert len(released) >= 4
    for spec in released:
        assert len(spec.trained_commands) == 3 and len(spec.trained_kick) == 2  # every released policy states its ranges
        for cmd in commands:
            assert all(lo <= c <= hi for c, (lo, hi) in zip(cmd, spec.trained_commands)), (spec.name, cmd)


def test_push_threshold_interval_resamples_whole_seeds():
    # outcomes[level][direction][seed]; trials that share a seed share a start pose and push time
    always, never = [[1] * 10] * 4, [[0] * 10] * 4
    half = [[1] * 5 + [0] * 5] * 4  # seeds 0-4 always survive this size, seeds 5-9 never do
    assert protocol.threshold_interval((0.2, 0.4), [always, never]) == (0.2, 0.2)
    lo, hi = protocol.threshold_interval((0.2, 0.4, 0.6), [always, half, never])
    assert (lo, hi) == (0.2, 0.4)  # which seeds are drawn decides whether 0.4 reaches one half
    assert protocol.threshold_interval((0.2,), [never]) == (0.0, 0.0)


def test_push_test_has_a_no_push_control_and_keeps_every_outcome():
    result = protocol.push(Rig(Puck()), seeds=2)
    for mode in protocol.PUSH_MODES:
        r = result[mode]
        assert r["control"]["survived"] == r["control"]["trials"] == 2  # the same episodes with no push
        assert np.shape(r["levels"][0]["outcomes"]) == (len(protocol.PUSH_DIRECTIONS), 2)
        assert r["max_delta_v_ci"] == [max(protocol.PUSH_DELTA_VS)] * 2 and r["step"] == pytest.approx(0.2)


def test_scorecard_gives_intervals_that_mean_something():
    result = protocol.run_tests(Puck(), tests=("track", "push", "survive"), seeds=3)
    assert len(result["track"]["forward 0.5"]["lin_rmse_seeds"]) == 3
    assert result["com_height_m"] == pytest.approx(0.5) and result["push_arm_m"] == pytest.approx(0.0)
    cells = scorecard.markdown([result]).splitlines()[2].split(" | ")
    assert "3/3 [0.44, 1.00]" in cells[6]  # survival: Wilson interval on the rate, not a zero-width time interval
    assert "[1.60, 1.60]" in cells[4]  # push threshold with its seed-bootstrap interval
    assert cells[2].count("[") == 1  # tracking error over commands, with an interval over seeds
    detail = scorecard.detail_markdown([result])
    assert "| 0.00 (no push) | 3/3" in detail and "Trained command range" in detail


def test_interval_coverage_by_simulation():
    """How often the "95%" intervals contain the truth. The README quotes these numbers."""
    rng = np.random.default_rng(0)
    cover = {}
    for n in (10, 40):
        table = [wilson(k, n) for k in range(n + 1)]
        for p in (0.05, 0.25, 0.5, 0.75, 0.95):
            hits = [table[k][0] <= p <= table[k][1] for k in rng.binomial(n, p, 5000)]
            cover[n, p] = float(np.mean(hits))
    assert 0.90 < min(cover.values()) and max(cover.values()) < 0.99  # near nominal for independent trials
    # 40 trials = 10 seeds x 4 directions; if a seed shifts the survival chance of its 4 trials, coverage drops
    hits = []
    for _ in range(3000):
        k = int(rng.binomial(4, np.clip(0.6 + rng.normal(0, 0.3, 10), 0, 1)).sum())
        hits.append(wilson(k, 40)[0] <= 0.6 <= wilson(k, 40)[1])
    assert 0.80 < np.mean(hits) < 0.92
    boot = [(lambda m: m[1] <= 0.0 <= m[2])(bootstrap_mean(rng.normal(0, 1, 10), n_boot=500, seed=i)) for i in range(2000)]
    assert 0.86 < np.mean(boot) < 0.93  # the percentile bootstrap is too narrow with 10 values
