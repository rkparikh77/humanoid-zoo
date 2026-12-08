"""Slow: downloads each released policy and model, then checks it really walks.
Run with: pytest -m slow"""
import numpy as np
import pytest

from humanoid_zoo import Rig
from humanoid_zoo.adapters import REGISTRY, controller_class

REAL = sorted(n for n in REGISTRY if n.startswith("playground-"))


@pytest.mark.slow
@pytest.mark.parametrize("name", REAL)
def test_controller_walks_for_ten_seconds(name):
    rig = Rig(controller_class(name)())
    ep = rig.run(10.0, (0.5, 0.0, 0.0), seed=0)
    assert not ep.fell
    assert np.linalg.norm(ep.pos[-1, :2] - ep.pos[0, :2]) > 3.0  # commanded 5 m; it must really move
    again = rig.run(10.0, (0.5, 0.0, 0.0), seed=0)
    assert np.array_equal(ep.pos, again.pos)  # deterministic under a seed


@pytest.mark.slow
@pytest.mark.parametrize("name", REAL)
def test_controller_stands_for_ten_seconds(name):
    assert not Rig(controller_class(name)()).run(10.0, (0.0, 0.0, 0.0), seed=0).fell


@pytest.mark.slow
@pytest.mark.parametrize("name", REAL)
def test_no_fall_before_the_push_window_ends(name):
    """So that a fall in the push test is caused by the push, for the seeds the scorecard uses."""
    from humanoid_zoo import protocol

    rig = Rig(controller_class(name)())
    for cmd in protocol.PUSH_MODES.values():
        assert not any(rig.run(protocol.PUSH_ONSET[1], cmd, seed).fell for seed in range(10))


# zoo name -> (upstream play script, folder under _src/locomotion, constants module)
UPSTREAM = {
    "playground-g1": ("play_g1_joystick.py", "g1", "g1_constants"),
    "playground-t1": ("play_t1_joystick.py", "t1", "t1_constants"),
    "playground-berkeley": ("play_bh_joystick.py", "berkeley_humanoid", "berkeley_humanoid_constants"),
    "playground-apollo": ("play_apollo_joystick.py", "apollo", "constants"),
}


@pytest.mark.slow
@pytest.mark.parametrize("name", REAL)
def test_adapter_matches_the_upstream_play_script(name, monkeypatch):
    """Run the authors' own sim2sim script headless (only the gamepad and the package paths are
    stubbed) and check, on every state it visits, that the adapter builds the same observation
    and the same joint targets from the same compiled model. Exact equality, no tolerance."""
    import sys
    import types

    import mujoco

    from humanoid_zoo import assets

    script, folder, consts_name = UPSTREAM[name]
    ctrl = controller_class(name)()
    zoo_model = ctrl.load_model()  # also downloads the files the upstream script needs
    xmls = assets.fetch(assets.PLAYGROUND, f"{assets.PG_SRC}/_src/locomotion/{folder}/xmls")
    command = np.array([0.5, 0.1, 0.2])

    class Gamepad:  # the real one reads a USB joystick on a thread
        def __init__(self, **kwargs):
            pass

        def get_command(self):
            return command.copy()

    def module(**attrs):
        m = types.ModuleType("stub")
        m.__dict__.update(attrs)
        return m

    flat = xmls / "scene_mjx_feetonly_flat_terrain.xml"
    package = f"mujoco_playground._src.locomotion.{folder}"
    stubs = {
        "etils": module(epath=module(Path=type(xmls))), "etils.epath": module(Path=type(xmls)),
        # T1's script loads the rough-terrain scene; this project tests on flat ground, so it gets the flat one
        f"{package}.{consts_name}": module(FEET_ONLY_FLAT_TERRAIN_XML=flat, FEET_ONLY_ROUGH_TERRAIN_XML=flat),
        f"{package}.base": module(get_assets=lambda: assets.playground_assets(ctrl.robot_dir, ctrl.menagerie_dir, ctrl.menagerie_extra)),
        "mujoco_playground.experimental.sim2sim.gamepad_reader": module(Gamepad=Gamepad),
    }
    stubs[package] = module(**{consts_name: stubs[f"{package}.{consts_name}"]})
    for parent in ("mujoco_playground", "mujoco_playground._src", "mujoco_playground._src.locomotion",
                   "mujoco_playground.experimental", "mujoco_playground.experimental.sim2sim"):
        stubs[parent] = module()
    for k, v in stubs.items():
        monkeypatch.setitem(sys.modules, k, v)
    path = assets.fetch(assets.PLAYGROUND, f"{assets.PG_SRC}/experimental/sim2sim/{script}")
    upstream = {"__file__": str(path), "__name__": "upstream_play"}
    exec(compile(path.read_text(), str(path), "exec"), upstream)

    try:
        model, data = upstream["load_callback"]()  # installs the upstream policy as MuJoCo's control callback
        policy = mujoco.get_mjcb_control().__self__

        for field in dir(model):  # the same compiled model, apart from file-path bookkeeping
            a = getattr(model, field) if not field.startswith("_") else None
            if isinstance(a, np.ndarray) and field != "mesh_pathadr":
                assert np.array_equal(a, getattr(zoo_model, field), equal_nan=True), field
        for field in ("timestep", "integrator", "solver", "iterations", "ls_iterations", "cone", "impratio", "disableflags"):
            assert getattr(model.opt, field) == getattr(zoo_model.opt, field), field

        zoo_start = mujoco.MjData(zoo_model)
        ctrl.init_state(zoo_model, zoo_start)
        if name == "playground-berkeley":  # upstream asks for keyframe 1 of 1, so MuJoCo falls back to qpos0
            assert np.array_equal(data.qpos, model.qpos0) and not np.array_equal(zoo_start.qpos, data.qpos)
        else:
            assert np.array_equal(zoo_start.qpos, data.qpos)

        ctrl.reset()
        seen = {"calls": 0}
        upstream_obs = policy.get_obs

        def get_obs(m, d):
            obs = upstream_obs(m, d)
            ours = ctrl.observe(m, d)
            ph = ctrl.phase_for_obs(command)
            vec = np.hstack([ours["linvel"], ours["gyro"], ours["gravity"], command, ours["joint_pos"],
                             ours["joint_vel"], ctrl._last_action, np.cos(ph), np.sin(ph)]).astype(np.float32)
            assert np.array_equal(vec, obs)
            seen["ctrl"] = ctrl.act(ours, command.copy())
            seen["calls"] += 1
            return obs

        policy.get_obs = get_obs
        steps = round(4.0 / model.opt.timestep)
        for k in range(1, steps + 1):
            if k == steps * 3 // 4:
                command[:] = 0.0  # last second: zero command (T1 and Apollo freeze the gait clock)
            mujoco.mj_step(model, data)
            if k % policy._n_substeps == 0:
                assert np.array_equal(seen["ctrl"], data.ctrl)
        assert seen["calls"] == round(4.0 / ctrl.spec.ctrl_dt)
    finally:
        mujoco.set_mjcb_control(None)  # the callback is process-global


@pytest.mark.slow
@pytest.mark.parametrize("name", REAL)
def test_measured_velocity_agrees_with_what_the_policy_observes(name):
    """The tracking score uses heading-frame base velocity; the policy sees its own velocimeter.
    If the two disagreed, a tracking error could be an artefact of the frame it is measured in."""
    ctrl = controller_class(name)()
    seen = []
    ep = Rig(ctrl).run(10.0, (0.0, 0.3, 0.0), seed=0, on_step=lambda m, d, f: seen.append(ctrl.observe(m, d)["linvel"][:2]))
    assert np.abs(np.mean(seen[100:], axis=0) - ep.vel[100:].mean(axis=0)).max() < 0.02
