"""Reality-gap perturbations: small, composable changes to the simulation loop.

A perturbation is a dict {axis name: value}; an axis that is absent, or at its nominal
value, is skipped entirely, so the empty dict reproduces a v0.1 episode bit for bit.
The models are documented in docs/DERIVATIONS.md. This is a simulation proxy for the
gap between a training simulator and hardware; nothing here touches a real robot.
"""
from __future__ import annotations

import copy
from dataclasses import dataclass

import mujoco
import numpy as np

from .controller import Controller
from .sim import Rig

CHANNELS = ("linvel", "gyro", "gravity", "joint_pos", "joint_vel")
FOOT_HALF_LENGTH = 0.12  # m; on a slope the start pose is raised so feet this long do not start inside the ground
HFIELD_RADIUS, HFIELD_CELL, HFIELD_CENTRE_X, FLAT_PATCH = 10.0, 0.1, 5.0, 0.5  # m
INTEGRATORS = ("Euler", "RK4", "implicit", "implicitfast")  # index = mjtIntegrator value


@dataclass(frozen=True)
class Axis:
    unit: str
    nominal: float | None  # None: the robot's own released setting
    values: tuple  # one-at-a-time grid
    box: tuple | None  # range used by the joint (Sobol) design; None = one-at-a-time only
    model: str  # one-line statement of what is changed


_DELAYS = (0, 10, 20, 30, 40, 60, 80, 100)
_LEVELS = (0, 1, 2, 3, 5, 8, 12, 20)
AXES: dict[str, Axis] = {
    "action_delay": Axis("ms", 0, _DELAYS, (0, 40), "the target reaching the motors is the policy output from this long ago (first-order hold between control steps)"),
    "obs_delay": Axis("ms", 0, _DELAYS, (0, 40), "the policy sees the observation from this long ago (first-order hold between control steps)"),
    "motor_strength": Axis("x", 1, (0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1, 1.2, 1.5), (0.7, 1.1), "actuator torque multiplier: kp_scale, kd_scale and torque_limit applied together"),
    "torque_limit": Axis("x", 1, (0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.8, 1), (0.5, 1), "joint actuator torque limit (actuatorfrcrange) scaled"),
    "actuator_lag": Axis("ms", 0, (0, 5, 10, 20, 30, 50, 80, 120), (0, 30), "position target passed through a first-order low-pass with this time constant"),
    "kp_scale": Axis("x", 1, (0.3, 0.5, 0.7, 0.85, 1, 1.15, 1.3, 1.5, 2, 3), (0.7, 1.3), "position gain scaled"),
    "kd_scale": Axis("x", 1, (0.1, 0.25, 0.5, 0.75, 1, 1.5, 2, 3, 5), (0.5, 2), "velocity gain scaled: actuator kv and the damping of actuated joints (the MJCFs keep kd in one or the other)"),
    "noise": Axis("x training", 0, _LEVELS, (0, 3), "uniform noise on every observation channel, amplitude = level x the upstream training scale"),
    "bias": Axis("x training", 0, _LEVELS, (0, 3), "constant offset on every observation channel, size = level x the upstream noise scale, sign drawn per entry from the seed"),
    "friction": Axis("coefficient", 0.6, (0.05, 0.1, 0.2, 0.3, 0.4, 0.6, 0.8, 1, 1.5), (0.3, 1), "sliding friction between feet and floor"),
    "slope": Axis("deg", 0, (-20, -15, -10, -5, 0, 5, 10, 15, 20), (-5, 5), "floor pitched about the world y axis; positive is uphill for the starting heading"),
    "roughness": Axis("cm", 0, (0, 1, 2, 3, 4, 6, 8, 12), (0, 3), "floor replaced by a random heightfield, 0.1 m cells, this peak-to-peak height, flat under the start pose"),
    "solref_scale": Axis("x", 1, (0.5, 1, 2, 3, 5, 8), (0.5, 2), "contact time constant (solref[0]) scaled: larger is a softer floor"),
    "mass_scale": Axis("x", 1, (0.5, 0.7, 0.8, 0.9, 1, 1.1, 1.2, 1.3, 1.5, 2), (0.85, 1.15), "every link mass and inertia scaled"),
    "com_offset": Axis("cm", 0, (-15, -10, -5, -2, 0, 2, 5, 10, 15), (-3, 3), "torso centre of mass moved along the torso x axis (forward positive)"),
    "armature_scale": Axis("x", 1, (0.5, 1, 1.05, 2, 4, 8, 16), (1, 2), "reflected rotor inertia of actuated joints scaled"),
    "frictionloss_scale": Axis("x", 1, (0, 0.5, 1, 2, 4, 8, 16), (0.5, 2), "dry joint friction of actuated joints scaled"),
    "timestep": Axis("ms", None, (1, 2, 2.5, 4, 5, 10), None, "physics timestep; must divide the 20 ms control period"),
    "integrator": Axis("index", None, (0, 1, 2, 3), None, "MuJoCo integrator: " + ", ".join(f"{i} {n}" for i, n in enumerate(INTEGRATORS))),
}
for _kind, _what in (("noise", "uniform noise"), ("bias", "constant offset")):
    for _ch in CHANNELS:
        AXES[f"{_kind}_{_ch}"] = Axis("x training", 0, _LEVELS, None, f"{_what} on the {_ch} channel only")

# What each policy was trained on, read from the upstream config at the commit pinned in assets.py:
# <robot>/joystick.py default_config().noise_config (uniform, +-scale, level 1.0) and <robot>/randomize.py.
# Values are those in the code; where a comment in that file disagrees with the code, the code wins.
_NOISE = {"linvel": 0.1, "gyro": 0.2, "gravity": 0.05, "joint_pos": 0.03, "joint_vel": 1.5}
_BH_POS = [0.03, 0.03, 0.03, 0.05, 0.08, 0.03] * 2  # hip_pos, kfe_pos, ffe_pos, faa_pos per leg
_NOISE_RANGE = {k: (0.0, 1.0) for k in ["noise"] + [f"noise_{c}" for c in CHANNELS]}
TRAINED: dict[str, dict] = {
    "playground-g1": {"noise": _NOISE, "ranges": {
        "friction": (0.4, 1.0), "frictionloss_scale": (0.5, 2.0), "armature_scale": (1.0, 1.05), "mass_scale": (0.9, 1.1)}},
    "playground-t1": {"noise": _NOISE, "ranges": {
        "friction": (0.2, 0.6), "frictionloss_scale": (0.9, 1.1), "armature_scale": (1.0, 1.05), "mass_scale": (0.98, 1.02),
        "kp_scale": (0.9, 1.1)}},
    "playground-berkeley": {"noise": {**_NOISE, "joint_pos": _BH_POS}, "ranges": {
        "friction": (0.4, 1.0), "frictionloss_scale": (0.9, 1.1), "armature_scale": (1.0, 1.05), "mass_scale": (0.9, 1.1)}},
    # no randomize.py and no entry in the locomotion registry's _randomizer at the pinned commit
    "playground-apollo": {"noise": _NOISE, "ranges": {}},
}


def trained_ranges(name: str) -> dict[str, tuple]:
    return {**_NOISE_RANGE, **TRAINED.get(name, {"ranges": {}})["ranges"]}


def held(history: list, steps: float):
    """Value of a signal sampled once per control step, `steps` control steps ago: whole
    steps shift the sequence, a fraction interpolates linearly between the two neighbours
    (first-order hold). Before the first sample the signal equals the first sample."""
    k, f = int(steps // 1), steps % 1
    older = lambda i: history[max(len(history) - 1 - i, 0)]
    return older(k) if f == 0 else (1 - f) * older(k) + f * older(k + 1)


class Perturbed(Controller):
    """Wraps a controller: noise, bias and delay on what it observes; delay and lag on what it commands.
    The wrapped policy keeps its own last action and gait clock."""

    def __init__(self, inner: Controller, gap: dict, noise_scales: dict, raise_z: float = 0.0):
        self.inner, self.spec, self.gap, self.raise_z, self.seed = inner, inner.spec, gap, raise_z, 0
        self.level = {c: (gap.get("noise", 0) + gap.get(f"noise_{c}", 0), gap.get("bias", 0) + gap.get(f"bias_{c}", 0),
                          np.asarray(noise_scales[c], float)) for c in CHANNELS}
        dt = self.spec.ctrl_dt * 1000
        self.act_steps, self.obs_steps = gap.get("action_delay", 0) / dt, gap.get("obs_delay", 0) / dt
        self.lag = gap.get("actuator_lag", 0) / 1000
        self.reset()

    def load_model(self):
        return self.inner.load_model()

    def init_state(self, model, data):
        self.inner.init_state(model, data)
        data.qpos[2] += self.raise_z

    def reset(self):
        self.inner.reset()
        self._noise = np.random.default_rng([self.seed, 3])  # its own stream: the start pose uses default_rng(seed)
        self._sign = np.random.default_rng([self.seed, 4])
        self._bias, self._obs, self._act, self._filtered, self.target = {}, [], [], None, None
        self.commanded, self.applied = [], []  # what the policy asked for / what reached data.ctrl, per control step

    def observe(self, model, data):
        obs = dict(self.inner.observe(model, data))
        for c, (noise, bias, scale) in self.level.items():
            if c not in obs or (noise == 0 and bias == 0):
                continue
            if noise:
                obs[c] = obs[c] + noise * scale * self._noise.uniform(-1, 1, obs[c].shape)
            if bias:
                if c not in self._bias:
                    self._bias[c] = bias * scale * self._sign.choice([-1.0, 1.0], obs[c].shape)
                obs[c] = obs[c] + self._bias[c]
        if self.obs_steps:
            self._obs = (self._obs + [obs])[-int(self.obs_steps) - 2:]
            obs = {key: held([o[key] for o in self._obs], self.obs_steps) for key in obs}
        return obs

    def act(self, obs, command):
        target = np.asarray(self.inner.act(obs, command), float)
        self.commanded.append(target)
        if self.act_steps:
            self._act = (self._act + [target])[-int(self.act_steps) - 2:]
            target = held(self._act, self.act_steps)
        self.target = target
        if self.lag:
            if self._filtered is None:
                self._filtered = target.copy()  # the filter starts settled on the first target
            target = self._filtered
        self.applied.append(np.array(target))
        return target

    def pre_step(self, model, data):
        """Exact one-timestep update of dy/dt = (target - y) / lag, with the target held over the step."""
        self._filtered = self.target + (self._filtered - self.target) * np.exp(-model.opt.timestep / self.lag)
        data.ctrl[:] = self._filtered


def rough_model(controller: Controller) -> mujoco.MjModel:
    """The controller's scene with its `floor` geom turned into a heightfield (existing contact pairs keep working).
    Heights are uniform random per 0.1 m grid point, fixed by a constant seed. Grid points within 0.5 m of the
    origin sit at mid-height, so the ground is exactly flat at z = 0 within about 0.35 m of the start."""
    spec = controller.load_spec()
    n = round(2 * HFIELD_RADIUS / HFIELD_CELL) + 1
    spec.add_hfield(name="gap_terrain", nrow=n, ncol=n, size=[HFIELD_RADIUS, HFIELD_RADIUS, 1.0, 0.1], userdata=[0.0] * (n * n))
    floor = spec.geom("floor")
    floor.type, floor.hfieldname = mujoco.mjtGeom.mjGEOM_HFIELD, "gap_terrain"
    model = spec.compile()
    xy = np.linspace(-HFIELD_RADIUS, HFIELD_RADIUS, n)
    heights = np.random.default_rng(0).uniform(0, 1, (n, n))  # [row = y, column = x]
    heights[np.hypot(xy[None, :] + HFIELD_CENTRE_X, xy[:, None]) <= FLAT_PATCH] = 0.5
    model.hfield_data[:] = heights.ravel()
    return model


def apply(model: mujoco.MjModel, gap: dict, torso: int) -> None:
    """Edit a model copy in place. Every block is skipped at the nominal value."""
    g = lambda k: gap.get(k, AXES[k].nominal)
    joints = model.actuator_trnid[:, 0]
    dofs = model.jnt_dofadr[joints]
    floor = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "floor")
    if g("timestep") is not None:
        model.opt.timestep = g("timestep") / 1000
    if g("integrator") is not None:
        model.opt.integrator = int(g("integrator"))
    if g("mass_scale") != 1:
        model.body_mass[:] *= g("mass_scale")
        model.body_inertia[:] *= g("mass_scale")
    if g("com_offset") != 0:
        model.body_ipos[torso, 0] += g("com_offset") / 100
        model.body_sameframe[torso] = 0  # else MuJoCo may reuse the body frame and ignore body_ipos
    if g("armature_scale") != 1:
        model.dof_armature[dofs] *= g("armature_scale")
    if g("frictionloss_scale") != 1:
        model.dof_frictionloss[dofs] *= g("frictionloss_scale")
    # motor_strength is by construction kp_scale, kd_scale and torque_limit applied together
    for scale, kp, kd, limit in ((g("motor_strength"), 1, 1, 1), (g("kp_scale"), 1, 0, 0), (g("kd_scale"), 0, 1, 0), (g("torque_limit"), 0, 0, 1)):
        if scale == 1:
            continue
        if kp:
            model.actuator_gainprm[:, 0] *= scale
            model.actuator_biasprm[:, 1] *= scale
        if kd:  # the MJCFs keep the velocity gain in actuator kv (Apollo) or in joint damping (the others)
            model.actuator_biasprm[:, 2] *= scale
            model.dof_damping[dofs] *= scale
        if limit:
            model.jnt_actfrcrange[joints] *= scale
            model.actuator_forcerange[:] *= scale
    if g("friction") != AXES["friction"].nominal:
        if floor < 0:
            raise ValueError("the friction axis needs a geom named 'floor'")
        model.geom_friction[floor, 0] = g("friction")  # used where the floor geom has priority (T1, Berkeley)
        pairs = (model.pair_geom1 == floor) | (model.pair_geom2 == floor)
        model.pair_friction[pairs, :2] = g("friction")  # used by explicit foot-floor pairs (G1, Apollo)
    if g("solref_scale") != 1:
        model.geom_solref[:, 0] *= g("solref_scale")
        model.pair_solref[:, 0] *= g("solref_scale")
    rough, slope = g("roughness") / 100, np.deg2rad(g("slope"))
    if rough or slope:
        if floor < 0:
            raise ValueError("slope and roughness need a geom named 'floor'")
        c, s = np.cos(slope), np.sin(slope)
        local = np.array([HFIELD_CENTRE_X, 0.0, -rough / 2]) if rough else np.zeros(3)
        model.geom_pos[floor] = np.array([[c, 0, -s], [0, 1, 0], [s, 0, c]]) @ local  # rotation about y by -slope
        model.geom_quat[floor] = [np.cos(slope / 2), 0, -np.sin(slope / 2), 0]
        model.geom_sameframe[floor] = 0  # else MuJoCo reuses the world frame and ignores geom_pos / geom_quat
        if rough:
            model.hfield_size[model.geom_dataid[floor], 2] = rough
    if any(g(k) != AXES[k].nominal for k in ("mass_scale", "com_offset", "armature_scale")):
        mujoco.mj_setConst(model, mujoco.MjData(model))


class GapRig(Rig):
    """A Rig whose perturbation can be changed between episodes without reloading the model."""

    def __init__(self, controller: Controller, gap: dict | None = None, noise_scales: dict | None = None):
        super().__init__(controller)
        self.inner, self._nominal, self._rough = controller, self.model, None
        self.noise_scales = noise_scales or TRAINED.get(controller.spec.name, {"noise": _NOISE})["noise"]
        self.set_gap(gap or {})

    def set_gap(self, gap: dict) -> "GapRig":
        if bad := set(gap) - set(AXES):
            raise KeyError(f"unknown axes {sorted(bad)}; choose from {sorted(AXES)}")
        self.gap = gap = {k: v for k, v in gap.items() if v != AXES[k].nominal}
        self.controller, self.model, self.pre_step, self.ground = self.inner, self._nominal, None, None
        if not gap:
            return self._refresh()
        base = self._nominal
        if gap.get("roughness"):
            self._rough = self._rough or rough_model(self.inner)
            base = self._rough
        self.model = copy.copy(base)
        self.model.opt.timestep = self._nominal.opt.timestep
        apply(self.model, gap, self.torso)
        tan = float(np.tan(np.deg2rad(gap.get("slope", 0))))
        if tan:
            self.ground = lambda pos: pos[0] * tan  # the plane z = x tan(slope); roughness adds at most its height
        self.controller = Perturbed(self.inner, gap, self.noise_scales, raise_z=FOOT_HALF_LENGTH * abs(tan))
        if gap.get("actuator_lag"):
            self.pre_step = self.controller.pre_step
        return self._refresh()

    def _refresh(self) -> "GapRig":
        ratio = self.inner.spec.ctrl_dt / self.model.opt.timestep
        if abs(ratio - round(ratio)) > 1e-9:
            raise ValueError(f"timestep {self.model.opt.timestep} s does not divide the control period")
        self.substeps = round(ratio)
        self.mass = float(self.model.body_subtreemass[self.base])
        return self

    def run(self, duration, command, seed: int = 0, **kw):
        if self.controller is not self.inner:
            self.controller.seed = seed  # read by Perturbed.reset(), which Rig.run calls
        return super().run(duration, command, seed, **kw)
