"""Run one seeded episode and record everything the tests score, from simulator state only."""
from __future__ import annotations

import copy
from dataclasses import dataclass
from typing import Callable, Sequence

import mujoco
import numpy as np

from .controller import Controller

# Fall definition, the same for every controller.
MAX_TILT_DEG = 60.0  # torso z-axis more than this far from vertical
MIN_HEIGHT_RATIO = 0.6  # base lower than this fraction of its height at the start
PUSH_DURATION = 0.1  # s; a push is a constant horizontal force on the torso for this long
INIT_NOISE = 0.02  # rad; the seed perturbs each starting joint angle by up to this much


def fallen(tilt_deg: float, height: float, start_height: float) -> bool:
    ok = tilt_deg <= MAX_TILT_DEG and height >= MIN_HEIGHT_RATIO * start_height
    return not ok  # NaN in either value also counts as a fall


@dataclass(frozen=True)
class Push:
    time: float  # s, onset
    delta_v: float  # m/s; impulse = delta_v * nominal robot mass
    direction_deg: float  # in the robot's heading frame at onset: 0 pushes it forward, 90 to its left


@dataclass
class Episode:
    """One sample per control step, taken after the step."""
    t: np.ndarray
    pos: np.ndarray  # base position, world (n, 3)
    vel: np.ndarray  # base linear velocity in the heading frame, (n, 2): forward, left
    yaw_rate: np.ndarray
    tilt_deg: np.ndarray
    energy: np.ndarray  # cumulative sum over joints of |torque * joint velocity| dt, in J
    fell: bool
    fall_time: float  # s; equals the episode length if it never fell
    mass: float  # kg, of the simulated (possibly rescaled) robot
    nominal_mass: float  # kg; push impulse in N s = delta_v * nominal_mass


class Rig:
    """A controller plus its loaded model. Build once, run many episodes."""

    def __init__(self, controller: Controller, mass_scale: float = 1.0, friction_scale: float = 1.0):
        self.controller = controller
        nominal = controller.load_model()
        self.base = nominal.body(controller.spec.base_body).id
        self.torso = nominal.body(controller.spec.torso_body).id
        self.nominal_mass = float(nominal.body_subtreemass[self.base])
        start = mujoco.MjData(nominal)
        controller.init_state(nominal, start)
        mujoco.mj_forward(nominal, start)
        self.com_height = float(start.subtree_com[self.base][2])  # whole robot, start pose, floor at z = 0
        self.start_height = float(start.xpos[self.base][2])  # base height of the unperturbed start pose
        # xfrc_applied acts at the torso body's own centre of mass; this is its height above the robot's
        self.push_arm = float(start.xipos[self.torso][2] - self.com_height)
        self.model = model = copy.copy(nominal)
        if mass_scale != 1.0:
            model.body_mass[:] *= mass_scale
            model.body_inertia[:] *= mass_scale
            mujoco.mj_setConst(model, mujoco.MjData(model))
        if friction_scale != 1.0:
            model.geom_friction[:, 0] *= friction_scale  # used when geoms collide without a pair
            model.pair_friction[:, :2] *= friction_scale  # used by explicit contact pairs
        self.mass = float(model.body_subtreemass[self.base])
        self.substeps = round(controller.spec.ctrl_dt / model.opt.timestep)
        # dofs driven by an actuator, and the 1-dof joints the seed perturbs
        self.act_dofs = model.jnt_dofadr[model.actuator_trnid[:, 0]]
        one_dof = np.isin(model.jnt_type, (mujoco.mjtJoint.mjJNT_HINGE, mujoco.mjtJoint.mjJNT_SLIDE))
        self.noise_qpos = model.jnt_qposadr[one_dof]
        # Hooks for humanoid_zoo.gap; both off here, so v0.1 episodes are unchanged.
        self.pre_step: Callable[[mujoco.MjModel, mujoco.MjData], None] | None = None  # before every mj_step
        self.ground: Callable[[np.ndarray], float] | None = None  # ground height under a world position

    def run(
        self,
        duration: float,
        command: Callable[[float], Sequence[float]] | Sequence[float],
        seed: int = 0,
        pushes: Sequence[Push] = (),
        init_noise: float = INIT_NOISE,
        on_step: Callable[[mujoco.MjModel, mujoco.MjData, np.ndarray], None] | None = None,
    ) -> Episode:
        model, ctrl = self.model, self.controller
        data = mujoco.MjData(model)
        ctrl.init_state(model, data)
        ctrl.reset()
        rng = np.random.default_rng(seed)
        data.qpos[self.noise_qpos] += rng.uniform(-init_noise, init_noise, len(self.noise_qpos))
        mujoco.mj_forward(model, data)
        start_height = data.xpos[self.base][2]
        if self.ground:
            start_height -= self.ground(data.xpos[self.base])
        command_fn = command if callable(command) else (lambda t: command)
        dt = model.opt.timestep
        rows, energy, fell = [], 0.0, False
        forces: dict[int, np.ndarray] = {}  # push index -> world force, fixed at onset
        vel6 = np.zeros(6)
        k, push_steps = 0, round(PUSH_DURATION / dt)  # count sim steps so every push lasts exactly as long
        for _ in range(round(duration / ctrl.spec.ctrl_dt)):
            cmd = np.asarray(command_fn(data.time), dtype=float)
            data.ctrl[:] = ctrl.act(ctrl.observe(model, data), cmd)
            for _ in range(self.substeps):
                force = np.zeros(3)
                for i, p in enumerate(pushes):
                    if 0 <= k - round(p.time / dt) < push_steps:
                        if i not in forces:
                            ang = _yaw(data.xmat[self.base]) + np.deg2rad(p.direction_deg)
                            size = p.delta_v * self.nominal_mass / PUSH_DURATION
                            forces[i] = size * np.array([np.cos(ang), np.sin(ang), 0.0])
                        force += forces[i]
                data.xfrc_applied[self.torso, :3] = force
                if self.pre_step:
                    self.pre_step(model, data)
                mujoco.mj_step(model, data)
                k += 1
                torque = data.qfrc_actuator[self.act_dofs] + data.qfrc_passive[self.act_dofs]
                energy += float(np.abs(torque * data.qvel[self.act_dofs]).sum()) * dt
            mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_BODY, self.base, vel6, 0)
            yaw = _yaw(data.xmat[self.base])
            c, s = np.cos(yaw), np.sin(yaw)
            pos = data.xpos[self.base].copy()
            tilt = float(np.degrees(np.arccos(np.clip(data.xmat[self.torso][8], -1.0, 1.0))))
            # MuJoCo resets the state by itself when the simulation diverges, which rewinds its clock
            if not np.isfinite(data.qpos).all() or abs(data.time - k * dt) > dt / 2:
                tilt = float("nan")
            rows.append((k * dt, *pos, c * vel6[3] + s * vel6[4], -s * vel6[3] + c * vel6[4], vel6[2], tilt, energy))
            if on_step:
                on_step(model, data, data.xfrc_applied[self.torso, :3])
            if fallen(tilt, pos[2] - self.ground(pos) if self.ground else pos[2], start_height):
                fell = True
                break
        a = np.array(rows)
        return Episode(
            t=a[:, 0], pos=a[:, 1:4], vel=a[:, 4:6], yaw_rate=a[:, 6], tilt_deg=a[:, 7], energy=a[:, 8],
            fell=fell, fall_time=float(a[-1, 0]), mass=self.mass, nominal_mass=self.nominal_mass,
        )


def _yaw(xmat: np.ndarray) -> float:
    return float(np.arctan2(xmat[3], xmat[0]))
