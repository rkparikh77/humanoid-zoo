"""The one interface every controller implements."""
from __future__ import annotations

from dataclasses import dataclass

import mujoco
import numpy as np


@dataclass(frozen=True)
class Spec:
    name: str
    robot: str
    source: str  # where the policy and model come from (URL)
    licence: str
    sim_dt: float  # simulator timestep the policy was released with (s)
    ctrl_dt: float  # policy period (s)
    action_scale: float
    base_body: str  # floating base: velocity and height are measured here
    torso_body: str  # pushes are applied here and tilt is measured here
    gains: str  # where the PD gains come from
    notes: str = ""  # settings this controller needs that differ from the common protocol
    # What the policy was trained on, copied from the upstream training config. Empty if unknown.
    trained_commands: tuple = ()  # ((vx lo, hi), (vy lo, hi), (yaw rate lo, hi)) in m/s and rad/s
    trained_kick: tuple = ()  # (lo, hi) m/s: size of the base-velocity kicks used in training


class Controller:
    """Subclass this in one adapter file. `act` returns the actuator command (`data.ctrl`):
    joint position targets for position-actuated models, torques for motor-actuated ones."""

    spec: Spec

    def load_model(self) -> mujoco.MjModel:
        raise NotImplementedError

    def init_state(self, model: mujoco.MjModel, data: mujoco.MjData) -> None:
        """Put `data` in the controller's starting pose."""
        mujoco.mj_resetData(model, data)

    def reset(self) -> None:
        """Clear internal state (last action, gait clock)."""

    def observe(self, model: mujoco.MjModel, data: mujoco.MjData) -> dict[str, np.ndarray]:
        """The observation builder: read what the policy needs from simulator state."""
        return {}

    def act(self, obs: dict[str, np.ndarray], command: np.ndarray) -> np.ndarray:
        """command = (vx, vy, yaw rate) in the robot's heading frame, in m/s and rad/s."""
        raise NotImplementedError
