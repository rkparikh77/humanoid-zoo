"""Apptronik Apollo (32 DoF) joystick policy from MuJoCo Playground. Obs: 112, action: 32."""
import numpy as np

from ..controller import Spec
from ._playground import CTRL_DT, SOURCE, PlaygroundJoystick, imu_obs


class Apollo(PlaygroundJoystick):
    spec = Spec(
        name="playground-apollo", robot="Apptronik Apollo", source=SOURCE,
        licence="policy Apache-2.0 (MuJoCo Playground); model Apache-2.0 (Apptronik, via MuJoCo Menagerie)",
        sim_dt=0.005, ctrl_dt=CTRL_DT, action_scale=0.5, base_body="base_link", torso_body="torso_link",
        gains="PD gains are the position-actuator kp and kv in the Playground MJCF, unchanged",
        # command_config min / max and push_config.magnitude_range
        trained_commands=((-1.5, 1.5), (-0.8, 0.8), (-1.5, 1.5)), trained_kick=(0.1, 2.0),
        notes="needs a 0.005 s timestep and the implicitfast integrator set in its MJCF; "
        "gait clock frozen at zero command; gait frequency rises with command size",
    )
    robot_dir, menagerie_dir, menagerie_extra = "apollo", "apptronik_apollo", ("assets/ability_hand",)
    policy, default_key = "apollo_policy.onnx", "knees_bent"
    start_key = "stand"  # as upstream; the default pose is still knees_bent

    def observe(self, model, data):
        return imu_obs(model, data, self.default_pose, "local_linvel", "gyro", "imu")

    def gait_freq(self, command):
        size = np.linalg.norm(command)
        return 1.25 if size < 0.01 else 1.25 + 0.5 * min(size, 1.5) / 1.5

    def phase_for_obs(self, command):
        return self._phase if np.linalg.norm(command) >= 0.01 else np.full(2, np.pi)
