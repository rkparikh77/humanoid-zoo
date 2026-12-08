"""Booster T1 (23 DoF) joystick policy from MuJoCo Playground. Obs: 85, action: 23."""
import numpy as np

from ..controller import Spec
from ._playground import CTRL_DT, SOURCE, PlaygroundJoystick, imu_obs


class T1(PlaygroundJoystick):
    spec = Spec(
        name="playground-t1", robot="Booster T1", source=SOURCE,
        licence="policy Apache-2.0 (MuJoCo Playground); model Apache-2.0 (Booster Robotics, via MuJoCo Menagerie)",
        sim_dt=0.002, ctrl_dt=CTRL_DT, action_scale=1.0, base_body="Trunk", torso_body="Trunk",
        gains="PD gains are the position-actuator kp and joint damping in the Playground MJCF, unchanged",
        # lin_vel_x / lin_vel_y / ang_vel_yaw and push_config.magnitude_range
        trained_commands=((-1.0, 1.0), (-0.8, 0.8), (-1.0, 1.0)), trained_kick=(0.1, 1.0),
        notes="gait clock frozen at zero command; head joints masked out of the observation",
    )
    robot_dir, menagerie_dir = "t1", "booster_t1"
    policy, default_key = "t1_policy.onnx", "home"
    start_key = "home"

    def observe(self, model, data):
        obs = imu_obs(model, data, self.default_pose, "local_linvel", "gyro", "imu")
        obs["joint_pos"][:2] = 0.0  # the two head joints are hidden from the policy upstream
        obs["joint_vel"][:2] = 0.0
        return obs

    def phase_for_obs(self, command):
        return self._phase if np.linalg.norm(command) >= 0.01 else np.full(2, np.pi)
