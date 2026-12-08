"""Unitree G1 (29 DoF) joystick policy from MuJoCo Playground. Obs: 103, action: 29."""
from ..controller import Spec
from ._playground import CTRL_DT, SOURCE, PlaygroundJoystick, imu_obs


class G1(PlaygroundJoystick):
    spec = Spec(
        name="playground-g1", robot="Unitree G1", source=SOURCE,
        licence="policy Apache-2.0 (MuJoCo Playground); model BSD-3-Clause (Unitree, via MuJoCo Menagerie)",
        sim_dt=0.002, ctrl_dt=CTRL_DT, action_scale=0.5, base_body="pelvis", torso_body="torso_link",
        gains="PD gains are the position-actuator kp and joint damping in the Playground MJCF, unchanged",
        # lin_vel_x / lin_vel_y / ang_vel_yaw and push_config.magnitude_range
        trained_commands=((-1.0, 1.0), (-0.5, 0.5), (-1.0, 1.0)), trained_kick=(0.1, 2.0),
    )
    robot_dir, menagerie_dir = "g1", "unitree_g1"
    policy, default_key = "g1_policy.onnx", "knees_bent"
    start_key = "knees_bent"

    def observe(self, model, data):
        return imu_obs(model, data, self.default_pose, "local_linvel_pelvis", "gyro_pelvis", "imu_in_pelvis")
