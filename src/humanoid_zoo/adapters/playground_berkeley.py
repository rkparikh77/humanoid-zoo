"""Berkeley Humanoid (12 DoF, legs only) joystick policy from MuJoCo Playground. Obs: 52, action: 12."""
from ..controller import Spec
from ._playground import CTRL_DT, SOURCE, PlaygroundJoystick, imu_obs


class BerkeleyHumanoid(PlaygroundJoystick):
    spec = Spec(
        name="playground-berkeley", robot="Berkeley Humanoid", source=SOURCE,
        licence="policy Apache-2.0 (MuJoCo Playground); model BSD-3-Clause (Hybrid Robotics, via MuJoCo Menagerie)",
        sim_dt=0.002, ctrl_dt=CTRL_DT, action_scale=0.5, base_body="torso", torso_body="torso",
        gains="PD gains are the position-actuator kp and joint damping in the Playground MJCF, unchanged",
        # lin_vel_x / lin_vel_y / ang_vel_yaw and push_config.magnitude_range
        trained_commands=((-1.0, 1.0), (-1.0, 1.0), (-1.0, 1.0)), trained_kick=(0.1, 2.0),
    )
    robot_dir, menagerie_dir = "berkeley_humanoid", "berkeley_humanoid"
    policy, default_key = "bh_policy.onnx", "home"
    # upstream resets to keyframe index 1, which this model does not have; "home" is the training start
    start_key = "home"

    def observe(self, model, data):
        return imu_obs(model, data, self.default_pose, "local_linvel", "gyro", "imu")
