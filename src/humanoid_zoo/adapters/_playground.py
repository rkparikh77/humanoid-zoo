"""Shared code for MuJoCo Playground joystick policies (ONNX, 50 Hz, position targets).

Follows play_*_joystick.py in google-deepmind/mujoco_playground, experimental/sim2sim.
The policies and models are the work of the MuJoCo Playground authors, not of this project.
"""
from __future__ import annotations

import mujoco
import numpy as np

from .. import assets
from ..controller import Controller

CTRL_DT = 0.02
SOURCE = (
    "https://github.com/google-deepmind/mujoco_playground/tree/"
    f"{assets.PLAYGROUND[1]}/{assets.PG_SRC}/experimental/sim2sim"
)


class PlaygroundJoystick(Controller):
    robot_dir: str  # folder under mujoco_playground/_src/locomotion
    menagerie_dir: str  # folder in mujoco_menagerie with the meshes
    menagerie_extra: tuple[str, ...] = ()
    scene = "scene_mjx_feetonly_flat_terrain.xml"
    policy: str  # file name under experimental/sim2sim/onnx
    default_key: str  # keyframe that defines the default joint pose
    start_key: str  # keyframe the upstream play script starts from

    def load_model(self) -> mujoco.MjModel:
        import onnxruntime as rt

        files = assets.playground_assets(self.robot_dir, self.menagerie_dir, self.menagerie_extra)
        model = mujoco.MjModel.from_xml_path(str(assets.playground_scene(self.robot_dir, self.scene)), files)
        model.opt.timestep = self.spec.sim_dt
        self.default_pose = model.keyframe(self.default_key).qpos[7:].copy()
        opts = rt.SessionOptions()
        opts.intra_op_num_threads = opts.inter_op_num_threads = 1  # single thread: bit-identical reruns
        self._session = rt.InferenceSession(
            str(assets.policy_path(self.policy)), opts, providers=["CPUExecutionProvider"]
        )
        self.reset()
        return model

    def load_spec(self) -> mujoco.MjSpec:
        """The same scene as an editable spec; humanoid_zoo.gap uses it to swap the floor for a heightfield."""
        files = assets.playground_assets(self.robot_dir, self.menagerie_dir, self.menagerie_extra)
        return mujoco.MjSpec.from_file(str(assets.playground_scene(self.robot_dir, self.scene)), assets=files)

    def init_state(self, model, data):
        mujoco.mj_resetDataKeyframe(model, data, model.keyframe(self.start_key).id)

    def reset(self):
        self._last_action = np.zeros(len(self.default_pose), np.float32)
        self._phase = np.array([0.0, np.pi])

    # Per-robot hooks: each adapter states its own values.
    def gait_freq(self, command: np.ndarray) -> float:
        return 1.5

    def phase_for_obs(self, command: np.ndarray) -> np.ndarray:
        return self._phase

    def act(self, obs, command):
        ph = self.phase_for_obs(command)
        vec = np.hstack([
            obs["linvel"], obs["gyro"], obs["gravity"], command,
            obs["joint_pos"], obs["joint_vel"], self._last_action, np.cos(ph), np.sin(ph),
        ]).astype(np.float32)
        action = self._session.run(["continuous_actions"], {"obs": vec[None]})[0][0]
        self._last_action = action.copy()
        step = 2 * np.pi * self.gait_freq(command) * CTRL_DT
        self._phase = np.fmod(self._phase + step + np.pi, 2 * np.pi) - np.pi
        return action * self.spec.action_scale + self.default_pose


def imu_obs(model, data, default_pose, linvel: str, gyro: str, imu_site: str) -> dict[str, np.ndarray]:
    """Proprioceptive readings shared by all four policies; sensor names differ per robot."""
    up = data.site_xmat[model.site(imu_site).id].reshape(3, 3)
    return {
        "linvel": data.sensor(linvel).data.copy(),
        "gyro": data.sensor(gyro).data.copy(),
        "gravity": up.T @ np.array([0.0, 0.0, -1.0]),
        "joint_pos": data.qpos[7:] - default_pose,
        "joint_vel": data.qvel[6:].copy(),
    }
