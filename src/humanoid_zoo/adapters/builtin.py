"""A tiny built-in model with a trivial controller. Used by the tests, and as a
template for a torque-actuated adapter. It is a 2 kg puck sliding on a plane."""
import mujoco
import numpy as np

from ..controller import Controller, Spec

PUCK_XML = """
<mujoco>
  <option timestep="0.002" gravity="0 0 0"/>
  <worldbody>
    <body name="puck" pos="0 0 0.5">
      <joint name="x" type="slide" axis="1 0 0"/>
      <joint name="y" type="slide" axis="0 1 0"/>
      <joint name="yaw" type="hinge" axis="0 0 1"/>
      <geom type="box" size="0.1 0.1 0.05" mass="2"/>
    </body>
  </worldbody>
  <actuator>
    <motor joint="x"/> <motor joint="y"/> <motor joint="yaw"/>
  </actuator>
</mujoco>
"""


class Puck(Controller):
    """Proportional velocity control. With gain=0 the puck coasts, which the tests use
    to check the push impulse exactly."""

    spec = Spec(
        name="builtin-puck", robot="2 kg puck (built in)", source="this repository", licence="MIT",
        sim_dt=0.002, ctrl_dt=0.02, action_scale=1.0, base_body="puck", torso_body="puck",
        gains="proportional gain on velocity error, 40 N per m/s",
    )

    def __init__(self, gain: float = 40.0):
        self.gain = gain

    def load_model(self):
        return mujoco.MjModel.from_xml_string(PUCK_XML)

    def observe(self, model, data):
        return {"yaw": data.qpos[2:3].copy(), "vel": data.qvel.copy()}

    def act(self, obs, command):
        c, s = np.cos(obs["yaw"][0]), np.sin(obs["yaw"][0])
        want = np.array([c * command[0] - s * command[1], s * command[0] + c * command[1], command[2]])
        # two forces and a torque; the yaw gain is small because the puck's yaw inertia is small
        return self.gain * np.array([1.0, 1.0, 0.005]) * (want - obs["vel"])
