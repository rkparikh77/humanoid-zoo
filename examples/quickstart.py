"""Load one released controller, walk it forward, shove it, and print what happened.

    python examples/quickstart.py
"""
from humanoid_zoo import Push, Rig
from humanoid_zoo.adapters import controller_class

rig = Rig(controller_class("playground-t1")())  # downloads the policy and model on first use
episode = rig.run(duration=8.0, command=(0.5, 0.0, 0.0), seed=0, pushes=[Push(time=3.0, delta_v=0.4, direction_deg=90)])
print(f"robot mass      {rig.nominal_mass:.1f} kg")
print(f"push impulse    {0.4 * rig.nominal_mass:.1f} N s from the right, at t = 3.0 s")
print(f"fell            {episode.fell}")
print(f"distance walked {episode.pos[-1, 0] - episode.pos[0, 0]:.2f} m forward in {episode.t[-1]:.1f} s")
print(f"largest tilt    {episode.tilt_deg.max():.1f} deg")
