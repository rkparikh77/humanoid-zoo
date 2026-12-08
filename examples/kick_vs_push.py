"""Why do policies trained with 2 m/s "pushes" fall at under 1 m/s here?

MuJoCo Playground trains with velocity kicks: it adds a velocity to the floating base,
so every link moves together and nothing rotates. This harness shoves the torso with a
force for 0.1 s. This script applies three disturbances of the same nominal size:

  torso push     the harness push: all of the impulse on the torso
  spread push    the same impulse over the same 0.1 s, shared among all bodies by mass,
                 so it acts through the centre of mass and does not tip the robot
  velocity kick  the training-style instant change of base velocity

    python examples/kick_vs_push.py
"""
import numpy as np

from humanoid_zoo import Push, Rig
from humanoid_zoo.adapters import REGISTRY, controller_class
from humanoid_zoo.sim import PUSH_DURATION

ONSET, WATCH, DIRECTIONS, SEEDS, SIZES = 3.5, 4.0, (0, 90, 180, 270), 3, (0.8, 1.2, 1.6, 2.0)
WALK = (0.5, 0.0, 0.0)


def heading(data, rig):
    return np.arctan2(data.xmat[rig.base][3], data.xmat[rig.base][0])


print(f"{'controller':22s} {'size m/s':>8s} {'torso push':>11s} {'spread push':>12s} {'velocity kick':>14s}   (survived / trials, walking)")
for name in sorted(n for n in REGISTRY if n.startswith("playground-")):
    rig = Rig(controller_class(name)())
    model = rig.model
    others = np.array([b for b in range(1, model.nbody) if b != rig.torso])
    torso_share = model.body_mass[rig.torso] / rig.nominal_mass
    for dv in SIZES:
        pushed = spread = kicked = 0
        for deg in DIRECTIONS:
            for seed in range(SEEDS):
                pushed += not rig.run(ONSET + WATCH, WALK, seed, [Push(ONSET, dv, deg)]).fell

                state = {}

                def spread_force(model, data, force):
                    # The runner applies the torso's share as a normal push; this adds the other bodies' shares.
                    if "dir" not in state and data.time >= ONSET - 1e-9:
                        ang = heading(data, rig) + np.deg2rad(deg)
                        state["dir"], state["end"] = np.array([np.cos(ang), np.sin(ang), 0.0]), data.time + PUSH_DURATION
                        data.xfrc_applied[others, :3] = np.outer(model.body_mass[others], state["dir"]) * dv / PUSH_DURATION
                    elif "dir" in state and data.time >= state["end"] - 1e-9:
                        data.xfrc_applied[others] = 0.0

                ep = rig.run(ONSET + WATCH, WALK, seed, [Push(ONSET, dv * torso_share, deg)], on_step=spread_force)
                spread += not ep.fell

                done = []

                def kick(model, data, force):
                    if not done and data.time >= ONSET - 1e-9:
                        ang = heading(data, rig) + np.deg2rad(deg)
                        data.qvel[:2] += dv * np.array([np.cos(ang), np.sin(ang)])
                        done.append(1)

                kicked += not rig.run(ONSET + WATCH, WALK, seed, on_step=kick).fell
        n = len(DIRECTIONS) * SEEDS
        print(f"{name:22s} {dv:8.1f} {pushed:>8d}/{n} {spread:>9d}/{n} {kicked:>11d}/{n}")
