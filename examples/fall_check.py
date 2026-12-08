"""Does the fall rule agree with what happens next, and is 4 s long enough to watch?

Reruns part of the push test with the fall rule switched off and a 10 s horizon, then asks:
  - did every trial the rule calls a fall really end on the ground? (a robot that is flagged
    and then recovers would be a false alarm)
  - how many trials that pass the 4 s window fall in the 6 s after it?

    python examples/fall_check.py
"""
import numpy as np

from humanoid_zoo import Push, Rig, protocol, sim
from humanoid_zoo.adapters import REGISTRY, controller_class

HORIZON, SIZES, SEEDS = 10.0, (0.4, 0.6, 0.8, 1.0), 5
sim.fallen = lambda tilt, height, start: not (np.isfinite(tilt) and np.isfinite(height))  # only divergence stops a run

print(f"{'controller':22s} {'flagged':>8s} {'recovered after flag':>21s} {'passed 4 s':>11s} {'fell 4 to 10 s after push (standing + walking)':>47s}")
for name in sorted(n for n in REGISTRY if n.startswith("playground-")):
    rig = Rig(controller_class(name)())
    flagged = false_alarm = passed = 0
    late = dict.fromkeys(protocol.PUSH_MODES, 0)
    for mode, cmd in protocol.PUSH_MODES.items():
        for dv in SIZES:
            for direction in protocol.PUSH_DIRECTIONS:
                for seed in range(SEEDS):
                    onset = np.random.default_rng([seed, 1]).uniform(*protocol.PUSH_ONSET)
                    ep = rig.run(onset + HORIZON, cmd, seed, [Push(onset, dv, direction)])
                    down = ~(ep.tilt_deg <= sim.MAX_TILT_DEG) | (ep.pos[:, 2] < sim.MIN_HEIGHT_RATIO * rig.start_height)
                    in_window = down[ep.t <= onset + protocol.PUSH_WATCH + 1e-9].any()
                    flagged += in_window
                    false_alarm += in_window and not (down[-1] or ep.fell)
                    passed += not in_window
                    late[mode] += (not in_window) and down.any()
    print(f"{name:22s} {flagged:8d} {false_alarm:21d} {passed:11d} {late['standing']:>41d} + {late['walking']}")
