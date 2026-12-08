"""Three small checks on the atlas, added in review. Simulation only. Run: python examples/gap_checks.py
1. Action delay at whole steps and at the bisection bracket, on 15 seeds the atlas never used.
2. A fractional delay as the atlas models it (a blend of two samples) against a target that switches
   part-way through the control period, which is what a loop that holds each target would do.
3. What a bias on the gravity reading does to a walking G1."""
import json
from pathlib import Path

import numpy as np

from humanoid_zoo import GapRig
from humanoid_zoo.adapters import REGISTRY, controller_class
from humanoid_zoo.atlas import COMMAND

RESULTS = Path(__file__).resolve().parent.parent / "gap_results"
NEW_SEEDS = range(10, 25)
survived = lambda rig, seeds: sum(not rig.run(10.0, COMMAND, s).fell for s in seeds)

for name in sorted(n for n in REGISTRY if n.startswith("playground-")):
    rig = GapRig(controller_class(name)())
    good, bad = json.loads((RESULTS / f"{name}.json").read_text())["boundaries"]["action_delay"][0]["bisection"]
    cells = [f"{ms:g} ms: {survived(rig.set_gap({'action_delay': ms}), NEW_SEEDS)}/15" for ms in (40, good, bad, 60)]
    print(f"{name:20s} action delay, seeds 10 to 24: " + ", ".join(cells))

    if name in ("playground-berkeley", "playground-g1"):
        blend = survived(rig.set_gap({"action_delay": 50.0}), range(10))  # 2.5 control steps
        step = [0]

        def switch(model, data, rig=rig, step=step):
            sent = rig.controller._act  # the last policy outputs, newest last
            late = step[0] < rig.substeps // 2  # first half of the period: the older of the two targets
            data.ctrl[:] = sent[max(len(sent) - (4 if late else 3), 0)]
            step[0] = (step[0] + 1) % rig.substeps

        rig.pre_step = switch
        print(f"{'':20s} 50 ms: blend of two samples {blend}/10, switch at mid-period {survived(rig, range(10))}/10")

    if name == "playground-g1":
        for gap in ({}, {"bias_gravity": 1.0}):
            rig.set_gap(gap)
            eps = [rig.run(10.0, COMMAND, s) for s in range(5)]
            late = [ep.t > 2 for ep in eps]
            speed = [float(np.hypot(*ep.vel[w].mean(axis=0))) for ep, w in zip(eps, late)]
            tilt = [float(ep.tilt_deg[w].mean()) for ep, w in zip(eps, late)]
            print(f"{'':20s} gravity bias {gap.get('bias_gravity', 0):g}x: speed {min(speed):.2f} to {max(speed):.2f} m/s (command 0.5), "
                  f"mean torso tilt {min(tilt):.1f} to {max(tilt):.1f} deg, fell {sum(ep.fell for ep in eps)}/5")
