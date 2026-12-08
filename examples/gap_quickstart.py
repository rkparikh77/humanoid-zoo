"""Walk one controller with a composed perturbation and compare with the unperturbed walk.
Simulation only. Run: python examples/gap_quickstart.py"""
from humanoid_zoo import GapRig
from humanoid_zoo.adapters import controller_class

rig = GapRig(controller_class("playground-berkeley")())
for label, gap in [
    ("nominal", {}),
    ("20 ms action delay", {"action_delay": 20}),
    ("friction 0.3", {"friction": 0.3}),
    ("20 ms delay + friction 0.3 + training-level noise", {"action_delay": 20, "friction": 0.3, "noise": 1}),
    ("60 ms action delay", {"action_delay": 60}),
]:
    ep = rig.set_gap(gap).run(duration=10.0, command=(0.5, 0.0, 0.0), seed=0)
    print(f"{label:52s} {'fell at %.1f s' % ep.fall_time if ep.fell else 'walked %.2f m' % (ep.pos[-1, 0] - ep.pos[0, 0])}")
