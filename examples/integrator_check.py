"""Is a fall under another integrator the policy's doing, or the simulator's? Hold each robot's
keyframe position targets with no policy in the loop and see whether the physics alone diverges
within 2 s. Simulation only. Run: python examples/integrator_check.py"""
import mujoco
import numpy as np

from humanoid_zoo.adapters import REGISTRY, controller_class
from humanoid_zoo.gap import AXES, INTEGRATORS, GapRig

for name in sorted(n for n in REGISTRY if n.startswith("playground-")):
    ctrl = controller_class(name)()
    rig = GapRig(ctrl)
    print(name)
    m = rig.model
    dofs = m.jnt_dofadr[m.actuator_trnid[:, 0]]
    stiff = (-m.actuator_biasprm[:, 2] / m.dof_armature[dofs]).max()  # actuator kv over rotor inertia, 1/s
    print(f"  largest actuator kv x timestep / armature at the released {m.opt.timestep * 1000:g} ms: {stiff * m.opt.timestep + 0.0:.1f}"
          "  (explicit Euler on a bare damped rotor is unstable above 2)")
    for i, label in enumerate(INTEGRATORS):
        cells = []
        for ms in AXES["timestep"].values:
            model = rig.set_gap({"integrator": i, "timestep": ms}).model
            data = mujoco.MjData(model)
            ctrl.init_state(model, data)
            data.ctrl[:] = model.keyframe(ctrl.start_key).ctrl
            bad = False
            for k in range(round(2.0 / model.opt.timestep)):
                mujoco.mj_step(model, data)
                # MuJoCo resets a diverged state by itself, which rewinds its clock
                if not np.isfinite(data.qpos).all() or np.abs(data.qvel).max() > 1e3 or data.time < 0.5 * k * model.opt.timestep:
                    bad = True
                    break
            cells.append(f"{ms:g} ms: {'diverges' if bad else 'stable'}")
        print(f"  {label:13s}" + ", ".join(cells))
