"""The test protocol. Every number that defines a test is in this file, and every
controller gets the same ones. Seeds change the starting joint angles, the push onset
time (so the gait phase at impact) and the command sequence."""
from __future__ import annotations

import numpy as np

from .controller import Controller
from .sim import PUSH_DURATION, Episode, Push, Rig
from .stats import bootstrap_mean, wilson

G = 9.81
WARMUP = 2.0  # s ignored at the start of tracking and energy episodes
WINDOW = 1.0  # s; velocities are averaged over windows this long (at least one gait cycle)
TRACK_DURATION = 10.0
TRACK_COMMANDS = {  # (vx m/s, vy m/s, yaw rate rad/s), all inside every policy's training range
    "forward 0.5": (0.5, 0.0, 0.0),
    "forward 1.0": (1.0, 0.0, 0.0),
    "backward 0.5": (-0.5, 0.0, 0.0),
    "lateral 0.3": (0.0, 0.3, 0.0),
    "yaw 0.5": (0.0, 0.0, 0.5),
}
ENERGY_COMMANDS = ("forward 0.5", "forward 1.0")
PUSH_DELTA_VS = (0.2, 0.4, 0.6, 0.8, 1.0, 1.2, 1.4, 1.6)  # m/s = impulse / robot mass
PUSH_DIRECTIONS = (0.0, 90.0, 180.0, 270.0)  # deg in the heading frame
PUSH_MODES = {"standing": (0.0, 0.0, 0.0), "walking": (0.5, 0.0, 0.0)}
PUSH_ONSET = (3.0, 4.0)  # s; the seed picks the onset in this range
PUSH_WATCH = 4.0  # s after onset that the robot must stay up
SURVIVAL_DURATION = 30.0
SURVIVAL_SEGMENT = 3.0  # s between command changes
SURVIVAL_RANGE = ((-0.5, 1.0), (-0.3, 0.3), (-0.5, 0.5))
MISMATCH_SCALES = (0.8, 0.9, 1.0, 1.1, 1.2)
MISMATCH_DELTA_V = 0.6  # push used in the mismatch test, sized from the nominal mass
TESTS = ("track", "push", "survive", "mismatch")  # energy is scored from the track episodes


def windowed(ep: Episode, dt: float) -> tuple[np.ndarray, np.ndarray, np.ndarray, float]:
    """Per-window mean heading-frame velocity (n, 2), mean yaw rate (n,), horizontal
    distance between window ends (n,) and joint work over those windows (J).
    Windows start after WARMUP; only whole windows before a fall are used."""
    n = round(WINDOW / dt)
    first = round(WARMUP / dt)  # sample first-1 is the state at t = WARMUP
    count = max(0, (len(ep.t) - first) // n)
    last = first + count * n
    vel = ep.vel[first:last].reshape(count, n, 2).mean(axis=1)
    yaw = ep.yaw_rate[first:last].reshape(count, n).mean(axis=1)
    ends = ep.pos[first - 1 : last : n, :2]
    work = float(ep.energy[last - 1] - ep.energy[first - 1]) if count else 0.0
    return vel, yaw, np.linalg.norm(np.diff(ends, axis=0), axis=1), work


def track(rig: Rig, seeds: int) -> dict:
    """Velocity tracking RMSE and, for the forward commands, mechanical cost of transport."""
    dt = rig.controller.spec.ctrl_dt
    out = {}
    for name, cmd in TRACK_COMMANDS.items():
        lin, yaw, cot, falls, realised = [], [], [], 0, []
        for seed in range(seeds):
            ep = rig.run(TRACK_DURATION, cmd, seed)
            falls += ep.fell
            vel, yr, dist, work = windowed(ep, dt)
            if len(vel) == 0:  # fell before the first whole window
                lin.append(float("nan"))
                yaw.append(float("nan"))
                continue
            lin.append(float(np.sqrt(((vel - cmd[:2]) ** 2).sum(axis=1).mean())))
            yaw.append(float(np.sqrt(((yr - cmd[2]) ** 2).mean())))
            realised.append([*vel.mean(axis=0), yr.mean()])
            if name in ENERGY_COMMANDS and dist.sum() > 0:
                cot.append(float(work / (ep.mass * G * dist.sum())))
        out[name] = {
            "command": cmd, "falls": falls, "trials": seeds,
            "lin_rmse": bootstrap_mean(lin), "yaw_rmse": bootstrap_mean(yaw),
            "lin_rmse_seeds": lin, "yaw_rmse_seeds": yaw,  # one value per seed, in seed order
            "realised_mean": np.mean(realised, axis=0).tolist() if realised else None,
        }
        if name in ENERGY_COMMANDS:
            out[name]["cost_of_transport"] = bootstrap_mean(cot)
    return out


def push(rig: Rig, seeds: int) -> dict:
    """Survival rate per push size, standing and walking, over directions and seeds.
    A seed fixes the start pose and the push time, whatever the size and direction."""
    out = {}
    for mode, cmd in PUSH_MODES.items():
        onsets = [np.random.default_rng([seed, 1]).uniform(*PUSH_ONSET) for seed in range(seeds)]
        # the same episodes with no push: a fall here is not caused by a push
        control = sum(not rig.run(onsets[s] + PUSH_WATCH, cmd, s).fell for s in range(seeds))
        levels = []
        for dv in PUSH_DELTA_VS:
            outcomes = [  # [direction][seed], 1 = stayed up
                [int(not rig.run(onsets[s] + PUSH_WATCH, cmd, s, [Push(onsets[s], dv, direction)]).fell) for s in range(seeds)]
                for direction in PUSH_DIRECTIONS
            ]
            survived, trials = int(np.sum(outcomes)), seeds * len(PUSH_DIRECTIONS)
            levels.append({
                "delta_v": dv, "impulse_ns": dv * rig.nominal_mass, "survived": survived, "trials": trials,
                "rate": survived / trials, "wilson": wilson(survived, trials), "outcomes": outcomes,
            })
        out[mode] = {
            "control": {"survived": control, "trials": seeds, "wilson": wilson(control, seeds)},
            "levels": levels, "step": PUSH_DELTA_VS[1] - PUSH_DELTA_VS[0], "max_delta_v": largest_survived(levels),
            "max_delta_v_ci": list(threshold_interval(PUSH_DELTA_VS, [lv["outcomes"] for lv in levels])),
        }
    return out


def threshold_interval(sizes, outcomes, n_boot: int = 2000, seed: int = 0) -> tuple[float, float]:
    """95% interval for largest_survived, from resampling whole seeds. Trials that share a seed
    share a start pose and a push time, so the seed is the unit that is independent.
    sizes ascending; outcomes[level][direction][seed]. Values stay on the grid of sizes."""
    a = np.asarray(outcomes, dtype=float)
    idx = np.random.default_rng(seed).integers(0, a.shape[2], (n_boot, a.shape[2]))
    rates = a[:, :, idx].mean(axis=(1, 3))  # (level, n_boot)
    passed = np.cumprod(rates >= 0.5, axis=0).sum(axis=0).astype(int)  # sizes passed in a row from the smallest
    best = np.concatenate([[0.0], sizes])[passed]
    return (float(np.percentile(best, 2.5, method="lower")), float(np.percentile(best, 97.5, method="higher")))


def largest_survived(levels: list[dict]) -> float:
    """Largest push with survival >= 50% at that size and at every smaller size. 0 if none."""
    best = 0.0
    for lv in sorted(levels, key=lambda lv: lv["delta_v"]):
        if lv["rate"] < 0.5:
            break
        best = lv["delta_v"]
    return best


def command_schedule(seed: int):
    """A new command every SURVIVAL_SEGMENT seconds; the same sequence for every controller."""
    n = int(np.ceil(SURVIVAL_DURATION / SURVIVAL_SEGMENT))
    lo, hi = np.array(SURVIVAL_RANGE).T
    table = np.random.default_rng([seed, 2]).uniform(lo, hi, (n, 3))
    return lambda t: table[min(int(t / SURVIVAL_SEGMENT + 1e-9), n - 1)]


def survive(rig: Rig, seeds: int) -> dict:
    """Time upright on flat ground while the command keeps changing."""
    eps = [rig.run(SURVIVAL_DURATION, command_schedule(seed), seed) for seed in range(seeds)]
    ok = sum(not ep.fell for ep in eps)
    return {
        "duration": SURVIVAL_DURATION, "survived": ok, "trials": seeds, "wilson": wilson(ok, seeds),
        "time": bootstrap_mean([ep.fall_time if ep.fell else SURVIVAL_DURATION for ep in eps]),
    }


def mismatch(controller: Controller, seeds: int) -> dict:
    """Walk at 0.5 m/s and take one push, with robot mass or foot-floor friction rescaled."""
    out = {}
    for param in ("mass", "friction"):
        rows = []
        for scale in MISMATCH_SCALES:
            rig = Rig(controller, **{f"{param}_scale": scale})
            ok = trials = 0
            for direction in PUSH_DIRECTIONS:
                for seed in range(seeds):
                    onset = np.random.default_rng([seed, 1]).uniform(*PUSH_ONSET)
                    ep = rig.run(onset + PUSH_WATCH, PUSH_MODES["walking"], seed, [Push(onset, MISMATCH_DELTA_V, direction)])
                    ok += not ep.fell
                    trials += 1
            rows.append({"scale": scale, "survived": ok, "trials": trials, "rate": ok / trials, "wilson": wilson(ok, trials)})
        out[param] = rows
    out["delta_v"] = MISMATCH_DELTA_V
    return out


def run_tests(controller: Controller, tests=TESTS, seeds: int = 5) -> dict:
    rig = Rig(controller)
    spec = controller.spec
    result = {
        "controller": spec.name, "robot": spec.robot, "source": spec.source, "licence": spec.licence,
        "mass_kg": rig.nominal_mass, "sim_dt": rig.model.opt.timestep, "ctrl_dt": spec.ctrl_dt,
        "integrator": int(rig.model.opt.integrator), "seeds": seeds, "notes": spec.notes,
        "push_duration_s": PUSH_DURATION, "com_height_m": rig.com_height, "push_arm_m": rig.push_arm,
        "trained_commands": spec.trained_commands, "trained_kick": spec.trained_kick,
    }
    if "track" in tests:
        result["track"] = track(rig, seeds)
    if "push" in tests:
        result["push"] = push(rig, seeds)
    if "survive" in tests:
        result["survive"] = survive(rig, seeds)
    if "mismatch" in tests:
        result["mismatch"] = mismatch(controller, seeds)
    return result
