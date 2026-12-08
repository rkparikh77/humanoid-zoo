"""Turn per-controller result files into scorecard.json, SCORECARD.md and a plot."""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

from .stats import bootstrap_mean

COLOURS = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2", "#ec4647"]
MARKERS = ["o", "s", "^", "D", "v", "P", "X", "*"]


def load(results_dir: Path) -> list[dict]:
    return [json.loads(f.read_text()) for f in sorted(Path(results_dir).glob("*.json"))]


def _ci(triple, digits=2) -> str:
    mean, lo, hi = triple
    return f"{mean:.{digits}f} [{lo:.{digits}f}, {hi:.{digits}f}]"


def _mean_over_commands(track: dict, key: str) -> str:
    """Mean over commands, with an interval from resampling seeds (each seed keeps all its commands)."""
    per_seed = np.nanmean([c[key + "_seeds"] for c in track.values()], axis=0)
    return _ci(bootstrap_mean(per_seed))


def _push(r: dict, mode: str) -> str:
    p = r["push"][mode]
    dv, (lo, hi) = p["max_delta_v"], p["max_delta_v_ci"]
    return f"{dv:.2f} m/s ({dv * r['mass_kg']:.0f} N s) [{lo:.2f}, {hi:.2f}]"


def _rate(x: dict) -> str:
    return f"{x['survived']}/{x['trials']} [{x['wilson'][0]:.2f}, {x['wilson'][1]:.2f}]"


def _worst(rows: list[dict]) -> str:
    w = min(rows, key=lambda x: x["rate"])
    return f"{w['survived']}/{w['trials']} at x{w['scale']}"


def markdown(results: list[dict]) -> str:
    """One row per controller. Cells for tests that were not run show a dash."""
    head = [
        "Controller", "Robot (mass)", "Velocity RMSE, m/s", "Yaw-rate RMSE, rad/s",
        "Largest push survived, standing", "Largest push survived, walking",
        "Survived the 30 s walk", "Cost of transport, commanded 0.5 / 1.0 m/s", "Worst mass case", "Worst friction case",
    ]
    lines = ["| " + " | ".join(head) + " |", "|" + "---|" * len(head)]
    for r in results:
        t, cells = r.get("track"), [r["controller"], f"{r['robot']} ({r['mass_kg']:.1f} kg)"]
        cells += [_mean_over_commands(t, "lin_rmse"), _mean_over_commands(t, "yaw_rmse")] if t else ["-", "-"]
        cells += [_push(r, "standing"), _push(r, "walking")] if "push" in r else ["-", "-"]
        s = r.get("survive")
        fell = s and s["survived"] < s["trials"]
        cells.append(_rate(s) + (f", mean upright time {s['time'][0]:.1f} s" if fell else "") if s else "-")
        cells.append(" / ".join(f"{t[c]['cost_of_transport'][0]:.2f}" for c in ("forward 0.5", "forward 1.0")) if t else "-")
        m = r.get("mismatch")
        cells += [_worst(m["mass"]), _worst(m["friction"])] if m else ["-", "-"]
        lines.append("| " + " | ".join(cells) + " |")
    return "\n".join(lines) + "\n"


def detail_markdown(results: list[dict]) -> str:
    """Per-command tracking and per-level push tables."""
    out = []
    for r in results:
        out.append(f"\n### {r['controller']}\n")
        box = ", ".join(f"{lo:g} to {hi:g}" for lo, hi in r.get("trained_commands") or []) or "-"
        kick = " to ".join(f"{v:g}" for v in r.get("trained_kick") or []) or "-"
        out.append("| Mass, kg | Centre-of-mass height, m | Push point above centre of mass, m | Trained command range (vx m/s, vy m/s, yaw rate rad/s) | Trained kick, m/s | Timestep, s |")
        out.append("|---|---|---|---|---|---|")
        out.append(f"| {r['mass_kg']:.1f} | {r['com_height_m']:.2f} | {r['push_arm_m']:.2f} | {box} | {kick} | {r['sim_dt']:g} |\n")
        if "track" in r:
            out.append("| Command | Realised (vx, vy, yaw rate) | Velocity RMSE [95% CI] | Yaw-rate RMSE [95% CI] | Cost of transport [95% CI] | Falls |")
            out.append("|---|---|---|---|---|---|")
            for name, c in r["track"].items():
                real = ", ".join(f"{v:.2f}" for v in c["realised_mean"]) if c["realised_mean"] else "-"
                cot = _ci(c["cost_of_transport"]) if "cost_of_transport" in c else "-"
                out.append(f"| {name} | {real} | {_ci(c['lin_rmse'])} | {_ci(c['yaw_rmse'])} | {cot} | {c['falls']}/{c['trials']} |")
        if "push" in r:
            out.append("\n| Push, m/s (N s) | Standing: survived [95% Wilson] | Walking: survived [95% Wilson] |")
            out.append("|---|---|---|")
            out.append(f"| 0.00 (no push) | {_rate(r['push']['standing']['control'])} | {_rate(r['push']['walking']['control'])} |")
            for st, wk in zip(r["push"]["standing"]["levels"], r["push"]["walking"]["levels"]):
                out.append(f"| {st['delta_v']:.2f} ({st['impulse_ns']:.0f}) | {_rate(st)} | {_rate(wk)} |")
        if "mismatch" in r:
            scales = [row["scale"] for row in r["mismatch"]["mass"]]
            out.append(f"\n| Survived a {r['mismatch']['delta_v']} m/s push while walking | " + " | ".join(f"x{s}" for s in scales) + " |")
            out.append("|---|" + "---|" * len(scales))
            for p in ("mass", "friction"):
                out.append(f"| {p} scaled | " + " | ".join(f"{row['survived']}/{row['trials']}" for row in r["mismatch"][p]) + " |")
    return "\n".join(out) + "\n"


def plot(results: list[dict], path: Path) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    results = [r for r in results if "push" in r]
    fig, axes = plt.subplots(1, 2, figsize=(10, 4), sharey=True)
    for ax, mode in zip(axes, ("standing", "walking")):
        for i, r in enumerate(results):
            lv = r["push"][mode]["levels"]
            x = [l["delta_v"] for l in lv]
            ax.fill_between(x, [l["wilson"][0] for l in lv], [l["wilson"][1] for l in lv], color=COLOURS[i % 8], alpha=0.12, lw=0)
            ax.plot(x, [l["rate"] for l in lv], color=COLOURS[i % 8], marker=MARKERS[i % 8], ms=6, lw=2,
                    label=f"{r['controller']} ({r['mass_kg']:.0f} kg)")
        ax.axhline(0.5, color="#9c9c9c", lw=1, ls=":")
        ax.set_title(f"Pushed while {mode}", loc="left", fontsize=11)
        ax.set_xlabel("Push size: impulse / robot mass (m/s)")
        ax.set_ylim(-0.03, 1.03)
        ax.grid(color="#e6e6e6", lw=0.8)
        ax.spines[["top", "right"]].set_visible(False)
    axes[0].set_ylabel("Survival rate (band: 95% Wilson interval)")
    axes[1].legend(frameon=False, fontsize=9, loc="upper right")
    fig.suptitle("Push recovery in CPU MuJoCo, flat ground, simulation only", x=0.01, ha="left", fontsize=12)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def write(results_dir: Path, out_dir: Path) -> str:
    results = load(results_dir)
    if not results:
        raise SystemExit(f"no result files in {results_dir}; run `humanoid-zoo run <controller>` first")
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "scorecard.json").write_text(json.dumps(results, indent=1))
    md = markdown(results)
    (out_dir / "SCORECARD.md").write_text("# Scorecard\n\n" + md + "\n## Details\n" + detail_markdown(results))
    if any("push" in r for r in results):
        plot(results, out_dir / "push_survival.png")
    return md
